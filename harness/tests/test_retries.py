"""Safe retries instead of stopping: resend with the same action_id, re-observe, re-ask a malformed model answer."""
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock

from harness import episode
from harness.episode import EpisodeLimits, EpisodeRunner, EpisodeStopped


def content(packet):
    return [SimpleNamespace(type='text', text=json.dumps(packet))]


class FakeTools:
    def __init__(self, execute=(), observe=()):
        self.execute_answers, self.observe_answers = list(execute), list(observe)
        self.execute_calls, self.observe_calls = [], 0

    async def execute(self, robot_id, **arguments):
        self.execute_calls.append(arguments)
        answer = self.execute_answers.pop(0)
        if isinstance(answer, Exception):
            raise answer
        return content(answer)

    async def observe(self, robot_id):
        self.observe_calls += 1
        answer = self.observe_answers.pop(0)
        if isinstance(answer, Exception):
            raise answer
        return content(answer)


class RetryTest(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.no_wait = mock.patch.object(episode, 'RETRY_BACKOFF_S', (0.0,))
        self.no_wait.start()

    def tearDown(self):
        self.no_wait.stop()
        self.tmp.cleanup()

    def runner(self, tools):
        return EpisodeRunner(None, tools, 'kiwi', 'task', Path(self.tmp.name) / 'run', EpisodeLimits(5, 10, 60))

    def events(self, runner, kind):
        lines = (runner.record.path / 'events.jsonl').read_text().splitlines()
        return [json.loads(line)['data'] for line in lines if json.loads(line)['event'] == kind]

    async def test_unknown_outcome_is_resent_with_the_same_action_id(self):
        done = {'status': 'completed', 'replayed': True, 'execution': {'action_id': 'a1', 'outcome': 'completed',
                                                                       'command_sent': True}}
        tools = FakeTools(execute=[{'status': 'error', 'error': 'Robot timeout; execution outcome unknown.'},
                                   RuntimeError('MCP execute failed: relay busy'), done])
        runner = self.runner(tools)
        packet, _ = await runner._dispatch({'action_id': 'a1', 'x': 0.1, 'duration_ms': 500})
        self.assertEqual(packet['status'], 'completed')
        self.assertEqual(len(tools.execute_calls), 3)
        self.assertTrue(all(call == tools.execute_calls[0] for call in tools.execute_calls),
                        'every resend is byte-identical, so the runtime replays instead of running twice')
        self.assertEqual([e['attempt'] for e in self.events(runner, 'action_resend')], [1, 2])
        self.assertEqual(self.events(runner, 'action_resend_resolved')[0], {'action_id': 'a1', 'attempts': 3,
                                                                            'replayed': True})

    async def test_resend_gives_up_when_the_outcome_stays_unknown(self):
        tools = FakeTools(execute=[{'status': 'error', 'error': 'Robot timeout'}] * episode.EXECUTE_RESEND_ATTEMPTS)
        runner = self.runner(tools)
        packet, _ = await runner._dispatch({'action_id': 'a2'})
        self.assertNotIn('execution', packet)
        self.assertEqual(len(tools.execute_calls), episode.EXECUTE_RESEND_ATTEMPTS)

    async def test_runtime_halt_is_not_resent(self):
        halted = {'status': 'error', 'error': 'Arm target not reached', 'execution': {
            'action_id': 'a3', 'outcome': 'uncertain_execution', 'command_sent': True}}
        tools = FakeTools(execute=[halted])
        packet, _ = await self.runner(tools)._dispatch({'action_id': 'a3'})
        self.assertEqual(len(tools.execute_calls), 1, 'a known (halted) outcome is returned, not resent')
        self.assertEqual(packet['execution']['outcome'], 'uncertain_execution')

    async def test_observe_waits_for_the_robot(self):
        ok = {'status': 'ok', 'observation': {'observation_id': 'o1'}}
        tools = FakeTools(observe=[RuntimeError("Observation unavailable: Host unreachable"),
                                   {'status': 'error', 'error': 'Host unreachable'}, ok])
        runner = self.runner(tools)
        runner._accept_observation = lambda packet, images, previous_id=None: setattr(runner, 'packet', packet)
        await runner.observe()
        self.assertEqual(runner.packet['observation']['observation_id'], 'o1')
        self.assertEqual(tools.observe_calls, 3)
        self.assertEqual(len(self.events(runner, 'observe_retry')), 2)

    async def test_observe_still_stops_when_the_robot_never_answers(self):
        tools = FakeTools(observe=[RuntimeError('Host unreachable')] * episode.OBSERVE_ATTEMPTS)
        runner = self.runner(tools)
        with self.assertRaises(RuntimeError):
            await runner.observe()
        self.assertEqual(tools.observe_calls, episode.OBSERVE_ATTEMPTS)


class MovementBlockedTest(unittest.TestCase):
    def test_runtime_reason_is_reported_instead_of_a_camera_message(self):
        with tempfile.TemporaryDirectory() as tmp:
            runner = EpisodeRunner(None, None, 'kiwi', 'task', Path(tmp) / 'run', EpisodeLimits(5, 10, 60))
            packet = {'capabilities': {'guarded_execution': 1},
                      'observation': {'observation_id': 'o', 'runtime_id': 'r'},
                      'action_context': {'observation_id': 'o', 'runtime_id': 'r', 'movement_allowed': False,
                                         'max_age_s': 60, 'reason': 'action_cache_full'}}
            with self.assertRaises(EpisodeStopped) as stopped:
                runner._accept_observation(packet, [('front', 'x', 'image/jpeg')])
            self.assertEqual(stopped.exception.reason, 'movement_blocked')
            self.assertIn('action_cache_full', stopped.exception.detail)
            self.assertIn('restart lekiwi_runtime', stopped.exception.detail)


class DecisionRetryTest(unittest.IsolatedAsyncioTestCase):
    async def test_malformed_answer_is_returned_to_the_model(self):
        from harness.plan_loop import PlanActRunner, VerifyDecision

        class Planner:
            def __init__(self):
                self.contexts = []

            async def verify(self, context, images):
                self.contexts.append(context)
                if len(self.contexts) == 1:
                    return {'robot_id': 'kiwi', 'tool': 'confirm'}  # missing required fields
                return {'robot_id': 'kiwi', 'observation_id': 'o1', 'tool': 'confirm', 'reason': 'ok',
                        'evidence': 'seen', 'lesson': '', 'failed_approach': '', 'same_as_ledger': None}

        with tempfile.TemporaryDirectory() as tmp:
            runner = EpisodeRunner(None, None, 'kiwi', 'task', Path(tmp) / 'run', EpisodeLimits(5, 10, 60))
            runner.packet, runner.images = {'observation': {'observation_id': 'o1'}}, []
            plan = PlanActRunner.__new__(PlanActRunner)
            plan.runner, plan.planner = runner, Planner()
            decision = await plan._decide('verify', VerifyDecision, {'phase': 'VERIFY'})
            self.assertEqual(decision.tool, 'confirm')
            self.assertEqual(runner.steps, 2)
            self.assertIn('did not match the schema', plan.planner.contexts[1]['previous_answer_error'])

    async def test_repeatedly_malformed_answer_still_stops(self):
        from harness.plan_loop import PlanActRunner, VerifyDecision

        class Planner:
            async def verify(self, context, images):
                return {'robot_id': 'kiwi'}

        with tempfile.TemporaryDirectory() as tmp:
            runner = EpisodeRunner(None, None, 'kiwi', 'task', Path(tmp) / 'run', EpisodeLimits(5, 10, 60))
            runner.packet, runner.images = {'observation': {'observation_id': 'o1'}}, []
            plan = PlanActRunner.__new__(PlanActRunner)
            plan.runner, plan.planner = runner, Planner()
            with self.assertRaises(EpisodeStopped) as stopped:
                await plan._decide('verify', VerifyDecision, {'phase': 'VERIFY'})
            self.assertEqual(stopped.exception.reason, 'invalid_decision')
            self.assertEqual(runner.steps, episode.DECISION_ATTEMPTS)


if __name__ == '__main__':
    unittest.main()
