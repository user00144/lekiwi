"""Empty memory -> the plan-act loop explores with the place skills through MCP -> relay -> mock runtime."""
from __future__ import annotations

import asyncio
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]


class PlaceExplorationIntegrationTest(unittest.IsolatedAsyncioTestCase):
    async def test_empty_memory_episode_builds_graph_through_guarded_commands(self):
        from mcp import ClientSession, StdioServerParameters
        from mcp.client.stdio import stdio_client

        from harness.client import ServerClient
        from harness.episode import EpisodeLimits, EpisodeRunner, MCPRobotTools
        from harness.kinematics import ARM_JOINTS, CartesianController
        from harness.place_memory import PlaceMemory
        from harness.plan_loop import PlanActRunner
        from harness.skills import Skills

        with tempfile.TemporaryDirectory() as folder:
            robots, api = f'ipc://{folder}/robots', f'ipc://{folder}/api'
            env = {key: value for key, value in os.environ.items() if key != 'VIRTUAL_ENV'}
            processes = []
            try:
                processes.append(subprocess.Popen([
                    'uv', 'run', '--project', str(ROOT / 'server'), 'server', '--bind', robots, '--api', api,
                ], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
                processes.append(subprocess.Popen([
                    'uv', 'run', '--project', str(ROOT / 'lekiwi_runtime'), 'lekiwi-runtime',
                    '--mock', '--robot-id', 'place-mock', '--server', robots,
                ], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
                client = ServerClient(api, timeout=5)
                for _ in range(300):
                    try:
                        initial = await client.request('place-mock', 'observe')
                    except Exception:
                        initial = {}
                    if initial.get('status') == 'ok':
                        break
                    await asyncio.sleep(.05)
                self.assertEqual(initial.get('status'), 'ok', initial)
                ego = initial['observation']['ego']
                cartesian = CartesianController({
                    'version': 1, 'hardware_alignment_verified': True, 'calibration_id': ego['calibration_id'],
                    'model_hash': CartesianController().geometry.model_hash,
                    'joint_mapping': {name: {'sign': 1, 'offset_deg': 0} for name in ARM_JOINTS}})
                home_fk = cartesian.geometry.forward({name: ego['joints'][name] for name in ARM_JOINTS})
                skills_config = {
                    'version': 1, 'calibration_id': ego['calibration_id'],
                    'home': {'joints_deg': {name: ego['joints'][name] for name in ARM_JOINTS},
                             'xyz_m': home_fk['xyz_m'], 'approach_axis': [row[2] for row in home_fk['transform'][:3]]},
                    'grasp': {'approach_axis': [-.117, .008, -.993], 'reference_xyz_m': [.25, 0, -.09],
                              'floor_grasp_z_m': -.09, 'hover_m': .04},
                    'gripper': {'open_percent': 54.6, 'close_percent': 26., 'duration_ms': 1500,
                                'held_margin_percent': 1.},
                    'motion': {'speed_margin': 1.4, 'min_duration_ms': 2000, 'max_duration_ms': 20000},
                }
                planning_places, act_places = [], []

                def act_base(context, tool, **fields):
                    values = {'label': None, 'bbox_px': None, 'xyz_m': None, 'approach': None,
                              'gripper_percent': None, 'drive': None, 'lesson': '', 'skills_applied': [],
                              'failed_approach': '', 'same_as_ledger': None, 'headings': None, 'place_id': None,
                              'option_id': None, 'route': None}
                    values.update(fields)
                    return {'robot_id': context['robot_id'], 'observation_id': context['observation_id'],
                            'tool': tool, 'reason': f'scripted {tool}', 'expected': '', **values}

                class Planner:
                    """Scripted model: memory is empty, so explore one step and come back."""

                    def __init__(self):
                        self.scans = 0
                        self.moves = 0

                    async def plan(self, context, images):
                        planning_places.append(context['places'])
                        return {'robot_id': context['robot_id'], 'observation_id': context['observation_id'],
                                'tool': 'plan', 'reason': 'place memory is empty: survey, move once, survey',
                                'expected_outcome': 'two places and a route between them', 'library_used': '',
                                'skills_applied': [], 'hypothesis_tested': None, 'hypothesis_change': '',
                                'plan': [{'step': 'survey here', 'skill': 'scan_place', 'success_check': 'a place'},
                                         {'step': 'move along an option', 'skill': 'traverse', 'success_check': 'moved'},
                                         {'step': 'survey there', 'skill': 'scan_place', 'success_check': 'new place'}]}

                    async def act(self, context, images):
                        act_places.append(context['places'])
                        step = len(context['history'])
                        if step == 0:
                            return act_base(context, 'scan_place', headings=[0.0, 90.0, 180.0, 270.0])
                        if step == 1:
                            option = next(row for row in context['places']['here_options']
                                          if row['status'] == 'proposed')
                            return act_base(context, 'turn_to', place_id=context['places']['current']['place_id'],
                                            option_id=option['option_id'])
                        if step == 2:
                            return act_base(context, 'traverse',
                                            drive={'x': 0.1, 'y': 0.0, 'theta': 0.0, 'duration_ms': 1000})
                        if step == 3:
                            return act_base(context, 'scan_place', headings=[0.0, 180.0])
                        return act_base(context, 'done')

                    async def describe(self, context, images):
                        self.scans += 1
                        back = context['came_from_rel_deg']
                        options = [{'heading_rel_deg': 90.0, 'description': f'open way {self.scans}',
                                    'came_from': False}]
                        if back is not None:
                            options.append({'heading_rel_deg': back, 'description': 'way back', 'came_from': True})
                        return {'robot_id': context['robot_id'], 'description': f'survey {self.scans}',
                                'headings': [{'index': i, 'description': f'view {i}'}
                                             for i in range(len(context['headings']))],
                                'features': [{'feature': f'feature {self.scans}', 'heading_index': 0}],
                                'options': options, 'objects': []}

                    async def retrieve(self, context, images):
                        return {'robot_id': context['robot_id'], 'note': 'could be the start',
                                'place_ids': [row['place_id'] for row in context['catalog']]}

                    async def compare(self, context, images):
                        return {'robot_id': context['robot_id'], 'note': '', 'candidates': [
                            {'place_id': c['place_id'], 'verdict': 'different', 'offset_deg': None,
                             'features': [], 'options': [], 'objects': [], 'reason': 'looks different'}
                            for c in context['candidates']]}

                    async def traverse_check(self, context, images):
                        self.moves += 1
                        return {'robot_id': context['robot_id'], 'reason': 'scripted',
                                'decision': 'stop' if context['moves'] >= 2 else 'continue', 'next_step': None,
                                'side_notes': []}

                    async def verify(self, context, images):
                        return {'robot_id': context['robot_id'], 'observation_id': context['observation_id'],
                                'tool': 'confirm', 'reason': 'two places surveyed', 'evidence': 'scripted',
                                'lesson': '', 'failed_approach': '', 'same_as_ledger': None}

                params = StdioServerParameters(command=sys.executable, args=['-m', 'harness', '--server', api])
                memory_dir = Path(folder) / 'memory'
                async with stdio_client(params) as (read, write):
                    async with ClientSession(read, write) as session:
                        await session.initialize()
                        runner = EpisodeRunner(None, MCPRobotTools(session), 'place-mock',
                                               'A 지점에서 큐브를 집어와', Path(folder) / 'episode',
                                               EpisodeLimits(max_actions=60, max_steps=40, max_seconds=240),
                                               cartesian=cartesian)
                        skills = Skills(runner, skills_config, reason='place integration test')
                        places = PlaceMemory(memory_dir, 'place-mock')
                        result = await PlanActRunner(runner, Planner(), skills, None, None, max_replans=0,
                                                     places=places).run()

                self.assertEqual(result['status'], 'completion_claim', result)
                self.assertTrue(planning_places[0]['empty'], 'the plan sees an empty place memory')
                self.assertEqual(act_places[1]['current']['place_id'], 'P01', 'graph updated in real time')
                self.assertFalse(act_places[1]['empty'])
                self.assertEqual(act_places[4]['current']['place_id'], 'P02')
                stored = PlaceMemory(memory_dir, 'place-mock')
                self.assertEqual(sorted(stored.places), ['P01', 'P02'])
                forward = stored.transition_for('P01', 'P01.o1')
                self.assertEqual(stored.destination(forward), 'P02')
                self.assertTrue(stored.transition_for('P02', 'P02.o2')['hypothesis'])
                self.assertEqual(result['memory']['places']['places'], 2)
                # Every base motion went through the guarded runtime path (turns + forward steps).
                self.assertGreaterEqual(result['action_attempts'], 6)
                frames = list((memory_dir / 'places' / 'place-mock' / 'frames').glob('*.jpg'))
                self.assertEqual(len(frames), 6, 'one stored frame per surveyed heading')
            finally:
                for process in processes:
                    process.terminate()
                for process in processes:
                    try:
                        process.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        process.kill()


if __name__ == '__main__':
    unittest.main()
