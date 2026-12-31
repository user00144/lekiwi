"""Experiential place memory: graph bookkeeping, Bayesian recognition, real-time persistence, skills, prompt audit."""
import asyncio
import json
from pathlib import Path
import re
import tempfile
from types import SimpleNamespace
import unittest

from harness.place_memory import PlaceMemory, wrap_deg
from harness.place_skills import (PlaceComparison, PlaceDescription, PlaceRetrieval, PlaceSkills, TraverseCheck)


def view(description, options=(), features=(), objects=(), headings=(0, 90, 180, 270)):
    return {'run': 'test', 'heading0': 0.0,
            'headings': [{'rel_deg': h, 'description': f'{description} at {h}'} for h in headings],
            'description': description,
            'features': [{'feature': f, 'heading_index': 0} for f in features],
            'options': [{'heading_rel_deg': rel, 'description': text, 'came_from': back} for rel, text, back in options],
            'objects': [{'description': o, 'heading_index': 0} for o in objects]}


def verdict(place_id, kind, offset=0.0, features=(), options=(), objects=()):
    return {'place_id': place_id, 'verdict': kind, 'offset_deg': offset if kind == 'same' else None,
            'features': [{'feature_id': f, 'verdict': v} for f, v in features],
            'options': [{'option_index': i, 'place_option_id': o} for i, o in options],
            'objects': [{'object_index': i, 'place_object_id': o} for i, o in objects], 'reason': 'test'}


class PlaceMemoryTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def explore_two_places(self, memory):
        start = memory.add_view(view('bright open area with a tall plant', [(0, 'open way ahead', False),
                                                                             (180, 'way behind', False)],
                                     features=['tall green plant'], objects=['red cube']))
        first = memory.recognize(start, [], None)
        memory.depart(first['place_id'], 'P01.o1')
        arrival = memory.add_view(view('narrow dim spot with a blue panel', [(0, 'way ahead', False),
                                                                             (180, 'back the way I came', True)],
                                       features=['blue panel']))
        second = memory.recognize(arrival, [verdict('P01', 'different', features=[('P01.f1', 'mismatch')])],
                                  memory.pending)
        transition = memory.arrive(arrival, second['place_id'], {'moves': 5, 'commanded_m': .5})
        return first, second, transition

    def test_empty_memory_creates_first_place(self):
        memory = PlaceMemory(self.dir, 'kiwi')
        self.assertTrue(memory.empty())
        result = memory.recognize(memory.add_view(view('start', [(0, 'ahead', False)])), [], None)
        self.assertEqual(result['place_id'], 'P01')
        self.assertTrue(result['new_place'])
        self.assertTrue(result['confident'])
        self.assertEqual([item['option_id'] for item in memory.frontier()], ['P01.o1'])

    def test_traversal_builds_route_and_inferred_way_back(self):
        memory = PlaceMemory(self.dir, 'kiwi')
        first, second, transition = self.explore_two_places(memory)
        self.assertEqual((first['place_id'], second['place_id']), ('P01', 'P02'))
        self.assertTrue(second['new_place'])
        forward = memory.transitions[transition]
        self.assertEqual(memory.destination(forward), 'P02')
        self.assertEqual(memory.option('P01', 'P01.o1')['status'], 'traversed')
        reverse = memory.transition_for('P02', 'P02.o2')
        self.assertTrue(reverse['hypothesis'], 'the way back is predicted, not yet traversed')
        self.assertEqual(memory.destination(reverse), 'P01')
        frontier = {(item['place_id'], item['option_id']): item['status'] for item in memory.frontier()}
        self.assertEqual(frontier, {('P01', 'P01.o2'): 'proposed', ('P02', 'P02.o1'): 'proposed',
                                    ('P02', 'P02.o2'): 'inferred'})
        self.assertEqual(memory.objects['O01']['place_id'], 'P01')
        # Going back through the inferred option confirms it: no contradiction, route now has a reliability.
        memory.depart('P02', 'P02.o2')
        back = memory.add_view(view('bright open area with a tall plant again', [(180, 'came from there', True)],
                                    features=['tall green plant']))
        result = memory.recognize(back, [verdict('P01', 'same', offset=180, features=[('P01.f1', 'match')],
                                                 options=[(0, 'P01.o1')])], memory.pending)
        self.assertEqual(result['place_id'], 'P01')
        memory.arrive(back, 'P01', {'moves': 5})
        self.assertFalse(reverse['hypothesis'])
        self.assertEqual(memory.contradictions, [])
        self.assertIsNotNone(memory.reliability(reverse))
        self.assertGreater(memory.feature_reliability('P01', 'P01.f1'), 0.25)

    def test_every_change_is_on_disk_immediately(self):
        memory = PlaceMemory(self.dir, 'kiwi')
        self.explore_two_places(memory)
        reloaded = PlaceMemory(self.dir, 'kiwi')
        self.assertEqual(reloaded.graph_view(), memory.graph_view())
        self.assertEqual(len(reloaded.recognitions), 2)
        self.assertEqual(len(reloaded.views), 2)
        self.assertTrue((self.dir / 'places' / 'kiwi' / 'graph.md').read_text().startswith('# Place memory'))

    def test_contradicting_arrival_is_recorded(self):
        memory = PlaceMemory(self.dir, 'kiwi')
        self.explore_two_places(memory)
        memory.depart('P01', 'P01.o1')
        other = memory.add_view(view('a third spot with a yellow box', [(0, 'onward', False)]))
        result = memory.recognize(other, [verdict('P02', 'different'), verdict('P01', 'different')], memory.pending)
        memory.arrive(other, result['place_id'], {'moves': 5})
        self.assertEqual(len(memory.contradictions), 1, 'the same option led somewhere else this time')
        self.assertEqual(sorted(memory.contradictions[0]['destinations']), ['P02', result['place_id']])

    def test_one_view_matching_two_places_merges_them(self):
        memory = PlaceMemory(self.dir, 'kiwi')
        self.explore_two_places(memory)
        duplicate = memory.add_view(view('bright open area, plant seen from the other side', [(0, 'x', False)]))
        made = memory.recognize(duplicate, [verdict('P01', 'different'), verdict('P02', 'different')], None, run='r2')
        self.assertEqual(made['place_id'], 'P03')
        again = memory.add_view(view('bright open area with the tall plant', [(0, 'x', False)]))
        result = memory.recognize(again, [verdict('P01', 'same', offset=0), verdict('P03', 'same', offset=90)], None,
                                  run='r3')
        self.assertEqual(result['merged'], 'P03', result)
        self.assertNotIn('P03', memory.places)
        self.assertEqual(memory.resolve('P03'), 'P01')
        self.assertIn(duplicate['view_id'], memory.places['P01']['views'])
        self.assertEqual(memory.changes[-1]['offset_deg'], -90.0)
        # The earlier "different" verdict on P01 for the duplicate view (another episode, so an independent
        # approach) is now counted as a wrong verdict.
        self.assertGreater(memory.calibration['verdict']['same']['different'], 1.0)

    def test_arriving_back_at_the_departure_place_is_progress_not_a_route(self):
        memory = PlaceMemory(self.dir, 'kiwi')
        memory.recognize(memory.add_view(view('aisle', [(0, 'ahead', False), (180, 'behind', False)])), [], None)
        for step in range(3):
            memory.depart('P01', 'P01.o1')
            again = memory.add_view(view('same aisle a bit further', [(0, 'ahead', False), (180, 'came', True)]))
            memory.recognize(again, [verdict('P01', 'same', options=[(0, 'P01.o1')])], memory.pending)
            self.assertIsNone(memory.arrive(again, 'P01', {'moves': 3, 'commanded_m': 0.2}))
        self.assertEqual(memory.transitions, {}, 'no route from a place back to itself')
        option = memory.option('P01', 'P01.o1')
        self.assertEqual(option['status'], 'proposed', 'it has not led anywhere new: still to explore')
        row = memory.graph_view()['P01']['options'][0]
        self.assertEqual((row['progress_m'], row['progress_tries']), (0.6, 3))
        self.assertIn('P01.o1', [f['option_id'] for f in memory.frontier()])

    def test_older_self_loop_routes_are_reinterpreted_on_load(self):
        memory = PlaceMemory(self.dir, 'kiwi')
        memory.recognize(memory.add_view(view('aisle', [(0, 'ahead', False), (180, 'behind', False)])), [], None)
        # an old-format graph: P01.o1 -> P01 counted as a route, plus a way back inferred from it
        memory.option('P01', 'P01.o1')['status'] = 'traversed'
        memory.option('P01', 'P01.o2')['status'] = 'inferred'
        memory.transitions = {
            'T01': {'transition_id': 'T01', 'from_place': 'P01', 'option_id': 'P01.o1', 'destinations': {'P01': 2},
                    'traversals': [{'arrived': 'P01', 'arrival_view': 'V0002', 'commanded_m': 0.2},
                                   {'arrived': 'P01', 'arrival_view': 'V0003', 'commanded_m': 0.1}]},
            'T02': {'transition_id': 'T02', 'from_place': 'P01', 'option_id': 'P01.o2', 'destinations': {'P01': 0},
                    'traversals': [], 'hypothesis': True, 'inferred_from': 'T01'}}
        memory.save()
        reloaded = PlaceMemory(self.dir, 'kiwi')
        self.assertEqual(reloaded.transitions, {})
        self.assertEqual(reloaded.option('P01', 'P01.o1')['status'], 'proposed')
        self.assertEqual(reloaded.option('P01', 'P01.o2')['status'], 'proposed')
        self.assertEqual(reloaded.graph_view()['P01']['options'][0]['progress_m'], 0.3)
        self.assertEqual(reloaded.changes[-1]['kind'], 'reinterpret')
        self.assertEqual(len(reloaded.views), 1, 'raw views are untouched')

    def test_a_verdict_never_confirms_itself(self):
        memory = PlaceMemory(self.dir, 'kiwi')
        memory.recognize(memory.add_view(view('aisle', [(0, 'ahead', False)])), [], None, run='r1')
        for _ in range(5):  # same episode, same approach: no independent evidence
            memory.recognize(memory.add_view(view('aisle again', [(0, 'ahead', False)])),
                             [verdict('P01', 'same')], None, run='r1')
        self.assertEqual(memory.calibration['verdict']['same'], {'same': 4.0, 'unsure': 1.0, 'different': 1.0})
        memory.recognize(memory.add_view(view('aisle, next day', [(0, 'ahead', False)])),
                         [verdict('P01', 'same')], None, run='r2')  # another episode: corroborates all of them
        self.assertGreater(memory.calibration['verdict']['same']['same'], 4.0)

    def test_blocked_option(self):
        memory = PlaceMemory(self.dir, 'kiwi')
        memory.recognize(memory.add_view(view('start', [(0, 'ahead', False)])), [], None)
        memory.depart('P01', 'P01.o1')
        memory.blocked()
        self.assertEqual(memory.option('P01', 'P01.o1')['status'], 'blocked')
        self.assertIsNone(memory.pending)
        self.assertEqual(memory.frontier(), [])

    def test_places_not_retrieved_are_ruled_out(self):
        memory = PlaceMemory(self.dir, 'kiwi')
        self.explore_two_places(memory)
        other = memory.add_view(view('somewhere', [(0, 'on', False)]))
        result = memory.recognize(other, [], None)  # the model retrieved nothing: not a remembered place
        self.assertEqual(result['place_id'], 'P03')
        self.assertTrue(result['new_place'])

    def test_object_identity_is_the_models_judgement(self):
        memory = PlaceMemory(self.dir, 'kiwi')
        self.explore_two_places(memory)
        back = memory.add_view(view('bright open area', [(0, 'x', False)], objects=['red cube', 'red cube, other']))
        memory.recognize(back, [verdict('P01', 'same', objects=[(0, 'O01'), (1, None)])], None)
        self.assertEqual(memory.objects['O01']['seen'], 2)
        self.assertEqual(memory.objects['O02']['description'], 'red cube, other',
                         'a similar description is a new object unless the model matched it')

    def test_per_turn_summary_stays_short(self):
        memory = PlaceMemory(self.dir, 'kiwi')
        self.explore_two_places(memory)
        summary = memory.summary({'place_id': 'P02'})
        self.assertEqual(summary['counts'], {'places': 2, 'routes': 2, 'objects': 1})
        self.assertEqual(summary['routes'][0], 'T01: P01 P01.o1 -> P02 (1x, 0.667)')
        self.assertNotIn('graph', summary, 'full place content comes through RECALL, not every turn')
        self.assertEqual([row['option_id'] for row in summary['here_options']], ['P02.o1', 'P02.o2'])

    def test_catalog_and_pick(self):
        memory = PlaceMemory(self.dir, 'kiwi')
        self.explore_two_places(memory)
        ids = [item['id'] for item in memory.catalog()]
        self.assertEqual(ids, ['P01', 'P02', 'T01', 'T02', 'O01'])
        picked = memory.pick(['P02', 'T02', 'O01', 'X9'])
        self.assertEqual([item['id'] for item in picked], ['P02', 'T02', 'O01'])
        self.assertTrue(picked[1]['hypothesis'])


class PromptAuditTest(unittest.TestCase):
    """Nothing about the environment's cues may be told to the model (design principle 2)."""

    FORBIDDEN = ['text', 'texts', 'letter', 'letters', 'sign', 'signs', 'signage', 'written', 'writing', 'word',
                 'words', 'character', 'characters', 'digit', 'digits', 'number', 'numbers', 'numeral', 'ocr',
                 'label', 'labels', 'maze', 'corridor', 'corridors', 'junction', 'junctions', 'hallway', 'wall',
                 'walls', '글자', '문자', '텍스트', '표지', '미로', '통로', '갈림길']

    def test_place_prompts_and_schemas_are_neutral(self):
        from harness.plan_loop import PLACE_POLICY
        def readable(node):
            """What the model reads in a schema: property names, titles, descriptions, enum values (not types)."""
            if isinstance(node, dict):
                yield from (str(key) for key in node.get('properties', {}))
                yield from (node[key] for key in ('title', 'description') if isinstance(node.get(key), str))
                yield from (str(value) for value in node.get('enum', []))
                for value in node.values():
                    yield from readable(value)
            elif isinstance(node, list):
                for value in node:
                    yield from readable(value)

        documents = [PLACE_POLICY] + [' '.join(readable(model.model_json_schema())) for model in
                                      (PlaceDescription, PlaceRetrieval, PlaceComparison, TraverseCheck)]
        for document in documents:
            words = set(re.findall(r'[a-z]+|[가-힣]+', document.lower()))
            found = sorted(words & set(self.FORBIDDEN))
            self.assertEqual(found, [], f'environment-specific words in a place prompt: {found}')


class FakeSkills:
    """Applies base commands to a simulated heading; IMU yaw runs opposite to CCW to test sign learning."""

    def __init__(self, runner):
        self.runner = runner

    async def send(self, command, label):
        self.runner.actions += 1
        self.runner.heading += command['theta'] * command['duration_ms'] / 1000
        self.runner.forward += command['x'] * command['duration_ms'] / 1000
        self.runner.sent.append((label, command))


class FakeRunner:
    def __init__(self, radar_points=()):
        self.actions, self.heading, self.forward, self.sent, self.events = 0, 0.0, 0.0, [], []
        self.radar_points = list(radar_points)
        self.limits = SimpleNamespace(max_actions=200)
        self.record = SimpleNamespace(path=Path('/runs/place-test'), event=lambda k, d: self.events.append((k, d)))
        self.robot_id = 'kiwi'
        self.images = [('front', 'aGVsbG8=', 'image/jpeg')]
        self.packet = None
        self._refresh()

    def _refresh(self):
        self.packet = {'observation': {'observation_id': f'obs-{self.actions}',
                                       'imu': {'available': True, 'orientation_deg': [0, 0, wrap_deg(-self.heading)]},
                                       'radar': {'available': True, 'points_xyzd': self.radar_points}}}

    async def observe(self):
        self._refresh()


class ScriptedPlaceModel:
    """Stands in for PlanActRunner.place_turn: answers by the simulated position."""

    def __init__(self, runner, memory, stop_after=2):
        self.runner, self.memory, self.stop_after = runner, memory, stop_after
        self.skills = FakeSkills(runner)
        self.turns, self.trips = [], 0

    def where(self):  # two places; every finished trip moves the robot to the other one
        return 'start' if self.trips % 2 == 0 else 'far'

    async def place_turn(self, kind, model, context, images):
        self.turns.append((kind, context, [label for label, _, _ in images]))
        rid = 'kiwi'
        if kind == 'describe':
            here = self.where()
            back = context.get('came_from_rel_deg')
            options = [{'heading_rel_deg': 0.0, 'description': f'{here} way ahead', 'came_from': False}]
            if back is not None:
                options.append({'heading_rel_deg': back, 'description': 'way I came', 'came_from': True})
            return model.model_validate({'robot_id': rid, 'description': f'the {here} place',
                                         'headings': [{'index': 0, 'description': here}],
                                         'features': [{'feature': f'{here} feature', 'heading_index': 0}],
                                         'options': options, 'objects': [],
                                         'task_refs': list(getattr(self, 'task_refs', []))})
        if kind == 'retrieve':
            self.radar_seen = context['current']['headings'][0]['radar']
            return model.model_validate({'robot_id': rid, 'place_ids': [row['place_id'] for row in context['catalog']],
                                         'note': 'all'})
        if kind == 'compare':
            here = self.where()
            answers = []
            for cand in context['candidates']:
                same = cand['summary'] == f'the {here} place'
                answers.append({'place_id': cand['place_id'], 'verdict': 'same' if same else 'different',
                                'offset_deg': 180.0 if same else None, 'features': [], 'options': [],
                                'objects': [], 'reason': 'scripted'})
            return model.model_validate({'robot_id': rid, 'candidates': answers, 'note': ''})
        decision = 'stop' if context['moves'] >= self.stop_after else 'continue'
        self.trips += decision == 'stop'
        return model.model_validate({'robot_id': rid, 'decision': decision, 'next_step': None, 'reason': 'scripted',
                                     'side_notes': []})


STEP = {'x': 0.1, 'y': 0.0, 'theta': 0.0, 'duration_ms': 1000}


class PlaceSkillsTest(unittest.IsolatedAsyncioTestCase):
    async def test_explore_then_return_by_route(self):
        with tempfile.TemporaryDirectory() as tmp:
            runner = FakeRunner()
            memory = PlaceMemory(tmp, 'kiwi')
            plan = ScriptedPlaceModel(runner, memory)
            skills = PlaceSkills(plan, memory)
            first = await skills.scan_place([0, 90, 180, 270])
            self.assertEqual(first['place_id'], 'P01')
            self.assertEqual(skills.yaw_sign, -1, 'IMU yaw runs clockwise here; the sign is measured')
            self.assertEqual([t[0] for t in plan.turns], ['describe'], 'no comparison when memory is empty')
            self.assertEqual(len(plan.turns[0][2]), 4, 'one image per chosen heading')
            turned = await skills.turn_to('P01', 'P01.o1')
            self.assertEqual(turned['status'], 'ok')
            self.assertEqual(turned['turn']['source'], 'imu')
            self.assertLessEqual(abs(turned['bearing_now_deg']), 1.0)
            moved = await skills.traverse(STEP)
            self.assertEqual(moved['travel']['moves'], 2)
            self.assertIsNone(skills.location(), 'after moving the robot must scan to know where it is')
            arrived = await skills.scan_place([0, 180])
            self.assertEqual(arrived['place_id'], 'P02')
            self.assertEqual(arrived['transition_id'], 'T01')
            reverse = memory.transition_for('P02', 'P02.o2')
            self.assertTrue(reverse['hypothesis'])
            result = await skills.goto_place([reverse['transition_id']], [0, 180], STEP)
            self.assertEqual(result['status'], 'ok', result)
            self.assertEqual(result['legs'][0]['arrived'], 'P01')
            self.assertFalse(memory.transitions[reverse['transition_id']]['hypothesis'])
            self.assertEqual(PlaceMemory(tmp, 'kiwi').graph_view(), memory.graph_view())

    async def test_radar_is_evidence_for_the_model_not_a_host_stop(self):
        with tempfile.TemporaryDirectory() as tmp:
            runner = FakeRunner(radar_points=[[0.0, 0.2, 0.0, 0.0]])
            memory = PlaceMemory(tmp, 'kiwi')
            plan = ScriptedPlaceModel(runner, memory, stop_after=1)
            skills = PlaceSkills(plan, memory)
            result = await skills.traverse(STEP)
            self.assertEqual(result['travel']['moves'], 1, 'the model, not a host threshold, decides to stop')
            check = next(context for kind, context, _ in plan.turns if kind == 'traverse_check')
            near = check['radar']['returns'][0]
            self.assertEqual((near['range_m'], near['azimuth_deg_right'], near['hits']), (0.2, 0.0, 1))

    async def test_turn_reports_residual_without_correction_loop(self):
        with tempfile.TemporaryDirectory() as tmp:
            runner = FakeRunner()
            memory = PlaceMemory(tmp, 'kiwi')
            skills = PlaceSkills(ScriptedPlaceModel(runner, memory), memory)
            result = await skills.turn_by(100)
            self.assertEqual([c['duration_ms'] for _, c in runner.sent], [1000, 1000, 1000, 333])
            self.assertEqual(result['source'], 'imu')
            self.assertLess(abs(result['residual_deg']), 0.1)
            self.assertEqual(len(runner.sent), 4, 'sent once as runtime-sized chunks; no correction loop')

    async def test_departure_from_another_run_is_not_carried_over(self):
        with tempfile.TemporaryDirectory() as tmp:
            runner = FakeRunner()
            memory = PlaceMemory(tmp, 'kiwi')
            memory.recognize(memory.add_view(view('start', [(0, 'ahead', False)])), [], None)
            memory.depart('P01', 'P01.o1', run='/runs/an-earlier-run')
            plan = ScriptedPlaceModel(runner, memory)
            result = await PlaceSkills(plan, memory).scan_place([0])
            retrieve = next(context for kind, context, _ in plan.turns if kind == 'retrieve')
            self.assertIsNone(retrieve['came_from'], 'the robot may have been moved between runs')
            self.assertFalse(result['still_at_departure'])
            self.assertIsNone(memory.pending)

    async def test_turn_to_needs_localisation(self):
        with tempfile.TemporaryDirectory() as tmp:
            runner = FakeRunner()
            memory = PlaceMemory(tmp, 'kiwi')
            skills = PlaceSkills(ScriptedPlaceModel(runner, memory), memory)
            result = await skills.turn_to('P01', 'P01.o1')
            self.assertEqual(result['status'], 'failed')
            self.assertEqual(runner.sent, [])


class MotionRecordingTest(unittest.IsolatedAsyncioTestCase):
    """A: every base motion after a survey becomes the route to the next surveyed place. B: task names."""

    async def asyncSetUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.runner = FakeRunner()
        self.memory = PlaceMemory(self.tmp.name, 'kiwi')
        self.plan = ScriptedPlaceModel(self.runner, self.memory)
        self.skills = PlaceSkills(self.plan, self.memory)

    async def asyncTearDown(self):
        self.tmp.cleanup()

    async def drive(self, x=0.0, y=0.0, theta=0.0, duration_ms=1000):
        """What PlanActRunner.perform does for the drive tool."""
        command = {'action': 'move', 'x': x, 'y': y, 'theta': theta, 'duration_ms': duration_ms,
                   'joints': None, 'cartesian': None}
        await self.plan.skills.send(command, 'drive')
        self.skills.record_motion(command, 'drive', track_heading=True)

    async def test_drive_route_is_remembered_and_replayed(self):
        await self.skills.scan_place([0, 180])
        await self.drive(theta=30.0)            # look around a bit
        await self.drive(x=0.1)                 # then move with plain drive commands
        await self.drive(x=0.1, y=0.02)
        self.assertIsNone(self.skills.location(), 'translated: must survey to know where it is')
        self.plan.trips += 1                    # the scripted world: now somewhere else
        arrived = await self.skills.scan_place([0, 180])
        self.assertEqual(arrived['place_id'], 'P02')
        route = self.memory.transitions[arrived['transition_id']]
        self.assertIsNone(route['option_id'], 'a free-motion route, not through a proposed option')
        motions = route['traversals'][-1]['motions']
        self.assertEqual([(m['x'], m['y'], m['theta'], m['source']) for m in motions],
                         [(0.0, 0.0, 30.0, 'drive'), (0.1, 0.0, 0.0, 'drive'), (0.1, 0.02, 0.0, 'drive')])
        self.assertEqual(route['traversals'][-1]['departure_bearing_deg'], 180.0, 'facing the last surveyed heading')
        self.assertIn('free motion (3 commands)', ' '.join(self.memory.summary()['routes']))
        # back at the start, goto_place repeats exactly what was experienced
        self.plan.trips += 1
        await self.skills.scan_place([0])
        self.assertEqual(self.skills.location()['place_id'], 'P01')
        self.runner.sent.clear()
        self.plan.trips += 1                    # replay leads to the far place again
        result = await self.skills.goto_place([route['transition_id']], [0], {'x': 0.1, 'y': 0, 'theta': 0,
                                                                              'duration_ms': 500})
        self.assertEqual(result['status'], 'ok', result)
        replayed = [(c['x'], c['y'], c['theta']) for label, c in self.runner.sent if label == 'replay']
        self.assertEqual(replayed, [(0.0, 0.0, 30.0), (0.1, 0.0, 0.0), (0.1, 0.02, 0.0)])

    async def test_backing_up_puts_the_way_back_ahead(self):
        await self.skills.scan_place([0])
        await self.drive(x=-0.1)
        self.plan.trips += 1
        await self.skills.scan_place([0, 180])
        describe = [context for kind, context, _ in self.plan.turns if kind == 'describe'][-1]
        self.assertEqual(describe['came_from_rel_deg'], 0.0, 'reversed away from it, so it lies straight ahead')

    async def test_turns_before_turn_to_join_the_same_departure(self):
        await self.skills.scan_place([0, 180])
        await self.drive(theta=20.0)
        await self.skills.turn_to('P01', 'P01.o1')
        pending = self.memory.pending
        self.assertEqual(pending['option_id'], 'P01.o1')
        self.assertEqual([m['source'] for m in pending['motions']][0], 'drive')
        self.assertIn('turn', [m['source'] for m in pending['motions']])
        self.assertEqual(self.memory.summary()['pending_departure']['motions_since_survey'], len(pending['motions']))

    async def test_survey_turns_are_not_travel(self):
        await self.skills.scan_place([0, 90, 180, 270])
        self.assertIsNone(self.memory.pending, 'looking around at a place does not start a departure')

    async def test_task_names_are_bound_to_places(self):
        self.plan.task_refs = ['A']
        first = await self.skills.scan_place([0])
        self.assertEqual(first['names'], ['A'])
        self.assertEqual(self.memory.names(), {'A': ['P01']})
        self.assertEqual(self.skills.name_place('P01', 'start')['names'], {'A': ['P01'], 'start': ['P01']})
        self.assertEqual(self.skills.name_place('P09', 'x')['status'], 'failed')
        self.assertIn('[A] [start]', self.memory.catalog()[0]['line'])

    async def test_plan_loop_drive_feeds_place_memory(self):
        from harness.plan_loop import ActDecision, PlanActRunner
        await self.skills.scan_place([0])
        plan = PlanActRunner.__new__(PlanActRunner)
        sent = []

        class Skills:
            log = []

            async def send(self, command, label):
                sent.append(command)

        plan.skills, plan.place_skills, plan.located, plan.tracker = Skills(), self.skills, {}, None
        plan.runner = SimpleNamespace(geometry={}, packet={'observation': {'observation_id': 'o', 'ego': {}}})
        decision = ActDecision.model_validate({
            'robot_id': 'kiwi', 'observation_id': 'o', 'tool': 'drive', 'reason': 'r', 'expected': '', 'lesson': '',
            'skills_applied': [], 'failed_approach': '', 'same_as_ledger': None, 'label': None, 'bbox_px': None,
            'xyz_m': None, 'approach': None, 'gripper_percent': None,
            'drive': {'x': 0.1, 'y': 0.0, 'theta': 0.0, 'duration_ms': 800}})
        await plan.perform(decision)
        self.assertEqual(len(sent), 1)
        self.assertEqual(self.memory.pending['motions'][0]['source'], 'drive')


class ActDecisionPlaceToolsTest(unittest.TestCase):
    def base(self, **fields):
        values = {'robot_id': 'kiwi', 'observation_id': 'o', 'tool': 'scan_place', 'reason': 'r', 'expected': '',
                  'lesson': '', 'skills_applied': [], 'failed_approach': '', 'same_as_ledger': None, 'label': None,
                  'bbox_px': None, 'xyz_m': None, 'approach': None, 'gripper_percent': None, 'drive': None}
        values.update(fields)
        return values

    def test_arguments(self):
        from harness.plan_loop import ActDecision
        decision = ActDecision.model_validate(self.base(headings=[0.0, 120.0, 240.0]))
        self.assertEqual(decision.arguments(), {'headings': [0.0, 120.0, 240.0]})
        with self.assertRaises(ValueError):
            ActDecision.model_validate(self.base())
        with self.assertRaises(ValueError):
            ActDecision.model_validate(self.base(tool='turn_to', place_id='P01'))
        drive = {'x': 0.1, 'y': 0.0, 'theta': 0.0, 'duration_ms': 800}
        with self.assertRaises(ValueError):
            ActDecision.model_validate(self.base(tool='traverse'))
        self.assertEqual(ActDecision.model_validate(self.base(tool='traverse', drive=drive)).arguments(),
                         {'drive': drive})
        goto = ActDecision.model_validate(self.base(tool='goto_place', route=['T01'], headings=[0.0], drive=drive))
        self.assertEqual(goto.arguments(), {'route': ['T01'], 'headings': [0.0], 'drive': drive})
        named = ActDecision.model_validate(self.base(tool='name_place', place_id='P02', name='A'))
        self.assertEqual(named.arguments(), {'place_id': 'P02', 'name': 'A'})
        with self.assertRaises(ValueError):
            ActDecision.model_validate(self.base(tool='name_place', place_id='P02'))
        old = ActDecision.model_validate(self.base(tool='observe'))
        self.assertIsNone(old.headings, 'decisions without the new fields stay valid')


if __name__ == '__main__':
    unittest.main()
