"""Place-memory skills for the plan-act loop: scan_place, turn_to, traverse, goto_place.

Every motion is one guarded ``Skills.send`` (``EpisodeRunner.execute``) command; the runtime enforces its own
speed and duration limits. The model decides what to look at, what a place is, where it can move, which
remembered places to compare, how to step forward, when to stop and which route to take; the host turns, drives,
records and combines evidence (place_memory.PlaceMemory). A turn is sent once and its measured result reported
(IMU yaw when the IMU follows rotation, else the commanded angle); correcting a residual is the model's call.
"""
from __future__ import annotations

import math
from typing import Literal

from pydantic import BaseModel, ConfigDict, Field

from .place_memory import wrap_deg
from .skill_session import DRIVE_CHUNK_MS, TURN_SPEED_DEG_S  # the existing drive skill's turn speed and chunk


# -- model turns (every field required; optional values nullable) ---------------------------
class HeadingNote(BaseModel):
    model_config = ConfigDict(extra='forbid', strict=True)
    index: int = Field(ge=0)
    description: str = Field(max_length=400)


class FeatureNote(BaseModel):
    model_config = ConfigDict(extra='forbid', strict=True)
    feature: str = Field(min_length=1, max_length=200)
    heading_index: int = Field(ge=0)


class OptionNote(BaseModel):
    model_config = ConfigDict(extra='forbid', strict=True, allow_inf_nan=False)
    heading_rel_deg: float = Field(ge=-360, le=360)
    description: str = Field(min_length=1, max_length=300)
    came_from: bool


class ObjectNote(BaseModel):
    model_config = ConfigDict(extra='forbid', strict=True)
    description: str = Field(min_length=1, max_length=200)
    heading_index: int = Field(ge=0)


class PlaceDescription(BaseModel):
    """SCAN_DESCRIBE: what this place looks like, what would let me recognise it, where I could move."""
    model_config = ConfigDict(extra='forbid', strict=True)
    robot_id: str
    description: str = Field(min_length=1, max_length=800)
    headings: list[HeadingNote] = Field(max_length=12)
    features: list[FeatureNote] = Field(max_length=12)
    options: list[OptionNote] = Field(max_length=12)
    objects: list[ObjectNote] = Field(max_length=12)
    task_refs: list[str] = Field(default_factory=list, max_length=4)  # how the task refers to this place, if it means it


class PlaceRetrieval(BaseModel):
    """PLACE_RETRIEVE: which remembered places could this be? (as many as needed; the rest are ruled out)"""
    model_config = ConfigDict(extra='forbid', strict=True)
    robot_id: str
    place_ids: list[str]
    note: str = Field(max_length=400)


class StepArgs(BaseModel):
    model_config = ConfigDict(extra='forbid', strict=True, allow_inf_nan=False)
    x: float
    y: float
    theta: float
    duration_ms: int = Field(ge=1, le=1000)


class FeatureVerdict(BaseModel):
    model_config = ConfigDict(extra='forbid', strict=True)
    feature_id: str = Field(max_length=32)
    verdict: Literal['match', 'mismatch', 'not_visible']


class OptionMatch(BaseModel):
    model_config = ConfigDict(extra='forbid', strict=True)
    option_index: int = Field(ge=0)
    place_option_id: str | None = Field(max_length=32)


class ObjectMatch(BaseModel):
    model_config = ConfigDict(extra='forbid', strict=True)
    object_index: int = Field(ge=0)
    place_object_id: str | None = Field(max_length=16)


class CandidateVerdict(BaseModel):
    model_config = ConfigDict(extra='forbid', strict=True, allow_inf_nan=False)
    place_id: str = Field(max_length=16)
    verdict: Literal['same', 'different', 'unsure']
    offset_deg: float | None = Field(ge=-360, le=360)
    features: list[FeatureVerdict] = Field(max_length=40)
    options: list[OptionMatch] = Field(max_length=12)
    objects: list[ObjectMatch] = Field(max_length=12)
    reason: str = Field(max_length=400)


class PlaceComparison(BaseModel):
    """PLACE_COMPARE: is the place I am at one of these remembered places?"""
    model_config = ConfigDict(extra='forbid', strict=True)
    robot_id: str
    candidates: list[CandidateVerdict]
    note: str = Field(max_length=400)


class TraverseCheck(BaseModel):
    """TRAVERSE_CHECK: keep moving, stop here (worth surveying), or the way is blocked."""
    model_config = ConfigDict(extra='forbid', strict=True)
    robot_id: str
    decision: Literal['continue', 'stop', 'blocked']
    next_step: StepArgs | None  # the next forward step when continuing (null = repeat the last one)
    reason: str = Field(min_length=1, max_length=400)
    side_notes: list[str] = Field(max_length=4)


def imu_yaw(observation):
    imu = observation.get('imu') or {}
    angles = imu.get('orientation_deg')
    if not imu.get('available', True) or not isinstance(angles, list) or len(angles) < 3:
        return None
    yaw = angles[2]
    return float(yaw) if isinstance(yaw, (int, float)) and math.isfinite(yaw) else None


def radar_points(observation):
    """Radar returns as range / azimuth (TI frame: x right, y boresight), passed to the model as evidence."""
    radar = observation.get('radar') or {}
    if not radar.get('available'):
        return {'available': False, 'returns': []}
    returns = [{'range_m': round(math.hypot(float(p[0]), float(p[1])), 2),
                'azimuth_deg_right': round(math.degrees(math.atan2(float(p[0]), float(p[1]))), 1)}
               for p in radar.get('points_xyzd') or []]
    return {'available': True, 'returns': sorted(returns, key=lambda r: r['range_m'])}


class PlaceSkills:
    def __init__(self, plan, memory):
        self.plan, self.memory = plan, memory          # PlanActRunner, PlaceMemory
        self.heading = 0.0                              # robot heading this episode, CCW deg from the start
        self.yaw_fit = {'product': 0.0, 'moved': 0.0}   # sum(measured*commanded), sum(|measured|) over turns
        self.frame = None                               # {place_id, heading0, offset_deg, confident}
        self.departure = None                           # {place_id, option_id, heading(of travel)}
        self._scanning = False                          # turns inside a survey are looking around, not travel

    @property
    def runner(self):
        return self.plan.runner

    def _obs(self):
        return self.runner.packet['observation']

    def _front(self):
        return next(((data, mime) for name, data, mime in self.runner.images if name == 'front'), None)

    def _event(self, kind, data):
        self.runner.record.event(kind, data)

    def current_bearing(self):
        if self.frame is None:
            return None
        return round(wrap_deg(self.heading - self.frame['heading0'] + self.frame['offset_deg']), 1)

    def location(self):
        if self.frame is None:
            return None
        return {**self.frame, 'bearing_now_deg': self.current_bearing()}

    # -- motion ---------------------------------------------------------------------------
    def record_motion(self, command, source, *, track_heading=False):
        """Attach one base command to the departure from the last surveyed place (any tool, including drive),
        so the next survey can store how the robot got there. Survey turns are not travel."""
        if self._scanning:
            return
        x, y = float(command.get('x') or 0), float(command.get('y') or 0)
        theta, duration = float(command.get('theta') or 0), int(command.get('duration_ms') or 0)
        if self.departure is None:
            if self.frame is None:
                return  # no surveyed place this episode to attach the motion to
            self.departure = {'place_id': self.frame['place_id'], 'option_id': None, 'heading': self.heading}
            self.memory.depart(self.frame['place_id'], None, run=str(self.runner.record.path),
                               bearing=self.current_bearing())
        if x or y:  # direction of travel: the way back is opposite to it (backing up -> it lies ahead)
            self.departure['heading'] = wrap_deg(self.heading + math.degrees(math.atan2(y, x)))
        if track_heading:
            self.heading = wrap_deg(self.heading + theta * duration / 1000)
        self.memory.add_motion({'x': x, 'y': y, 'theta': theta, 'duration_ms': duration, 'source': source})
        if x or y:
            self.frame = None  # translated away from the surveyed spot: scan_place to know where I am

    async def _move(self, x, theta, duration_ms, label):
        command = {'action': 'move', 'x': x, 'y': 0.0, 'theta': theta, 'duration_ms': duration_ms,
                   'joints': None, 'cartesian': None}
        await self.plan.skills.send(command, label)
        await self.runner.observe()
        self.record_motion(command, label)  # turn_by tracks the heading itself (IMU or commanded)

    @property
    def yaw_sign(self):
        """IMU yaw direction relative to CCW, estimated from every turn so far (None while the IMU never moved)."""
        if self.yaw_fit['moved'] == 0 or self.yaw_fit['product'] == 0:
            return None
        return 1 if self.yaw_fit['product'] > 0 else -1

    async def turn_by(self, delta):
        """One requested rotation, sent as runtime-sized chunks of the commanded angle; the measured result is
        reported and kept as the heading. No correction loop: the model sees the residual and decides."""
        delta = wrap_deg(delta)
        commanded = 0.0
        before = imu_yaw(self._obs())
        remaining_ms = round(abs(delta) / TURN_SPEED_DEG_S * 1000)
        while remaining_ms > 0:
            duration = min(DRIVE_CHUNK_MS, remaining_ms)
            theta = math.copysign(TURN_SPEED_DEG_S, delta)
            await self._move(0.0, theta, duration, 'turn')
            commanded += theta * duration / 1000
            remaining_ms -= duration
        after = imu_yaw(self._obs())
        measured = wrap_deg(after - before) if before is not None and after is not None and commanded else None
        if measured is not None:
            self.yaw_fit['product'] += measured * commanded
            self.yaw_fit['moved'] += abs(measured)
        sign = self.yaw_sign
        if measured is not None and sign is not None:
            achieved, source = measured * sign, 'imu'
        else:
            achieved, source = commanded, 'commanded'
        self.heading = wrap_deg(self.heading + achieved)
        return {'requested_deg': round(delta, 1), 'achieved_deg': round(achieved, 1),
                'residual_deg': round(wrap_deg(delta - achieved), 1), 'source': source}

    # -- skills ---------------------------------------------------------------------------
    async def scan_place(self, headings):
        """Look in the model-chosen headings (relative to now), describe, recognise, update memory in real time."""
        runner, memory = self.runner, self.memory
        heading0 = self.heading
        surveyed, images = [], []
        self._scanning = True
        try:
            for index, rel in enumerate(headings):
                surveyed.append(await self._survey_heading(index, rel, heading0, images))
        finally:
            self._scanning = False
        return await self._finish_scan(heading0, surveyed, images)

    async def _survey_heading(self, index, rel, heading0, images):
        turn = await self.turn_by(rel - wrap_deg(self.heading - heading0))
        front = self._front()
        if front is None:
            await self.runner.observe()
            front = self._front()
        item = {'rel_deg': round(wrap_deg(self.heading - heading0), 1), 'requested_rel_deg': rel,
                'turn': turn, 'imu_yaw_deg': imu_yaw(self._obs()), 'radar': radar_points(self._obs()),
                'observation_id': self._obs().get('observation_id'), 'front': front}
        if front is not None:
            images.append((f'HEADING {index} ({item["rel_deg"]:+.0f} deg)', front[0], front[1]))
        return item

    async def _finish_scan(self, heading0, surveyed, images):
        runner, memory = self.runner, self.memory
        arrival = self.departure
        describe = await self.plan.place_turn('describe', PlaceDescription, {
            'phase': 'SCAN_DESCRIBE',
            'headings': [{'index': i, 'rel_deg': s['rel_deg'], 'radar': s['radar']} for i, s in enumerate(surveyed)],
            'came_from_rel_deg': None if arrival is None else round(wrap_deg(arrival['heading'] + 180 - heading0), 1),
            'features_that_identified_places_before': memory.useful_features()}, images)
        view = memory.add_view({
            'run': str(runner.record.path), 'heading0': heading0,
            'headings': [{key: s[key] for key in ('rel_deg', 'imu_yaw_deg', 'radar', 'observation_id')}
                         | {'description': next((h.description for h in describe.headings if h.index == i), '')}
                         for i, s in enumerate(surveyed)],
            'description': describe.description,
            'features': [f.model_dump() for f in describe.features if f.heading_index < len(surveyed)],
            'options': [o.model_dump() for o in describe.options],
            'objects': [o.model_dump() for o in describe.objects],
            'task_refs': [ref.strip() for ref in describe.task_refs if ref.strip()]})
        for i, s in enumerate(surveyed):
            if s['front'] is not None:
                view['headings'][i]['frame'] = memory.save_frame(view['view_id'], i, s['front'][0])
        # A departure only carries over within this episode; a robot moved between runs has no known approach.
        came_from = memory.pending if memory.pending and memory.pending.get('run') == str(runner.record.path) else None
        if memory.pending and came_from is None:
            memory.pending = None
        current = {'description': view['description'], 'headings': view['headings'], 'features': view['features'],
                   'options': view['options'], 'objects': view['objects']}
        candidates, retrieval, comparison = [], None, []
        if not memory.empty():
            catalog = memory.retrieval_catalog(view, came_from)
            retrieval = await self.plan.place_turn('retrieve', PlaceRetrieval, {
                'phase': 'PLACE_RETRIEVE', 'current': current, 'catalog': catalog, 'came_from': came_from}, images)
            hints = {row['place_id']: row for row in catalog}
            candidates = [hints[p] for p in dict.fromkeys(retrieval.place_ids) if p in hints]
        if candidates:
            shown = [memory.comparison_view(c['place_id']) | {'description_evidence': c['description_evidence'],
                                                              'prior': c['prior']} for c in candidates]
            cand_images = list(images)
            for item in shown:
                anchor = memory.place_view(item['place_id']) or {}
                for i, heading in enumerate(anchor.get('headings', [])):
                    data = memory.frame_b64(heading['frame']) if heading.get('frame') else None
                    if data:
                        bearing = wrap_deg(heading['rel_deg'] + anchor.get('place_offset_deg', 0))
                        cand_images.append((f'REMEMBERED {item["place_id"]} bearing {bearing:+.0f} deg', data,
                                            'image/jpeg'))
            answer = await self.plan.place_turn('compare', PlaceComparison, {
                'phase': 'PLACE_COMPARE', 'current': current, 'candidates': shown, 'came_from': came_from},
                cand_images)
            known = {c['place_id'] for c in candidates}
            comparison = [c.model_dump() for c in answer.candidates if c.place_id in known]
        result = memory.recognize(view, comparison, came_from, run=str(runner.record.path))
        travel = (self.departure or {}).get('travel') or {}
        transition_id = memory.arrive(view, result['place_id'], travel, run=str(runner.record.path))
        self.departure = None
        self.frame = {'place_id': result['place_id'], 'heading0': heading0, 'offset_deg': result['offset_deg'],
                      'confident': result['confident'], 'view_id': view['view_id']}
        self._event('place_view', {'view_id': view['view_id'], 'description': view['description'],
                                   'headings': [h.get('frame') for h in view['headings']],
                                   'options': view['options'], 'features': view['features']})
        self._event('place_recognition', {**result, 'retrieved': [c['place_id'] for c in candidates],
                                          'retrieval_note': retrieval.note if retrieval else None,
                                          'comparison': comparison, 'transition_id': transition_id})
        still = came_from is not None and transition_id is None and memory.resolve(result['place_id']) == came_from['place_id']
        return {'status': 'ok', 'view_id': view['view_id'], 'place_id': result['place_id'],
                'names': [n['name'] for n in memory.places[result['place_id']].get('names', [])],
                'still_at_departure': still,
                'new_place': result['new_place'], 'merged': result['merged'], 'confident': result['confident'],
                'posterior': result['posterior'], 'transition_id': transition_id,
                'options': memory.graph_view()[result['place_id']]['options'], 'bearing_now_deg': self.current_bearing()}

    async def turn_to(self, place_id, option_id):
        if self.frame is None or self.memory.resolve(place_id) != self.memory.resolve(self.frame['place_id']):
            return {'status': 'failed', 'error': f'Not localised at {place_id}; scan_place first',
                    'location': self.location()}
        option = self.memory.option(place_id, option_id)
        if option is None:
            return {'status': 'failed', 'error': f'Unknown option {option_id} at {place_id}'}
        turn = await self.turn_by(option['bearing_deg'] - self.current_bearing())
        if self.departure is None:  # no turn was needed, so nothing started the departure yet
            self.departure = {'place_id': self.memory.resolve(place_id), 'option_id': None, 'heading': self.heading}
            self.memory.depart(place_id, None, run=str(self.runner.record.path), bearing=self.current_bearing())
        self.departure.update(option_id=option_id, heading=self.heading)
        self.memory.depart(place_id, option_id, run=str(self.runner.record.path))
        return {'status': 'ok', 'turn': turn, 'bearing_now_deg': self.current_bearing(), 'facing_option': option_id}

    async def traverse(self, step):
        """Move in model-chosen guarded steps ({x, y, theta, duration_ms}); after each the model says
        continue (optionally with the next step) / stop / blocked."""
        moves, notes, start_yaw = 0, [], imu_yaw(self._obs())
        outcome, reason, travelled, turned = 'stopped', '', 0.0, 0.0
        step = dict(step)
        while True:
            if self.runner.actions >= self.runner.limits.max_actions:
                outcome, reason = 'budget', 'no actions left'
                break
            command = {'action': 'move', 'x': step['x'], 'y': step['y'], 'theta': step['theta'],
                       'duration_ms': step['duration_ms'], 'joints': None, 'cartesian': None}
            await self.plan.skills.send(command, 'traverse')
            await self.runner.observe()
            self.record_motion(command, 'traverse')  # heading is settled from the IMU after the loop
            moves += 1
            travelled += math.hypot(step['x'], step['y']) * step['duration_ms'] / 1000
            turned += step['theta'] * step['duration_ms'] / 1000
            front = self._front()
            check = await self.plan.place_turn('traverse_check', TraverseCheck, {
                'phase': 'TRAVERSE_CHECK', 'moves': moves, 'last_step': step, 'radar': radar_points(self._obs()),
                'notes_so_far': notes}, [('CURRENT front', front[0], front[1])] if front else [])
            notes += check.side_notes
            if check.decision != 'continue':
                outcome, reason = ('blocked' if check.decision == 'blocked' else 'stopped'), check.reason
                break
            if check.next_step is not None:
                step = check.next_step.model_dump()
        end_yaw = imu_yaw(self._obs())
        drift = None
        if start_yaw is not None and end_yaw is not None and self.yaw_sign is not None:
            drift = wrap_deg(end_yaw - start_yaw) * self.yaw_sign
        self.heading = wrap_deg(self.heading + (drift if drift is not None else turned))
        travel = {'moves': moves, 'commanded_m': round(travelled, 3), 'commanded_turn_deg': round(turned, 1),
                  'yaw_change_deg': None if drift is None else round(drift, 1), 'side_notes': notes,
                  'outcome': outcome}
        if self.departure is not None:
            self.departure['travel'] = travel
        if outcome == 'blocked':  # the model judged this option not passable
            self.memory.blocked(run=str(self.runner.record.path))
            self.departure = None
        self.frame = None  # left the surveyed place: scan_place to know where I am
        self._event('place_traverse', travel)
        return {'status': 'ok' if outcome in ('stopped', 'blocked') else 'failed', 'travel': travel, 'reason': reason,
                **({'error': reason} if outcome not in ('stopped', 'blocked') else {}),
                'next': 'scan_place to recognise where I arrived'}

    async def _replay(self, transition):
        """A free route is repeated as experienced: face the recorded departure bearing, then send the same
        base commands in order (each one guarded); the arrival survey checks where it led."""
        traversal = next((t for t in reversed(transition['traversals']) if t.get('motions')), None)
        if traversal is None:
            return {'status': 'failed', 'error': f"{transition['transition_id']} has no recorded motions"}
        bearing = traversal.get('departure_bearing_deg')
        if bearing is not None and self.current_bearing() is not None:
            await self.turn_by(bearing - self.current_bearing())
        for motion in traversal['motions']:
            command = {'action': 'move', 'x': motion['x'], 'y': motion['y'], 'theta': motion['theta'],
                       'duration_ms': motion['duration_ms'], 'joints': None, 'cartesian': None}
            await self.plan.skills.send(command, 'replay')
            await self.runner.observe()
            self.record_motion(command, 'replay', track_heading=True)
        self._event('place_replay', {'transition_id': transition['transition_id'], 'motions': len(traversal['motions'])})
        return {'status': 'ok', 'replayed': len(traversal['motions'])}

    def name_place(self, place_id, name):
        if not self.memory.name_place(place_id, name, run=str(self.runner.record.path)):
            return {'status': 'failed', 'error': f'Unknown place {place_id} or empty name'}
        return {'status': 'ok', 'place_id': self.memory.resolve(place_id), 'names': self.memory.names()}

    async def goto_place(self, route, headings, step):
        """Follow a model-chosen chain of transitions; stop at the first unexpected arrival."""
        memory = self.memory
        if self.frame is None:
            return {'status': 'failed', 'error': 'Location unknown; scan_place first'}
        here, legs = memory.resolve(self.frame['place_id']), []
        for transition_id in route:
            transition = memory.transitions.get(transition_id)
            if transition is None or memory.resolve(transition['from_place']) != here:
                return {'status': 'failed', 'error': f'{transition_id} does not start at {here}', 'legs': legs}
            expected = memory.destination(transition)
            if transition['option_id'] is None:
                moved = await self._replay(transition)
            else:
                turn = await self.turn_to(here, transition['option_id'])
                if turn['status'] != 'ok':
                    return {**turn, 'legs': legs}
                moved = await self.traverse(step)
            if moved['status'] != 'ok':
                return {**moved, 'legs': legs}
            seen = await self.scan_place(headings)
            legs.append({'transition_id': transition_id, 'expected': expected, 'arrived': seen['place_id'],
                         'confident': seen['confident']})
            if seen['place_id'] != expected:
                return {'status': 'failed', 'error': f'Expected {expected}, recognised {seen["place_id"]}',
                        'legs': legs, 'location': self.location()}
            here = seen['place_id']
        return {'status': 'ok', 'legs': legs, 'location': self.location()}
