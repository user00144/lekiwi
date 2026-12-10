"""Experiential place memory: a vision-built place graph without coordinates.

Design: docs/spatial-memory.md, docs/spatial-memory-spec.md.

Layers under ``<memory_dir>/places/<robot>/``:

* ``views.jsonl`` + ``frames/`` (L1): every place survey (``scan_place``) with its headings, frames, radar summary
  and the model's open-vocabulary description, features and movement options. Never deleted.
* ``graph.json`` (L2/L3): places (groups of views judged to be the same location), movement options per place
  (directions the model proposed it could move in), transitions (place + option -> where the robot arrived) and
  object sightings. Rewritten after every change, so the next decision always sees the current graph.
* ``ledger.json`` (M): every recognition with the evidence it used (candidate verdicts, feature verdicts,
  description similarity), every structural change (merge), contradictions, and the pending departure.
* ``graph.md``: a readable rendering.

Nothing here decides what a place is, what is worth noticing or where to go. The model proposes places,
features and options; the host keeps the books and combines evidence. Which remembered places are
compared is retrieved by the model (PLACE_RETRIEVE) from the catalog of all places; recognition is then
Bayesian over {each retrieved place, a new place, two retrieved places being one place}. Places the model did
not retrieve are taken as ruled out by it. Every likelihood is a count table recomputed from the ledger and the
CURRENT view->place assignment, so a later merge also corrects what the evidence is believed to mean. Weak
pseudo-counts are the only prior.
"""
from __future__ import annotations

from datetime import datetime, timezone
import base64
import hashlib
import itertools
import json
import math
from pathlib import Path
import re

from .episode import atomic_json

EMBED_DIM = 512
SIM_BINS = 10
# Prior pseudo-counts for how the model's same/unsure/different verdict relates to the truth: a visual verdict is
# usually right (likelihood ratio 4). Only a starting belief; corroborated recognitions overwrite it with data.
VERDICT_PRIOR = {'same': {'same': 4.0, 'unsure': 1.0, 'different': 1.0},
                 'different': {'same': 1.0, 'unsure': 1.0, 'different': 4.0}}
_TOKEN_RE = re.compile(r'[0-9A-Za-z가-힣_]+')


def _now():
    return datetime.now(timezone.utc).isoformat()


def _safe(robot_id):
    return re.sub(r'[^A-Za-z0-9_.-]', '_', str(robot_id)) or 'robot'


def wrap_deg(angle):
    """-180 < angle <= 180."""
    angle = math.fmod(float(angle), 360.0)
    if angle <= -180:
        angle += 360
    elif angle > 180:
        angle -= 360
    return angle


def embed_text(text, dim=EMBED_DIM):
    """Deterministic offline word / char n-gram hashing embedding (unit vector as a list)."""
    normalized = str(text or '').strip().lower()
    vector = [0.0] * dim
    tokens = _TOKEN_RE.findall(normalized)
    features = []
    for token in tokens:
        features.append((f'tok:{token}', 2.0))
        for n in (2, 3):
            features.extend((f'c{n}:{token[i:i + n]}', 1.0) for i in range(len(token) - n + 1))
    features.extend((f'bi:{a}_{b}', 1.5) for a, b in zip(tokens, tokens[1:]))
    for feature, weight in features:
        raw = int.from_bytes(hashlib.blake2b(feature.encode(), digest_size=8).digest(), 'little')
        vector[raw % dim] += weight if (raw >> 63) & 1 == 0 else -weight
    norm = math.sqrt(sum(v * v for v in vector))
    if norm == 0:
        vector[0] = 1.0
        return vector
    return [v / norm for v in vector]


def cosine(a, b):
    return max(-1.0, min(1.0, sum(x * y for x, y in zip(a, b))))


def view_text(view):
    parts = [view.get('description', '')]
    parts += [h.get('description', '') for h in view.get('headings', [])]
    parts += [f.get('feature', '') for f in view.get('features', [])]
    return ' '.join(part for part in parts if part)


def _bin(similarity):
    return min(SIM_BINS - 1, max(0, int((similarity + 1) / 2 * SIM_BINS)))


class PlaceMemory:
    def __init__(self, memory_dir, robot_id):
        self.robot_id = robot_id
        self.dir = Path(memory_dir) / 'places' / _safe(robot_id)
        self.frames_dir = self.dir / 'frames'
        self.graph_path, self.ledger_path = self.dir / 'graph.json', self.dir / 'ledger.json'
        self.views_path, self.md_path = self.dir / 'views.jsonl', self.dir / 'graph.md'
        graph = self._load(self.graph_path, {})
        self.places = graph.get('places', {})
        self.transitions = graph.get('transitions', {})
        self.objects = graph.get('objects', {})
        self.counters = graph.get('counters', {'P': 0, 'O': 0, 'T': 0, 'V': 0, 'R': 0})
        ledger = self._load(self.ledger_path, {})
        self.recognitions = ledger.get('recognitions', [])
        self.changes = ledger.get('changes', [])
        self.contradictions = ledger.get('contradictions', [])
        self.pending = ledger.get('pending')
        self.views = {}
        if self.views_path.exists():
            for line in self.views_path.read_text(encoding='utf-8').splitlines():
                try:
                    view = json.loads(line)
                except json.JSONDecodeError:
                    continue
                self.views[view['view_id']] = view
        self.assignment = {view_id: place_id for place_id, place in self.places.items() for view_id in place['views']}
        if self._normalize():
            self.save()
        self.calibration = self._recalibrate()

    def _normalize(self):
        """Re-read older graphs with the current meaning: a 'route' that only led back to the place it left is
        progress on that option, and a way back inferred from it is dropped. Raw views/recognitions are untouched."""
        changed = False
        for tid, transition in list(self.transitions.items()):
            src = self.resolve(transition['from_place'])
            if transition.get('hypothesis') or transition['option_id'] is None:
                continue
            arrivals = {self.resolve(p) for p, n in transition['destinations'].items() if n}
            if arrivals and arrivals <= {src}:
                option = self.option(src, transition['option_id'])
                if option is not None:
                    option.setdefault('progress', []).extend(
                        {k: v for k, v in t.items() if k != 'arrived'} | {'view_id': t.get('arrival_view')}
                        for t in transition['traversals'])
                    if option['status'] == 'traversed':
                        option['status'] = 'proposed'
                del self.transitions[tid]
                self.changes.append({'kind': 'reinterpret', 'transition_id': tid, 'at': _now(),
                                     'reason': 'led back to the place it left: kept as progress on the option'})
                changed = True
        for tid, transition in list(self.transitions.items()):
            if transition.get('hypothesis') and transition.get('inferred_from') not in self.transitions:
                option = self.option(transition['from_place'], transition['option_id'])
                if option is not None and option['status'] == 'inferred':
                    option['status'] = 'proposed'
                del self.transitions[tid]
                changed = True
        return changed

    # -- storage -----------------------------------------------------------------------
    @staticmethod
    def _load(path, default):
        try:
            return json.loads(Path(path).read_text(encoding='utf-8'))
        except (OSError, ValueError):
            return default

    def _next(self, prefix):
        self.counters[prefix] = self.counters.get(prefix, 0) + 1
        width = 4 if prefix == 'V' else 2
        return f'{prefix}{self.counters[prefix]:0{width}d}'

    def save(self):
        self.dir.mkdir(parents=True, exist_ok=True)
        atomic_json(self.graph_path, {'version': 1, 'robot_id': self.robot_id, 'places': self.places,
                                      'transitions': self.transitions, 'objects': self.objects,
                                      'counters': self.counters})
        atomic_json(self.ledger_path, {'version': 1, 'robot_id': self.robot_id, 'recognitions': self.recognitions,
                                       'changes': self.changes, 'contradictions': self.contradictions,
                                       'pending': self.pending})
        self.md_path.write_text(self.render(), encoding='utf-8')

    def save_frame(self, view_id, index, data_b64):
        self.frames_dir.mkdir(parents=True, exist_ok=True)
        name = f'{view_id}_{index:02d}.jpg'
        (self.frames_dir / name).write_bytes(base64.b64decode(data_b64))
        return f'frames/{name}'

    def frame_b64(self, rel_path):
        try:
            return base64.b64encode((self.dir / rel_path).read_bytes()).decode()
        except OSError:
            return None

    def empty(self):
        return not self.places

    # -- views ---------------------------------------------------------------------------
    def add_view(self, view):
        """Store one survey (L1). ``view`` has headings [{rel_deg, frame, radar, description}], description,
        features [{feature, heading_index}], options [{heading_rel_deg, description, came_from}], objects."""
        view = dict(view)
        view.setdefault('view_id', self._next('V'))
        view.setdefault('at', _now())
        view['embedding'] = embed_text(view_text(view))
        return view

    def _store_view(self, view):
        self.views[view['view_id']] = view
        self.dir.mkdir(parents=True, exist_ok=True)
        with self.views_path.open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(view, ensure_ascii=False) + '\n')

    def name_place(self, place_id, name, *, run='', view_id=None, source='decision'):
        """Record that the operator task calls this place `name` (the model's judgement, kept with provenance)."""
        place = self.places.get(self.resolve(place_id))
        name = str(name or '').strip()
        if place is None or not name:
            return False
        names = place.setdefault('names', [])
        if not any(n['name'].lower() == name.lower() for n in names):
            names.append({'name': name, 'source': source, 'run': run, 'view_id': view_id, 'at': _now()})
            self.save()
        return True

    def names(self):
        """{name: [place ids]} — several places may carry a name; the model resolves that."""
        index = {}
        for place_id, place in self.places.items():
            for item in place.get('names', []):
                index.setdefault(item['name'], []).append(place_id)
        return index

    def place_view(self, place_id):
        place = self.places[place_id]
        return self.views.get(place['anchor_view'])

    def _similarity(self, view, place_id):
        sims = [cosine(view['embedding'], self.views[v]['embedding'])
                for v in self.places[place_id]['views'] if v in self.views]
        return max(sims) if sims else 0.0

    # -- recognition -----------------------------------------------------------------------
    def _prior(self, came_from):
        """Dirichlet(1) over every known place and 'new', with the counts of where this departure led before."""
        ids = list(self.places)
        counts = {}
        transition = self.transition_for(came_from['place_id'], came_from['option_id']) if came_from else None
        if transition is not None:
            counts = {self.resolve(p): c for p, c in transition['destinations'].items()}
        total = sum(counts.values()) + len(ids) + 1
        prior = {place_id: (counts.get(place_id, 0) + 1) / total for place_id in ids}
        prior['new'] = 1 / total
        return prior

    def retrieval_catalog(self, view, came_from=None):
        """Every place as one line for the PLACE_RETRIEVE turn, with the prior from the departure taken and the
        learned description evidence (likelihood ratio) as hints; no count limit, no cut."""
        prior = self._prior(came_from)
        app = self.calibration['appearance']
        rows = []
        for place_id, place in self.places.items():
            sim = self._similarity(view, place_id)
            rows.append({'place_id': place_id, 'names': [n['name'] for n in place.get('names', [])],
                         'summary': place.get('summary', '')[:200],
                         'views': len(place['views']), 'prior': round(prior[place_id], 4),
                         'description_evidence': round(app['same'][_bin(sim)] / app['different'][_bin(sim)], 2)})
        return rows

    def comparison_view(self, place_id):
        """What one comparison turn sees of a known place: summary, features with reliability, options."""
        place = self.places[place_id]
        return {'place_id': place_id, 'names': [n['name'] for n in place.get('names', [])],
                'summary': place.get('summary', ''),
                'features': [{'feature_id': f['feature_id'], 'feature': f['feature'], 'bearing_deg': f['bearing_deg'],
                              'reliability': self.feature_reliability(place_id, f['feature_id'])}
                             for f in place['features']],
                'options': [{'option_id': o['option_id'], 'bearing_deg': o['bearing_deg'],
                             'description': o['descriptions'][-1] if o['descriptions'] else '', 'status': o['status']}
                            for o in place['options']],
                'objects': [{'object_id': o['object_id'], 'description': o['description'], 'seen': o['seen']}
                            for o in self.objects.values() if self.resolve(o['place_id']) == place_id]}

    def _verdict_term(self, verdict, truth):
        table = self.calibration['verdict'][truth]
        return table[verdict] / sum(table.values())

    def _feature_term(self, place_id, feature_id, verdict, truth):
        if verdict == 'not_visible':
            return 1.0
        stats = self.calibration['features'].get(f'{place_id}:{feature_id}', {})
        if truth == 'same':
            p = (stats.get('hit', 0) + 1) / (stats.get('hit', 0) + stats.get('miss', 0) + 2)
        else:
            p = (stats.get('false_hit', 0) + 1) / (stats.get('false_hit', 0) + stats.get('reject', 0) + 2)
        return p if verdict == 'match' else 1 - p

    def _evidence(self, candidate, truth):
        """Likelihood of one compared candidate's verdict and feature verdicts if it is / is not this place."""
        term = self._verdict_term(candidate['verdict'], truth)
        for item in candidate.get('features', []):
            term *= self._feature_term(candidate['place_id'], item['feature_id'], item['verdict'], truth)
        app = self.calibration['appearance'][truth]
        return term * app[_bin(candidate.get('similarity', 0.0))] / sum(app)

    def posterior(self, compared, came_from=None):
        """Hypotheses: each retrieved (compared) place, 'new', and 'P_a+P_b' (two retrieved places are one)."""
        prior = self._prior(came_from)
        compared = [c for c in compared if c['place_id'] in self.places]
        same = {c['place_id']: self._evidence(c, 'same') for c in compared}
        diff = {c['place_id']: self._evidence(c, 'different') for c in compared}
        all_diff = math.prod(diff.values()) if diff else 1.0
        scores = {place_id: prior[place_id] * all_diff / diff[place_id] * same[place_id] for place_id in same}
        scores['new'] = prior['new'] * all_diff
        for a, b in itertools.combinations(sorted(same), 2):
            scores[f'{a}+{b}'] = (min(prior[a], prior[b]) * all_diff / diff[a] / diff[b] * same[a] * same[b])
        total = sum(scores.values()) or 1.0
        return {key: value / total for key, value in sorted(scores.items(), key=lambda kv: -kv[1])}

    def recognize(self, view, comparison, came_from=None, run=''):
        """Combine evidence, assign the view (real-time graph update) and return what happened.

        comparison: [{place_id, verdict, offset_deg, features:[{feature_id, verdict}],
                      options:[{option_index, place_option_id}], objects:[{object_index, place_object_id}]}]
        for the places the model retrieved and compared."""
        sims = {place_id: self._similarity(view, place_id) for place_id in self.places}  # before the view joins one
        compared = [{**c, 'similarity': sims[c['place_id']]} for c in comparison if c['place_id'] in self.places]
        post = self.posterior(compared, came_from)
        best = next(iter(post))
        confident = post[best] > 0.5
        rec_id = self._next('R')
        merged = None
        if best == 'new':
            place_id = self._create_place(view)
            offset = 0.0
        else:
            members = best.split('+')
            offsets = {c['place_id']: float(c.get('offset_deg') or 0.0) for c in compared}
            place_id = members[0]
            if len(members) == 2:
                merged = members[1]
                # bearing_keep = rel + o_keep and bearing_other = rel + o_other for the same view.
                self.merge(place_id, merged, offset=offsets[place_id] - offsets[merged],
                           reason=f'{rec_id}: the same view matched both places', run=run)
                for cand in compared:
                    if cand['place_id'] == merged:
                        cand['features'] = [{**item, 'feature_id': self._renamed_feature(place_id, item['feature_id'])}
                                            for item in cand.get('features') or []]
            match = next(c for c in compared if c['place_id'] == place_id)
            offset = offsets[place_id]
            self._attach(view, place_id, offset, match)
        self.recognitions.append({
            'recognition_id': rec_id, 'view_id': view['view_id'], 'run': run, 'at': _now(),
            'came_from': came_from, 'compared': [{key: c.get(key) for key in (
                'place_id', 'verdict', 'offset_deg', 'features', 'options', 'objects', 'similarity')} for c in compared],
            'similarities': {p: round(s, 4) for p, s in sims.items()},
            'posterior': {k: round(v, 4) for k, v in post.items()}, 'assigned': place_id,
            'confident': confident, 'merged': merged})
        self._store_view(view)
        self.calibration = self._recalibrate()
        match = next((c for c in compared if c['place_id'] == place_id), {})
        self.observe_objects(view, place_id, {item['object_index']: item.get('place_object_id')
                                              for item in match.get('objects') or []})
        self.save()
        return {'recognition_id': rec_id, 'place_id': place_id, 'new_place': best == 'new', 'merged': merged,
                'confident': confident, 'posterior': {k: round(v, 3) for k, v in list(post.items())[:5]},
                'offset_deg': offset}

    def _create_place(self, view):
        place_id = self._next('P')
        self.places[place_id] = {'place_id': place_id, 'views': [], 'anchor_view': view['view_id'],
                                 'summary': view.get('description', ''), 'features': [], 'options': [],
                                 'created_at': _now()}
        self._attach(view, place_id, 0.0, {})
        return place_id

    def _attach(self, view, place_id, offset, match):
        """Add the view to the place: its options and features in the place frame (bearing = rel + offset)."""
        place = self.places[place_id]
        place['views'].append(view['view_id'])
        self.assignment[view['view_id']] = place_id
        view['place_offset_deg'] = offset
        correspond = {item['option_index']: item.get('place_option_id') for item in match.get('options', [])}
        known = {o['option_id']: o for o in place['options']}
        view['option_ids'] = []
        for index, option in enumerate(view.get('options', [])):
            bearing = round(wrap_deg(option['heading_rel_deg'] + offset), 1)
            target = known.get(correspond.get(index))
            if target is None:
                target = {'option_id': f'{place_id}.o{len(place["options"]) + 1}', 'bearing_deg': bearing,
                          'descriptions': [], 'evidence': [], 'status': 'proposed', 'blocked': 0}
                place['options'].append(target)
                known[target['option_id']] = target
            target['descriptions'] = (target['descriptions'] + [option.get('description', '')])[-3:]
            target['evidence'].append(f"{view['view_id']}:{index}")
            view['option_ids'].append(target['option_id'])
        verdicts = {item['feature_id']: item['verdict'] for item in match.get('features', [])}
        for item in view.get('features', []):
            heading = view['headings'][item['heading_index']] if 0 <= item.get('heading_index', -1) < len(
                view['headings']) else None
            bearing = round(wrap_deg((heading['rel_deg'] if heading else 0) + offset), 1)
            place['features'].append({'feature_id': f'{place_id}.f{len(place["features"]) + 1}',
                                      'feature': item['feature'], 'bearing_deg': bearing,
                                      'view_id': view['view_id']})
        view['feature_verdicts'] = verdicts
        for ref in view.get('task_refs') or []:
            if str(ref).strip() and not any(n['name'].lower() == str(ref).strip().lower() for n in place.setdefault('names', [])):
                place['names'].append({'name': str(ref).strip(), 'source': 'scan', 'run': view.get('run'),
                                       'view_id': view['view_id'], 'at': _now()})
        if len(view.get('description', '')) > len(place.get('summary', '')):
            place['summary'] = view['description']

    # -- movement ----------------------------------------------------------------------------
    def option(self, place_id, option_id):
        place = self.places.get(self.resolve(place_id))
        return next((o for o in place['options'] if o['option_id'] == option_id), None) if place else None

    def transition_for(self, place_id, option_id):
        if option_id is None:
            return None  # free routes are keyed by (from, to), see free_routes()
        place_id = self.resolve(place_id)
        return next((t for t in self.transitions.values()
                     if self.resolve(t['from_place']) == place_id and t['option_id'] == option_id), None)

    def depart(self, place_id, option_id, run='', bearing=None):
        """Start (or, for the same place and episode, refine) the departure that the next survey closes."""
        place_id = self.resolve(place_id)
        same = self.pending and self.pending.get('place_id') == place_id and self.pending.get('run') == run
        if same:
            if option_id is not None:
                self.pending['option_id'] = option_id
        else:
            self.pending = {'place_id': place_id, 'option_id': option_id, 'run': run, 'at': _now(),
                            'bearing_deg': bearing, 'motions': []}
        self.save()

    def add_motion(self, motion):
        """Every base command since the last survey (drive, traverse step, turn) belongs to the departure."""
        if self.pending is not None:
            self.pending.setdefault('motions', []).append(motion)
            self.save()

    def blocked(self, run=''):
        if self.pending:
            option = self.option(self.pending['place_id'], self.pending['option_id'])
            if option is not None:
                option['blocked'] = option.get('blocked', 0) + 1
                if option['status'] == 'proposed':
                    option['status'] = 'blocked'
        self.pending = None
        self.save()

    def arrive(self, view, place_id, travel, run=''):
        """Close the pending departure at the recognised arrival place; add the reverse direction as a hypothesis."""
        came_from, self.pending = self.pending, None
        if not came_from:
            self.save()
            return None
        src, option_id = self.resolve(came_from['place_id']), came_from['option_id']
        travel = {**travel, 'motions': came_from.get('motions') or [], 'departure_bearing_deg': came_from.get('bearing_deg')}
        if option_id is None:
            return self._arrive_free(view, src, place_id, travel, run)
        if self.resolve(place_id) == src:
            # Moved along the option but was recognised at the place it left: no new place reached yet.
            # Kept as progress on the option (it stays unexplored), never as a route back to itself.
            option = self.option(src, option_id)
            if option is not None:
                option.setdefault('progress', []).append({'run': run, 'at': _now(), 'view_id': view['view_id'],
                                                          **travel})
            self.save()
            return None
        transition = self.transition_for(src, option_id)
        if transition is None or transition.get('hypothesis'):
            if transition is None:
                transition = {'transition_id': self._next('T'), 'from_place': src, 'option_id': option_id,
                              'destinations': {}, 'traversals': []}
                self.transitions[transition['transition_id']] = transition
            transition['hypothesis'] = False
        before = {self.resolve(p) for p in transition['destinations']}
        transition['destinations'][place_id] = transition['destinations'].get(place_id, 0) + 1
        transition['traversals'].append({'run': run, 'at': _now(), 'arrival_view': view['view_id'],
                                         'arrived': place_id, **travel})
        if before and place_id not in before:
            self.contradictions.append({'at': _now(), 'transition_id': transition['transition_id'],
                                        'from_place': src, 'option_id': option_id,
                                        'destinations': dict(transition['destinations']), 'view_id': view['view_id']})
        option = self.option(src, option_id)
        if option is not None:
            option['status'] = 'traversed'
        self._infer_way_back(view, place_id, src, transition)
        self.save()
        return transition['transition_id']

    def _arrive_free(self, view, src, place_id, travel, run):
        """Arrived by motions that did not go through a proposed option: a free route keyed by (from, to)."""
        place_id = self.resolve(place_id)
        if place_id == src:
            self.save()
            return None
        transition = next((t for t in self.transitions.values() if t['option_id'] is None and not t.get('hypothesis')
                           and self.resolve(t['from_place']) == src and self.destination(t) == place_id), None)
        if transition is None:
            transition = {'transition_id': self._next('T'), 'from_place': src, 'option_id': None,
                          'destinations': {}, 'traversals': [], 'hypothesis': False}
            self.transitions[transition['transition_id']] = transition
        transition['destinations'][place_id] = transition['destinations'].get(place_id, 0) + 1
        transition['traversals'].append({'run': run, 'at': _now(), 'arrival_view': view['view_id'],
                                         'arrived': place_id, **travel})
        self._infer_way_back(view, place_id, src, transition)
        self.save()
        return transition['transition_id']

    def _infer_way_back(self, view, place_id, src, transition):
        back = next((oid for oid, o in zip(view.get('option_ids', []), view.get('options', [])) if o.get('came_from')),
                    None)
        transition['entry_option_id'] = back
        if back is not None and self.transition_for(place_id, back) is None:
            reverse = {'transition_id': self._next('T'), 'from_place': place_id, 'option_id': back,
                       'destinations': {src: 0}, 'traversals': [], 'hypothesis': True,
                       'inferred_from': transition['transition_id']}
            self.transitions[reverse['transition_id']] = reverse
            reverse_option = self.option(place_id, back)
            if reverse_option is not None and reverse_option['status'] == 'proposed':
                reverse_option['status'] = 'inferred'

    def free_routes(self, place_id):
        return [t for t in self.transitions.values()
                if t['option_id'] is None and self.resolve(t['from_place']) == self.resolve(place_id)]

    def reliability(self, transition):
        counts = transition['destinations']
        n = sum(counts.values())
        if transition.get('hypothesis') or n == 0:
            return None
        return round((max(counts.values()) + 1) / (n + 2), 3)

    def destination(self, transition):
        counts = transition['destinations']
        return self.resolve(max(counts, key=counts.get)) if counts else None

    # -- structure -----------------------------------------------------------------------------
    def resolve(self, place_id):
        seen = set()
        while place_id in getattr(self, '_aliases', {}) and place_id not in seen:
            seen.add(place_id)
            place_id = self._aliases[place_id]
        return place_id

    @property
    def _aliases(self):
        return {change['merged']: change['into'] for change in self.changes if change.get('kind') == 'merge'}

    def merge(self, keep, other, *, offset=0.0, reason, run=''):
        """``other`` is the same location as ``keep``: move its views, options, features and transitions.
        ``offset`` turns a bearing in other's frame into keep's frame."""
        keep, other = self.resolve(keep), self.resolve(other)
        if keep == other or other not in self.places:
            return
        source = self.places.pop(other)
        target = self.places[keep]
        target['views'] += source['views']
        for view_id in source['views']:
            self.assignment[view_id] = keep
        renames = {}
        for option in source['options']:
            new_id = f'{keep}.o{len(target["options"]) + 1}'
            renames[option['option_id']] = new_id
            target['options'].append({**option, 'option_id': new_id, 'bearing_deg': wrap_deg(option['bearing_deg'] + offset),
                                      'merged_from': option['option_id']})
        for feature in source['features']:
            target['features'].append({**feature, 'feature_id': f'{keep}.f{len(target["features"]) + 1}',
                                       'bearing_deg': wrap_deg(feature['bearing_deg'] + offset),
                                       'merged_from': feature['feature_id']})
        for view_id in source['views']:
            if view_id in self.views:
                self.views[view_id]['place_offset_deg'] = wrap_deg(self.views[view_id].get('place_offset_deg', 0) + offset)
        for transition in self.transitions.values():
            if transition['from_place'] == other:
                transition['from_place'] = keep
                transition['option_id'] = renames.get(transition['option_id'], transition['option_id'])
            transition['destinations'] = self._merge_counts(transition['destinations'], other, keep)
        for item in self.objects.values():
            if item['place_id'] == other:
                item['place_id'] = keep
        self.changes.append({'kind': 'merge', 'into': keep, 'merged': other, 'reason': reason, 'run': run,
                             'at': _now(), 'offset_deg': offset, 'option_renames': renames})
        # Feature evidence was recorded under the merged place's feature ids.
        for rec in self.recognitions:
            for cand in rec.get('compared', []):
                if cand['place_id'] == other:
                    for item in cand.get('features') or []:
                        item['feature_id'] = self._renamed_feature(keep, item['feature_id'])

    def _renamed_feature(self, keep, feature_id):
        return next((f['feature_id'] for f in self.places[keep]['features'] if f.get('merged_from') == feature_id),
                    feature_id)

    @staticmethod
    def _merge_counts(counts, other, keep):
        if other not in counts:
            return counts
        merged = dict(counts)
        merged[keep] = merged.get(keep, 0) + merged.pop(other)
        return merged

    # -- learned evidence models -----------------------------------------------------------------
    def _approach(self, rec):
        came = rec.get('came_from')
        if not came:
            return ('episode start', rec.get('run'))
        return (self.resolve(came['place_id']), came['option_id'])

    def _corroborated(self):
        """Recognitions whose place was also recognised from a different approach (another departure, or another
        episode start). Only these label the evidence, so a verdict never confirms itself."""
        approaches = {}
        for rec in self.recognitions:
            place = self.resolve(self.assignment.get(rec['view_id'], rec.get('assigned')))
            approaches.setdefault(place, set()).add(self._approach(rec))
        return {rec['recognition_id'] for rec in self.recognitions
                if len(approaches[self.resolve(self.assignment.get(rec['view_id'], rec.get('assigned')))]
                       - {self._approach(rec)}) > 0}

    def _recalibrate(self):
        """Count tables from corroborated comparisons against the CURRENT assignment (self-correcting)."""
        verdict = {truth: dict(table) for truth, table in VERDICT_PRIOR.items()}
        appearance = {'same': [1.0] * SIM_BINS, 'different': [1.0] * SIM_BINS}
        features = {}
        corroborated = self._corroborated()
        for rec in self.recognitions:
            if rec['recognition_id'] not in corroborated:
                continue
            truth_place = self.resolve(self.assignment.get(rec['view_id'], rec.get('assigned')))
            for cand in rec.get('compared', []):
                truth = 'same' if self.resolve(cand['place_id']) == truth_place else 'different'
                verdict[truth][cand['verdict']] = verdict[truth].get(cand['verdict'], 0) + 1
                for item in cand.get('features') or []:
                    if item['verdict'] == 'not_visible':
                        continue
                    stats = features.setdefault(f"{self.resolve(cand['place_id'])}:{item['feature_id']}",
                                                {'hit': 0, 'miss': 0, 'false_hit': 0, 'reject': 0})
                    key = ('hit' if item['verdict'] == 'match' else 'miss') if truth == 'same' else (
                        'false_hit' if item['verdict'] == 'match' else 'reject')
                    stats[key] += 1
            for place_id, sim in (rec.get('similarities') or {}).items():
                truth = 'same' if self.resolve(place_id) == truth_place else 'different'
                appearance[truth][_bin(sim)] += 1
        return {'verdict': verdict, 'appearance': appearance, 'features': features}

    def feature_reliability(self, place_id, feature_id):
        stats = self.calibration['features'].get(f'{place_id}:{feature_id}', {})
        hit, miss = stats.get('hit', 0), stats.get('miss', 0)
        false_hit, reject = stats.get('false_hit', 0), stats.get('reject', 0)
        stable = (hit + 1) / (hit + miss + 2)
        distinct = (reject + 1) / (false_hit + reject + 2)
        return round(stable * distinct, 3)

    def useful_features(self, limit=8):
        """Features that identified places before (model-written text, ranked by learned reliability)."""
        items = []
        for place_id, place in self.places.items():
            for feature in place['features']:
                stats = self.calibration['features'].get(f'{place_id}:{feature["feature_id"]}')
                if stats and stats['hit']:
                    items.append((self.feature_reliability(place_id, feature['feature_id']), feature['feature']))
        items.sort(reverse=True)
        return [{'feature': text, 'reliability': score} for score, text in items[:limit]]

    # -- objects ----------------------------------------------------------------------------------
    def observe_objects(self, view, place_id, correspond=None):
        """Which current object is a remembered one was judged by the model in PLACE_COMPARE (correspond)."""
        correspond = correspond or {}
        for index, item in enumerate(view.get('objects', [])):
            description = str(item.get('description', '')).strip()
            if not description:
                continue
            same = self.objects.get(correspond.get(index))
            if same is None:
                object_id = self._next('O')
                self.objects[object_id] = {'object_id': object_id, 'description': description, 'place_id': place_id,
                                           'views': [view['view_id']], 'seen': 1, 'last_seen': _now()}
            else:
                same['views'].append(view['view_id'])
                same['seen'] += 1
                same['last_seen'] = _now()

    # -- views for the planner ----------------------------------------------------------------------
    def frontier(self):
        """Options never moved through: proposed by the model, or the inferred way back of a traversal."""
        return [{'place_id': place_id, 'option_id': o['option_id'], 'bearing_deg': o['bearing_deg'],
                 'status': o['status'], 'description': o['descriptions'][-1] if o['descriptions'] else ''}
                for place_id, place in self.places.items() for o in place['options']
                if o['status'] in ('proposed', 'inferred')]

    def graph_view(self):
        graph = {}
        for place_id, place in self.places.items():
            rows = []
            for option in place['options']:
                transition = self.transition_for(place_id, option['option_id'])
                progress = option.get('progress') or []
                rows.append({'option_id': option['option_id'], 'bearing_deg': option['bearing_deg'],
                             'status': option['status'],
                             'progress_m': round(sum(p.get('commanded_m') or 0 for p in progress), 3),
                             'progress_tries': len(progress),
                             'description': option['descriptions'][-1] if option['descriptions'] else '',
                             'transition_id': transition['transition_id'] if transition else None,
                             'leads_to': self.destination(transition) if transition else None,
                             'hypothesis': bool(transition and transition.get('hypothesis')),
                             'traversals': len(transition['traversals']) if transition else 0,
                             'reliability': self.reliability(transition) if transition else None})
            free = [{'transition_id': t['transition_id'], 'leads_to': self.destination(t),
                     'traversals': len(t['traversals']), 'reliability': self.reliability(t),
                     'motions': len((t['traversals'][-1] if t['traversals'] else {}).get('motions') or [])}
                    for t in self.free_routes(place_id) if not t.get('hypothesis')]
            graph[place_id] = {'summary': place.get('summary', '')[:240], 'views': len(place['views']),
                               'names': [n['name'] for n in place.get('names', [])], 'options': rows,
                               'free_routes': free}
        return graph

    def summary(self, frame=None):
        """Per-turn view, kept short: ids, bearings and one-line notes. Full place / route / object content
        comes through RECALL (P#, T#, O#) or the comparison turn, never in every turn."""
        here = self.resolve(frame['place_id']) if frame else None
        routes = []
        for tid, t in self.transitions.items():
            reliability = self.reliability(t)
            via = t['option_id'] or f"free motion ({len((t['traversals'][-1] if t['traversals'] else {}).get('motions') or [])} commands)"
            routes.append(f"{tid}: {self.resolve(t['from_place'])} {via} -> {self.destination(t)}"
                          + (' (inferred)' if t.get('hypothesis') else f' ({len(t["traversals"])}x, {reliability})'))
        return {'empty': self.empty(), 'counts': {'places': len(self.places), 'routes': len(self.transitions),
                                                  'objects': len(self.objects)},
                'names': self.names(),
                'current': frame,
                'pending_departure': None if not self.pending else {
                    **{k: v for k, v in self.pending.items() if k != 'motions'},
                    'motions_since_survey': len(self.pending.get('motions') or [])},
                'here_options': self.graph_view()[here]['options'] if here in self.places else None,
                'here_free_routes': self.graph_view()[here]['free_routes'] if here in self.places else None,
                'frontier': [f"{o['option_id']} @{o['bearing_deg']:+.0f} {o['status']}: {o['description'][:60]}"
                             for o in self.frontier()],
                'routes': routes,
                'objects': [f"{o['object_id']} @ {self.resolve(o['place_id'])}: {o['description'][:60]}"
                            for o in self.objects.values()],
                'unresolved': [f"{r['view_id']} -> {self.resolve(r['assigned'])}" for r in self.recognitions
                               if not r['confident']][-5:],
                'contradictions': [f"{c['transition_id']}: {c['destinations']}" for c in self.contradictions][-5:]}

    def catalog(self):
        lines = []
        for place_id, place in self.places.items():
            options = place['options']
            open_count = sum(o['status'] in ('proposed', 'inferred') for o in options)
            named = ''.join(f'[{n["name"]}] ' for n in place.get('names', []))
            lines.append({'id': place_id, 'line': f'place {named}· {place.get("summary", "")[:160]} · options {len(options)} '
                                                  f'(unexplored {open_count}) · views {len(place["views"])}'})
        for tid, transition in self.transitions.items():
            option = self.option(transition['from_place'], transition['option_id']) if transition['option_id'] else None
            text = option['descriptions'][-1][:80] if option and option['descriptions'] else 'free motion'
            lines.append({'id': tid, 'line': (
                f'route · {self.resolve(transition["from_place"])} via {transition["option_id"]} ({text}) -> '
                f'{self.destination(transition)} · traversed {len(transition["traversals"])}x'
                + (' · inferred reverse, not yet traversed' if transition.get('hypothesis') else
                   f' · reliability {self.reliability(transition)}'))})
        for object_id, item in self.objects.items():
            lines.append({'id': object_id, 'line': f'object · {item["description"][:100]} · at '
                                                   f'{self.resolve(item["place_id"])} · seen {item["seen"]}x'})
        return lines

    def pick(self, ids):
        items = []
        for item_id in ids:
            if item_id in self.places:
                items.append({'id': item_id, **self.comparison_view(item_id),
                              'out': [row for row in self.graph_view()[item_id]['options']]})
            elif item_id in self.transitions:
                t = self.transitions[item_id]
                items.append({'id': item_id, 'from_place': self.resolve(t['from_place']), 'option_id': t['option_id'],
                              'leads_to': self.destination(t), 'hypothesis': bool(t.get('hypothesis')),
                              'traversals': [{k: v for k, v in tr.items() if k != 'run'} for tr in t['traversals'][-5:]],
                              'reliability': self.reliability(t), 'entry_option_id': t.get('entry_option_id')})
            elif item_id in self.objects:
                items.append({'id': item_id, **self.objects[item_id],
                              'place_id': self.resolve(self.objects[item_id]['place_id'])})
        return items

    def render(self):
        lines = [f'# Place memory ({self.robot_id})', '',
                 'Generated from graph.json after every change. Directions are bearings in each place\'s own frame.', '']
        for place_id, row in self.graph_view().items():
            lines.append(f'## {place_id}')
            lines.append(row['summary'] or '(no description)')
            for option in row['options']:
                target = option['leads_to'] or '?'
                note = ' (inferred)' if option['hypothesis'] else ''
                lines.append(f"- {option['option_id']} @ {option['bearing_deg']:+.0f}° [{option['status']}] "
                             f"{option['description']} -> {target}{note}")
            lines.append('')
        if self.objects:
            lines.append('## Objects')
            lines += [f"- {o['object_id']}: {o['description']} @ {self.resolve(o['place_id'])} (seen {o['seen']}x)"
                      for o in self.objects.values()]
        return '\n'.join(lines) + '\n'
