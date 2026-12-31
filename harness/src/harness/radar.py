"""Radar returns for a model prompt: nearby points of the merged frames become one row.

The runtime sends every point of the last ~10 standing frames. Those stay in the recorded observation;
only the prompt gets this shorter form.
"""
from __future__ import annotations

import math

CELL_M = 0.15
MAX_RETURNS = 150


def radar_returns(radar, limit=MAX_RETURNS):
    """(rows nearest first, number left out). hits = frames that saw it, latest = seen in the newest frame."""
    points = radar.get('points_xyzd') or []
    frames = radar.get('point_frames') or [radar.get('frame')] * len(points)
    snr = radar.get('snr_db') or [None] * len(points)
    cells = {}
    for point, frame, level in zip(points, frames, snr):
        cells.setdefault(tuple(round(value / CELL_M) for value in point[:3]), []).append((point, frame, level))
    rows = []
    for members in cells.values():
        x, y, z, doppler = (sum(point[axis] for point, _, _ in members) / len(members) for axis in range(4))
        levels = [level for _, _, level in members if level is not None]
        seen = {frame for _, frame, _ in members}
        rows.append({'range_m': round(math.hypot(x, y), 2), 'azimuth_deg_right': round(math.degrees(math.atan2(x, y)), 1),
                     'height_m': round(z, 2), 'doppler_m_s': round(doppler, 2),
                     'snr_db': max(levels) if levels else None, 'hits': len(seen),
                     'latest': radar.get('frame') in seen})
    rows.sort(key=lambda row: row['range_m'])
    return rows[:limit], max(0, len(rows) - limit)


def for_prompt(observation):
    """The observation with its radar points replaced by ``returns``; the original is not changed."""
    radar = (observation or {}).get('radar')
    if not isinstance(radar, dict) or not radar.get('available'):
        return observation
    returns, omitted = radar_returns(radar)
    short = {key: value for key, value in radar.items() if key not in ('points_xyzd', 'point_frames', 'snr_db')}
    return {**observation, 'radar': {**short, 'returns': returns, 'returns_omitted': omitted}}
