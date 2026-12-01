"""Validate native T3 stress cases and track the applied disturbances."""

import json
import math
import re

import mujoco

from demo import MAX_DURATION_S, WARMUP_S, euler_angles


NS_PER_S = 1_000_000_000
SCENARIO_NUMBERS = ('sliding_friction', 'roll_deg', 'pitch_deg', 'push_force_n',
                    'push_at_scored_s', 'push_duration_s')


def start_hold_duration(scenario):
    duration = scenario.get('start_hold_s')
    if duration is None:
        return 0.0
    if type(duration) not in (int, float) or not math.isfinite(duration) or duration < 0:
        raise ValueError(f'{scenario["id"]}: start_hold_s must be finite and nonnegative')
    return duration


def control_intervals(scenario):
    intervals = scenario.get('control_intervals_ms')
    if intervals is None:
        return ()
    if not isinstance(intervals, (list, tuple)) or not intervals or any(
        type(value) is not int or value not in (10, 12, 14) for value in intervals
    ):
        raise ValueError(f'{scenario["id"]}: control_intervals_ms must be a nonempty sequence of 10, 12, or 14')
    return intervals


def load_scenarios(path):
    scenarios = json.loads(path.read_text())
    if not isinstance(scenarios, list) or not scenarios:
        raise ValueError('manifest must contain a nonempty JSON list')
    ids = set()
    for row in scenarios:
        if not isinstance(row, dict):
            raise ValueError('each scenario must be a JSON object')
        name = row.get('id')
        if not isinstance(name, str) or not re.fullmatch(r'[a-zA-Z0-9][a-zA-Z0-9_-]*', name) or name in ids:
            raise ValueError(f'invalid or duplicate scenario id: {name!r}')
        if not isinstance(row.get('family'), str) or not row['family']:
            raise ValueError(f'{name}: family must be a nonempty string')
        ids.add(name)
        for field in SCENARIO_NUMBERS:
            value = row.get(field)
            if value is not None and (type(value) not in (int, float) or not math.isfinite(value)):
                raise ValueError(f'{name}: {field} must be finite')
        start_hold_duration(row)
        control_intervals(row)
        friction = row.get('sliding_friction')
        if friction is not None and friction <= 0:
            raise ValueError(f'{name}: sliding_friction must be positive')
        if row.get('push_force_n'):
            start, duration = row.get('push_at_scored_s'), row.get('push_duration_s')
            if start is None or not 0 <= start < MAX_DURATION_S or duration is None or duration <= 0:
                raise ValueError(f'{name}: signed push needs a nonnegative scoring time and positive duration')
    return scenarios


class Disturbances:
    """Set the starting pose and friction, then measure contacts and pushes during the episode."""

    def __init__(self, scenario, model, data, legs, tick_ns):
        roll_deg = scenario.get('roll_deg') or 0.0
        pitch_deg = scenario.get('pitch_deg') or 0.0
        roll, pitch = (math.radians(angle) / 2.0 for angle in (roll_deg, pitch_deg))
        cr, cp = math.cos(roll), math.cos(pitch)
        sr, sp = math.sin(roll), math.sin(pitch)
        data.qpos[3:7] = (cp * cr, cp * sr, sp * cr, -sp * sr)

        self.floor = model.geom('floor').id
        self.feet = [model.geom(leg).id for leg in legs]
        friction = scenario.get('sliding_friction')
        self.expected_friction = float(model.geom_friction[self.feet[0], 0]) if friction is None else friction
        if friction is not None:
            # The higher-priority feet set the sliding coefficient for these contacts.
            model.geom_friction[self.feet, 0] = friction

        mujoco.mj_forward(model, data)
        initial_roll, initial_pitch, initial_yaw = map(math.degrees, euler_angles(*data.qpos[3:7]))
        for field, actual, requested in (('roll', initial_roll, roll_deg), ('pitch', initial_pitch, pitch_deg)):
            if not math.isclose(actual, requested, abs_tol=1e-9):
                raise ValueError(f'{scenario["id"]}: initial {field} is {actual:g}°, requested {requested:g}°')
        self.initial_attitude = {
            'roll_deg': initial_roll, 'pitch_deg': initial_pitch, 'yaw_deg': initial_yaw,
            'verified': True,
        }

        self.tick_ns = tick_ns
        self.trunk_force = data.xfrc_applied[model.body('trunk').id]
        self.push_force = scenario.get('push_force_n') or 0.0
        self.push_start_ns = round((WARMUP_S + (scenario.get('push_at_scored_s') or 0.0)) * NS_PER_S)
        self.push_end_ns = self.push_start_ns + round((scenario.get('push_duration_s') or 0.0) * NS_PER_S)
        self.push_ticks = 0
        self.push_first_ns = self.push_last_ns = None
        self.push_impulse = 0.0
        self.contact_count = 0
        self.contact_min, self.contact_max = math.inf, -math.inf

    def apply_push(self, now_ns):
        self.trunk_force[1] = self.push_force if self.push_start_ns <= now_ns < self.push_end_ns else 0.0
        if self.trunk_force[1]:
            if self.push_first_ns is None:
                self.push_first_ns = now_ns
            self.push_last_ns = now_ns + self.tick_ns
            self.push_ticks += 1
            self.push_impulse += float(self.trunk_force[1]) * self.tick_ns / NS_PER_S

    def record_contacts(self, contacts):
        for contact in contacts:
            if contact.efc_address < 0 or contact.dim < 3:
                continue
            geom1, geom2 = contact.geom
            if (geom1 == self.floor and geom2 in self.feet) or (geom2 == self.floor and geom1 in self.feet):
                self.contact_count += 1
                first, second = map(float, contact.friction[:2])
                self.contact_min = min(self.contact_min, first, second)
                self.contact_max = max(self.contact_max, first, second)

    def report(self):
        friction_verified = bool(self.contact_count) and all(
            math.isclose(value, self.expected_friction, abs_tol=1e-12)
            for value in (self.contact_min, self.contact_max)
        )
        tick_ns = self.tick_ns
        expected_ticks = 0
        if self.push_force:
            # Round both boundaries up to count physics ticks in [start, end).
            start_tick = (self.push_start_ns + tick_ns - 1) // tick_ns
            end_tick = (self.push_end_ns + tick_ns - 1) // tick_ns
            expected_ticks = end_tick - start_tick
            expected_impulse = self.push_force * expected_ticks * tick_ns / NS_PER_S
            push_verified = expected_ticks > 0 and self.push_ticks == expected_ticks and math.isclose(
                self.push_impulse, expected_impulse, abs_tol=1e-9,
            )
        else:
            push_verified = self.push_ticks == 0
        return {
            'verified': friction_verified and push_verified,
            'initial_attitude': self.initial_attitude,
            'friction': {
                'expected': self.expected_friction,
                'effective_min': self.contact_min if self.contact_count else None,
                'effective_max': self.contact_max if self.contact_count else None,
                'foot_ground_contacts': self.contact_count,
                'verified': friction_verified,
            },
            'push': {
                'target_body': 'trunk',
                'world_axis': 'y',
                'first_scored_s': None if self.push_first_ns is None else self.push_first_ns / NS_PER_S - WARMUP_S,
                'end_scored_s': None if self.push_last_ns is None else self.push_last_ns / NS_PER_S - WARMUP_S,
                'applied_steps': self.push_ticks,
                'expected_steps': expected_ticks,
                'impulse_n_s': self.push_impulse,
                'verified': push_verified,
            },
        }
