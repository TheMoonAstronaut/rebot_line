"""Signed slide positioning using successful object-minus-slide X references."""
from copy import deepcopy
import math


class DockingError(ValueError):
    pass


def number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise DockingError('invalid_' + name)
    return float(value)


def integer(value, name, lo=0, hi=0xffffffff):
    if type(value) is not int or not lo <= value <= hi:
        raise DockingError('invalid_' + name)
    return value


def require(condition, reason):
    if not condition:
        raise DockingError(reason)


def parameters(profile):
    require(profile.get('version') == 1, 'profile_version')
    scale = number(profile.get('mm_per_pulse'), 'mm_per_pulse')
    require(scale > 0 and profile.get('axis_sign') in (-1, 1)
            and type(profile.get('axis_sign')) is int, 'axis_conversion')
    for field in ('axis_id', 'registration_id', 'frame_id'):
        require(isinstance(profile.get(field), str) and bool(profile[field]), 'missing_' + field)
    require('max_move_mm' in profile, 'invalid_max_move_mm')
    cap = profile['max_move_mm']
    require(cap is None or number(cap, 'max_move_mm') > 0, 'invalid_max_move_mm')
    for field in ('max_speed_mm_s', 'observation_max_age_s', 'axis_max_age_s',
                  'max_capture_skew_s', 'settle_s', 'move_timeout_s', 'arm_guard_max_age_s'):
        require(number(profile.get(field), field) > 0, 'invalid_' + field)
    bounds = profile.get('soft_limits_mm')
    require(isinstance(bounds, list) and len(bounds) == 2, 'soft_limits_not_configured')
    lo, hi = [number(v, 'soft_limit') for v in bounds]
    require(lo < hi, 'invalid_soft_limits')
    return scale, profile['axis_sign'], (lo, hi)


def axis_position(profile, axis, now):
    scale, sign, bounds = parameters(profile)
    require(axis.get('device_id') == profile['axis_id'], 'axis_identity_mismatch')
    age = now - number(axis.get('received_at_s'), 'axis_timestamp')
    require(0 <= age <= profile['axis_max_age_s'], 'axis_stale')
    require(axis.get('type') == 'AXIS' and axis.get('zeroed') == 1, 'axis_not_zeroed')
    integer(axis.get('zero'), 'zero')
    integer(axis.get('pos'), 'position_pulses', -1000000000, 1000000000)
    require(axis.get('linked') == 1 and axis.get('fault') == 0 and axis.get('recovery') == 0, 'axis_not_ready')
    raw = integer(axis.get('raw'), 'inputs', 0, 7)
    require(raw & 5 == 5, 'end_limit_active')
    x = sign * axis['pos'] * scale
    require(bounds[0] <= x <= bounds[1], 'current_outside_soft_limits')
    return x


def observation_x(profile, observation, label, now, execute=False):
    require(observation.get('status') == 'unique' and observation.get('label') == label, 'object_missing_or_ambiguous')
    require(observation.get('registration_id') == profile['registration_id']
            and observation.get('frame_id') == profile['frame_id'], 'visual_registration_mismatch')
    require(observation.get('clock') == 'host_monotonic', 'unsupported_clock')
    age = now - number(observation.get('captured_at_s'), 'frame_timestamp')
    require(0 <= age <= profile['observation_max_age_s'], 'observation_stale')
    confidence = number(observation.get('confidence'), 'confidence')
    threshold = number(profile['confidence_thresholds'][label], 'confidence_threshold')
    require(0 < threshold <= 1 and threshold <= confidence <= 1, 'confidence_too_low')
    require(observation.get('source') in ('live_top', 'rgbd_replay', 'simulation'), 'unknown_observation_source')
    if execute:
        require(observation.get('source') == 'live_top', 'historical_observation_cannot_execute')
    return number(observation.get('x_mm'), 'object_x')


def make_reference(profile, stage, observation, axis, now, *, evidence, positive_x_confirmed=False,
                   physical_success=False):
    require(stage in ('pick', 'place'), 'invalid_stage')
    require(physical_success is True and isinstance(evidence, str) and evidence, 'successful_action_evidence_required')
    label = profile['labels'][stage]
    # Provisioning happens AFTER the successful trial. Validate the two original
    # capture timestamps together, without pretending they are a new live frame.
    sampled_at=max(number(observation.get('captured_at_s'),'frame_timestamp'),
                   number(axis.get('received_at_s'),'axis_timestamp'))
    require(sampled_at <= now, 'reference_capture_in_future')
    slide = axis_position(profile, axis, sampled_at)
    obj = observation_x(profile, observation, label, sampled_at, execute=True)
    require(axis.get('state') == 3 and axis.get('hz') == 0 and axis.get('target') == 0, 'reference_slide_not_stopped')
    require(abs(observation['captured_at_s'] - axis['received_at_s']) <= profile['max_capture_skew_s'], 'capture_skew')
    if stage == 'pick':
        require(positive_x_confirmed is True, 'positive_x_grasp_not_confirmed')
    return dict(stage=stage, label=label, object_x_mm=obj, slide_position_pulses=axis['pos'],
                relative_x_mm=obj-slide, zero=axis['zero'], axis_id=profile['axis_id'],
                registration_id=profile['registration_id'], frame_id=profile['frame_id'],
                axis_sign=profile['axis_sign'], mm_per_pulse=profile['mm_per_pulse'],
                positive_x_confirmed=positive_x_confirmed, physical_success=True, evidence=evidence,
                captured_at_s=sampled_at, recorded_at_s=now,
                camera_serial=observation.get('camera_serial'), geometry_signature=observation.get('geometry_signature'))


def plan_docking(profile, stage, observation, axis, now, *, execute=False):
    now = number(now, 'now')
    require(stage in ('pick', 'place'), 'invalid_stage')
    scale, sign, bounds = parameters(profile)
    if execute:
        require(profile.get('commissioned') is True, 'profile_not_commissioned')
    current = axis_position(profile, axis, now)
    ref = profile.get('references', {}).get(stage)
    require(isinstance(ref, dict), 'reference_not_recorded')
    for key in ('axis_id', 'registration_id', 'frame_id', 'axis_sign', 'mm_per_pulse'):
        require(ref.get(key) == profile.get(key), 'reference_context_changed')
    require(ref.get('stage') == stage and ref.get('label') == profile['labels'][stage]
            and ref.get('physical_success') is True and bool(ref.get('evidence')), 'reference_not_validated')
    require(ref.get('zero') == axis['zero'], 'reference_zero_changed')
    if stage == 'pick':
        require(ref.get('positive_x_confirmed') is True, 'positive_x_grasp_not_confirmed')
    for key in ('camera_serial','geometry_signature'):
        if ref.get(key) is not None:
            require(ref[key] == observation.get(key), 'reference_visual_geometry_changed')
    relative = number(ref.get('relative_x_mm'), 'reference_relative_x')
    require(math.isclose(relative, number(ref.get('object_x_mm'), 'reference_object_x') -
                         sign * integer(ref.get('slide_position_pulses'), 'reference_pulses', -1000000000, 1000000000) * scale,
                         abs_tol=1e-8), 'reference_inconsistent')
    target_mm = observation_x(profile, observation, profile['labels'][stage], now, execute) - relative
    require(bounds[0] <= target_mm <= bounds[1], 'target_outside_soft_limits')
    # Round to the nearest achievable STEP position; do not clamp an unreachable target.
    scaled = target_mm / (sign * scale)
    pulses = int(math.copysign(math.floor(abs(scaled) + .5), scaled))
    quantized = sign * pulses * scale
    require(bounds[0] <= quantized <= bounds[1], 'quantized_target_outside_limits')
    delta = quantized - current
    cap = profile['max_move_mm']
    require(cap is None or abs(delta) <= cap, 'move_distance_exceeded')
    hz = int(math.floor(profile['max_speed_mm_s'] / scale))
    require(1 <= hz <= 854, 'speed_exceeds_firmware_cap')
    budget = abs(pulses - axis['pos'])
    require(budget <= 128000, 'pulse_budget_exceeded')
    return dict(stage=stage, target_x_mm=quantized, target_pulses=pulses, delta_mm=delta,
                direction='positive' if delta > 0 else 'negative' if delta < 0 else 'none',
                budget=budget, hz=hz, zero=axis['zero'], current_pulses=axis['pos'],
                axis_id=profile['axis_id'], planned_at_s=now, observation=deepcopy(observation),
                mode='execution' if execute else 'preview', position_source='C3_STEP_estimate')


class DockingController:
    """Event-driven controller; caller owns USB, heartbeat and physical arm clearance."""
    def __init__(self, profile, *, simulation=False):
        self.profile = deepcopy(profile)
        self.simulation = simulation
        self.axis = None
        self.stable_since = None
        self.stable_reports = 0
        self.last_received = None
        self.active = None
        self.state = 'idle'
        self.move_id = 0
        self.reason = None

    def abort(self, reason):
        self.active = None
        self.state = 'aborted'
        self.reason = reason
        return {'cmd': 'STOP'}

    def observe(self, axis, now):
        stamp = axis.get('received_at_s')
        previous = self.axis
        self.axis = deepcopy(axis)
        # A cached/repeated telemetry record must not count as additional settling evidence.
        fresh = self.last_received is None or (type(stamp) in (int, float) and stamp > self.last_received)
        self.last_received = stamp
        stopped = (axis.get('hz') == 0 and axis.get('target') == 0 and axis.get('state') == 3)
        same = previous is not None and all(previous.get(k) == axis.get(k) for k in ('pos','zero','device_id'))
        if fresh and stopped:
            if same and self.stable_since is not None:
                self.stable_reports += 1
            else:
                self.stable_since, self.stable_reports = stamp, 1
        elif not stopped or not fresh:
            self.stable_since, self.stable_reports = None, 0
        if not self.active:
            return None
        try:
            axis_position(self.profile, axis, now)
            require(fresh, 'telemetry_not_monotonic')
            require(axis['zero'] == self.active['zero'], 'zero_changed_during_move')
            require(axis.get('move_id') == self.move_id, 'move_identity_lost')
            require(axis.get('move_state') in (1, 2), 'firmware_move_aborted')
            if axis.get('move_state') == 2:
                require(axis['pos'] == self.active['target_pulses'], 'arrival_position_mismatch')
                if stopped and self.stable_reports >= 3 and now-self.stable_since >= self.profile['settle_s']:
                    self.active, self.state = None, 'arrived'
        except DockingError as error:
            return self.abort(str(error))
        return self.tick(now)

    def start(self, stage, observation, now, capabilities, arm_clearance):
        require(self.active is None, 'move_already_active')
        require(self.state != 'aborted', 'explicit_session_restart_required')
        require(self.axis is not None, 'no_axis_telemetry')
        require(capabilities.get('position_move') == 1, 'firmware_position_move_unavailable')
        require(self.stable_reports >= 3 and self.stable_since is not None
                and now-self.stable_since >= self.profile['settle_s'], 'slide_not_settled')
        require(arm_clearance.get('valid') is True and arm_clearance.get('state') == 'transport_parked', 'arm_clearance_required')
        age = now-number(arm_clearance.get('t_s'), 'arm_guard_timestamp')
        require(0 <= age <= self.profile['arm_guard_max_age_s'], 'arm_clearance_stale')
        if self.simulation:
            require(observation.get('source') == 'simulation', 'simulation_source_required')
        plan = plan_docking(self.profile, stage, observation, self.axis, now, execute=not self.simulation)
        require(plan['budget'] <= capabilities.get('max_pulses', 0)
                and plan['hz'] <= capabilities.get('max_hz', 0), 'firmware_capability_mismatch')
        if not plan['budget']:
            self.state = 'arrived'
            return None
        self.move_id = max(self.move_id, integer(self.axis.get('move_id', 0), 'move_id')) + 1
        require(self.move_id <= 0xffffffff, 'move_id_exhausted')
        self.active, self.state, self.reason = plan, 'moving', None
        self.stable_since, self.stable_reports = None, 0
        return dict(cmd='MOVE', id=self.move_id, zero=plan['zero'], target=plan['target_pulses'], hz=plan['hz'], budget=plan['budget'])

    def tick(self, now):
        if self.active:
            if now-self.axis['received_at_s'] > self.profile['axis_max_age_s']:
                return self.abort('axis_stale')
            if now-self.active['planned_at_s'] > self.profile['move_timeout_s']:
                return self.abort('move_timeout')
        return None
