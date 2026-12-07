import json
from pathlib import Path
import select
import signal
import subprocess
import sys
import time

import numpy as np
import pytest


from rebot_line_robot.ready_session import joint_margin_entry_target, send_command
FAKE_SESSION = """
import sys
import time
import numpy as np
from rebot_line_robot.gripper_cycle import GripperFeedback, GripperSettings
from rebot_line_robot.joint_feedback import JointRead
from rebot_line_robot.skills.wrist_pick_and_place.lift_sequence import EMPTY_PICKUP_LOWER, EMPTY_RETURN_STAGES, LiftLeg
from rebot_line_robot.skills.wrist_pick_and_place.lift_worker import BACKUP_OBSERVATION_READY
from rebot_line_robot.ready_motion import JointPath, ReadyLimits
from rebot_line_robot.ready_session import run_session

class FakeDrive:
    q = np.zeros(6)
    target = np.zeros(6)
    fault = None

    @property
    def held_position(self):
        return self.target.copy()

    def begin_hold(self, start, gravity, *, stop_requested, recover_interrupted_home):
        if scenario.startswith("place_home_chain"):
            assert not getattr(self, "hold_started", False), "startup homing must share the pickup hold"
            self.hold_started = True
        return self.poll_positions()
    def set_hold_target(self, q, gravity):
        if scenario == 'place_arrival_stopped' and np.max(q) > .052:
            raise RuntimeError('simulated_stop')
        if scenario == 'place_top_open_lost' and getattr(jaw, 'released', False) and np.max(q) < 0.04:
            jaw.lose_opening = True
        if scenario == 'place_open_timeout':
            assert np.max(q) <= 0.02, 'opening timeout must not start the pregrasp motion'
            if jaw.reset_calls and jaw.may_be_enabled:
                assert np.array_equal(q, self.target), 'home started before empty opening Reset'
        if scenario == 'place_empty':
            assert np.max(q) <= 0.04, 'empty closure must not lift'
            if jaw.reset_calls and jaw.may_be_enabled:
                assert np.array_equal(q, self.target), 'arm started retreating before gripper Reset'
        self.target = q.copy()
    def flush_hold(self):
        self.q = self.target.copy()
    def poll_positions(self):
        t = time.monotonic()
        return JointRead(t, t, self.q.copy())
    def release_at_home(self, max_feedback_age_s):
        if scenario == "place_home_chain":
            assert getattr(jaw, "released", False), "drives released before the grasp/place sequence"
        assert np.array_equal(self.target, np.zeros(6))
        assert np.array_equal(self.q, np.zeros(6))
        assert not jaw.may_be_enabled
        if (place and not capture_only) or scenario.startswith('lift_'):
            assert jaw.parked_at_home, 'CAN release must follow the gripper zero return'
            assert jaw.position == 0.0

class FakeGuard:
    def __init__(self, accept=True):
        self.accept = accept
        self.violations = []
    def approve(self, *args):
        if not self.accept:
            self.violations.append('test obstacle')
        return self.accept
    def heartbeat(self): pass
    def begin_motion(self): pass
    def end_motion(self): pass

class FakeJaw:
    settings = GripperSettings(0.09)
    position = 0.0
    torque_nm = 0.0
    may_be_enabled = False
    reset_calls = 0
    parked_at_home = False
    def begin_enable(self):
        if np.array_equal(drive.target, np.zeros(6)):
            self.parked_at_home = True
        else:
            assert scenario not in {'place_clearance_blocked', 'place_auto_again', 'place_auto_old_frame', 'place_once_rejected'}, 'a rejected plan must not enable the jaw before home'
            if scenario == 'place_auto_success':
                assert recaptured, 'jaw enable requires the backup frame'
        self.may_be_enabled = True
    def poll_feedback(self):
        position = self.position - (0.5 if getattr(self, 'lose_opening', False) else 0.0)
        return GripperFeedback(position, 0.0, time.monotonic(), self.torque_nm), 25.0
    def send(self, command):
        self.position = (0.0 if scenario == 'place_open_timeout' and not self.parked_at_home else
                         command.position_rad if command.kp else (0.0 if scenario == 'place_empty' else 2.0))
        self.torque_nm = 0.0 if scenario == 'place_empty' else command.torque_nm
        if command.kp and command.position_rad > 4.8:
            self.released = True
    def begin_disable(self):
        if scenario=='place_pickup_empty':
            assert np.array_equal(drive.target,np.zeros(6)), 'empty recovery must hold the jaws open to zero'
        if scenario.startswith('place_top') and not self.parked_at_home:
            assert np.array_equal(drive.target, goal), 'top release jaws must stay open until retreat completes'
            assert not getattr(self, 'lose_opening', False), 'opening loss must retain the active jaw hold'
    def poll_reset(self):
        self.reset_calls += 1
        if scenario in {'place_empty', 'place_open_timeout','place_pickup_empty'} and self.reset_calls < 4:
            return False
        self.may_be_enabled = False
        return True

scenario = sys.argv[1]
place = scenario.startswith('place_')
observation = scenario.startswith('backup_')
capture_only = scenario.startswith('place_capture_')
automatic = scenario.startswith('place_auto_') or capture_only or scenario == 'place_clearance_blocked'
recaptured = False
goal = np.full(6, 0.02)
path = JointPath.min_jerk(np.full(6, -0.001), goal, 0.23, 100)

def plan_from_hold(q):
    assert np.array_equal(q, np.zeros(6))
    time.sleep(0.05)
    return JointPath.min_jerk(q, goal, 0.23, 100)

def plan_lift(q, *, after_backup=False):
    when = time.monotonic() - (6.0 if scenario.endswith('_stale') else 0.0)
    backed = {'place_auto_success', 'place_auto_again', 'place_auto_old_frame', 'place_capture_backup'}
    if observation or (scenario in backed and not after_backup):
        alternate = np.full(6, 0.04)
        legs = {
            'backup_observation': LiftLeg(JointPath([q, alternate], 0.02), FakeGuard()),
            'return_to_mechanical_zero': LiftLeg(JointPath([alternate, np.zeros(6)], 0.02), FakeGuard()),
        }
        status = 'observation_pose_preview_passed' if observation else BACKUP_OBSERVATION_READY
        return {'status': status, 'frame_t_s': when, 'observation_fallback': {'eligible': True}}, legs, None
    if scenario in {'place_clearance_blocked', 'place_once_rejected'}:
        return {'status': 'no_pick_and_place_with_verified_clearance', 'frame_t_s': when}, {}, None
    transfer = ('transfer',) if place else ()
    names = ('pregrasp', 'grasp', 'lift', *transfer, 'lower', 'retreat', 'return_to_mechanical_zero')
    intermediate = (0.055,) if place else ()
    poses = [q] + [np.full(6, value) for value in (0.03, 0.04, 0.05, *intermediate, 0.04, 0.02, 0.0)]
    legs = {name: LiftLeg(JointPath([q0, q1], 0.02), FakeGuard(not (scenario == 'place_arrival_blocked' and name == 'lower')))
            for name,q0,q1 in zip(names,poses,poses[1:])}
    if place:
        back = (poses[2], poses[1], poses[0], np.zeros(6))
        legs.update({name: LiftLeg(JointPath([q0, q1], 0.02), FakeGuard())
                     for name, q0, q1 in zip(EMPTY_RETURN_STAGES, back, back[1:])})
    if scenario.startswith('place_pickup_'):
        legs[EMPTY_PICKUP_LOWER]=LiftLeg(JointPath(legs['lift'].path.points[::-1],.02),FakeGuard())
    status = 'trajectory_preflight_passed' if place else 'lift_plan_passed'
    class Load:
        def combine(self, base, q, fraction):
            assert 0 <= fraction <= 1
            return base + np.full(6, fraction)
    return {'status': status, 'frame_t_s': when, 'grasp': {'required_jaw_opening_m': 0.0473},
            'verify_pickup':scenario.startswith('place_pickup_'),
            'payload': {'mass_kg': .38} if scenario == 'place_top_payload' else None,
            'placement_mode': 'on_top' if scenario.startswith(('place_top', 'place_home_chain')) else 'inside_box'}, legs, (Load() if scenario == 'place_top_payload' else jaw.settings)

def recapture(q):
    global recaptured
    assert scenario not in {'place_auto_normal', 'place_clearance_blocked', 'place_capture_normal'}
    assert not recaptured and not jaw.may_be_enabled
    assert np.array_equal(q, np.full(6, 0.04))
    recaptured = True
    if scenario == 'place_auto_again':
        return {'status': 'no_pick_and_place_with_verified_clearance', 'frame_t_s': time.monotonic(),
                'observation_fallback': {'eligible': True}}, {}, None
    report, legs, settings = plan_lift(q, after_backup=True)
    if scenario == 'place_auto_old_frame':
        report['frame_t_s'] -= 1.0
    return report, legs, settings

survey_count = 0
def survey(q):
    global survey_count
    survey_count += 1
    if survey_count == 4:
        return plan_lift(q)
    if scenario == "place_survey_reject" and survey_count == 2:
        raise ValueError("occluded bottle")
    alternate = q + .002
    return {"status":"survey_observation_ready","view":survey_count,"frame_t_s":time.monotonic()}, {
        "backup_observation":LiftLeg(JointPath([q,alternate],.02),FakeGuard()),
        "return_to_mechanical_zero":LiftLeg(JointPath([alternate,np.zeros(6)],.02),FakeGuard())},None
def placement_evidence(control, phase, report):
    assert control.exists()
    assert not scenario.startswith('place_arrival'), 'arrival release must never request pre-release evidence'
    if scenario.startswith("place_home_chain"):
        assert phase == "await_placement_check", "unexpected pre-release capture"
        assert report["placement_mode"] == "on_top"
        return {"phase": phase, "position_check": {"status": "position_check_passed"},
                "retreat_check": {"status": "passed" if scenario == "place_home_chain" else "collision"},
                "upright_confirmed": True, "frame_t_s": time.monotonic()}
    assert phase == "await_release"
    assert report["placement_mode"] == "inside_box"
    return {"phase": phase, "position_check": {"status": "position_check_passed"}}

def release_recording(control, report):
    assert control.exists() and jaw.released, 'recording must start after the release command'
    time.sleep(.4)  # Camera startup must not block drive feedback or retreat.
    if scenario == 'place_arrival_recording_error':
        raise RuntimeError('simulated camera failure')
    return {'source': 'simulated_camera', 'frames': 4}

jaw = FakeJaw()
drive = FakeDrive()
chain = scenario.startswith("place_home_chain")
if chain:
    drive.q = drive.target = np.full(6, .01)
    path = JointPath.min_jerk(drive.q, np.zeros(6), .23, 100)
run_session(drive, path, FakeGuard(), lambda _: np.zeros(6), 0.04, path_from_hold=plan_from_hold,
    limits=ReadyLimits(), home_guard=FakeGuard(scenario != 'blocked_home'), home_speed=0.25,
    home_only=scenario == "home_only", home_first=chain, recover_interrupted_home=chain,
    gripper=jaw if not capture_only and (place or scenario.startswith('lift_')) else None,
    lift_prepare=plan_lift if place or observation or scenario.startswith('lift_') else None,
    place_trial=place, observation_trial=observation, backup_recapture=recapture if automatic else None,
    capture_only=capture_only, survey=survey if "survey" in scenario else None,
    execute_once=chain or scenario.startswith(("place_once_", 'place_arrival')),
    placement_evidence=placement_evidence if chain or scenario == "place_once_accepted" or scenario.startswith('place_arrival') else None,
    auto_bottle_cycle=chain,verify_pickup=scenario.startswith('place_pickup_'),
    automatic_release=scenario.startswith('place_arrival'),
    release_recording=release_recording if scenario.startswith('place_arrival') else None)
"""


@pytest.mark.parametrize('scenario', ['place_arrival_ok', 'place_arrival_recording_error',
                                      'place_arrival_blocked', 'place_arrival_stopped'])
def test_arrival_release_needs_no_confirmation_and_recording_does_not_gate_motion(scenario):
    child = subprocess.Popen([sys.executable, '-c', FAKE_SESSION, scenario],
                             stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        assert select.select([child.stdout], [], [], 5)[0]
        control = Path(json.loads(child.stdout.readline())['socket'])
        if scenario.endswith(('blocked', 'stopped')):
            deadline = time.monotonic() + 6
            while time.monotonic() < deadline:
                state = json.loads(send_command(control, 'status'))
                if state['state'] == 'place_fault':
                    break
                time.sleep(.01)
            else:
                pytest.fail('fault did not stop automatic release')
            assert json.loads(send_command(control, 'confirm-release'))['outcome'] == 'release_rejected'
            child.kill()  # This child has only fake drives; never apply to hardware.
        output, error = child.communicate(timeout=8)
        events = [json.loads(line) for line in output.splitlines()]
        if scenario.endswith(('blocked', 'stopped')):
            assert not any(e.get('status') == 'automatic_release_requested' for e in events)
            assert not any(e.get('state') == 'place_releasing' for e in events)
            return
        assert child.returncode == 0, error
        release = next(e for e in events if e.get('status') == 'automatic_release_requested')
        arrival = next(e for e in events if e.get('state') == 'place_await_release')
        assert release['t_s'] - arrival['t_s'] < .1
        assert any(e.get('state') == 'place_retreat' for e in events)
        recording_status = ('release_recording_unavailable' if scenario.endswith('error') else 'release_recording_ready')
        assert any(e.get('status') == recording_status for e in events)
        assert not any(e.get('status') == 'placement_evidence_ready' for e in events)
        assert events[-2]['status'] == 'home_confirmed'
        assert events[-1]['status'] == 'released'
    finally:
        if child.poll() is None:
            child.kill()
            child.wait(timeout=3)


def test_near_limit_entry_moves_each_outside_joint_inward():
    bounds = (np.array([-1, 0, 0, -1, -1, -1]), np.ones(6))
    q = np.array([0.1, -0.001, 0.003, 0.999, 0.1, -0.1])
    entered = joint_margin_entry_target(q, bounds, 0.02)
    np.testing.assert_allclose(entered, [0.1, 0.025, 0.025, 0.975, 0.1, -0.1])
    assert joint_margin_entry_target(entered, bounds, 0.02) is None
    q[1] = -0.02
    with pytest.raises(RuntimeError, match="outside the supported"):
        joint_margin_entry_target(q, bounds, 0.02)


@pytest.mark.parametrize("scenario", ["stop_during_move", "normal_finish", "sigterm", "blocked_home", "home_only"])
def test_operator_commands_on_a_local_socket(scenario):
    child = subprocess.Popen(
        [sys.executable, "-c", FAKE_SESSION, scenario],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
    )
    try:
        assert select.select([child.stdout], [], [], 5)[0], "no control socket announced"
        control = Path(json.loads(child.stdout.readline())["socket"])

        def command(name):
            return json.loads(send_command(control, name))

        def wait_for(state):
            deadline = time.monotonic() + 3
            status = None
            while time.monotonic() < deadline:
                status = command("status")
                if status["state"] == state:
                    return
                time.sleep(0.01)
            pytest.fail(f"expected {state}, got {status}")

        wait_for("holding_start")
        if scenario == "home_only":
            assert command("move-ready")["outcome"] == "move_rejected"
        else:
            assert command("move-ready")["outcome"] == "move_queued"
            wait_for("moving")
        if scenario == "stop_during_move":
            assert command("release-supported")["outcome"] == "unknown_command"
            assert command("stop")["outcome"] == "stop_requested"
            wait_for("stopped")
            assert command("move-ready")["outcome"] == "move_rejected"
        elif scenario != "home_only":
            wait_for("holding")
        if scenario == "sigterm":
            child.send_signal(signal.SIGTERM)
        else:
            assert command("shutdown")["outcome"] == "shutdown_requested"
        wait_for("homing")
        if scenario == "blocked_home":
            wait_for("fault")
            assert "test obstacle" in command("status")["cause"]
            assert child.poll() is None
        else:
            output, error = child.communicate(timeout=3)
            assert child.returncode == 0, error
            events = [json.loads(line).get("status") for line in output.splitlines()]
            assert events[-2:] == ["home_confirmed", "released"]
    finally:
        if child.poll() is None:
            child.kill()  # This test process has no physical drive.
            child.wait(timeout=3)


@pytest.mark.parametrize("scenario", ["place_home_chain", "place_home_chain_blocked", "place_home_chain_stopped"])
def test_same_hold_home_ready_and_automatic_bottle_return(scenario):
    child = subprocess.Popen(
        [sys.executable, "-c", FAKE_SESSION, scenario],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
    )
    try:
        assert select.select([child.stdout], [], [], 5)[0]
        control = Path(json.loads(child.stdout.readline())["socket"])

        def wait_for(wanted, seconds=5):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                if json.loads(send_command(control, "status"))["state"] == wanted:
                    return
                time.sleep(.01)
            pytest.fail(f"expected {wanted}")

        if scenario.endswith("_stopped"):
            wait_for("homing")
            assert json.loads(send_command(control, "stop"))["outcome"] == "stop_requested"
            wait_for("fault")
            assert json.loads(send_command(control, "shutdown"))["outcome"] == "shutdown_requested"
        if scenario.endswith("_blocked"):
            wait_for("place_await_placement_check")
            time.sleep(.15)
            assert json.loads(send_command(control, "status"))["state"] == "place_await_placement_check"
            assert child.poll() is None
            return
        output, error = child.communicate(timeout=8)
        assert child.returncode == 0, error
        events = [json.loads(line) for line in output.splitlines()]
        if scenario.endswith("_stopped"):
            assert not any(e.get("status") == "home_first_completed" for e in events)
            assert not any(e.get("command") == "move-ready" for e in events)
        else:
            completed = next(e for e in events if e.get("status") == "home_first_completed")
            assert completed["continuing_under_hold"] is True
            assert [e["phase"] for e in events if e.get("status") == "placement_evidence_ready"] == ["await_placement_check"]
            assert any(e.get("status") == "automatic_release_requested" for e in events)
            assert any(e.get("status") == "automatic_retreat_requested" for e in events)
        assert events[-2]["status"] == "home_confirmed"
        assert events[-1]["status"] == "released"
    finally:
        if child.poll() is None:
            child.kill()
            child.wait(timeout=3)


@pytest.mark.parametrize('decision', ['accept','empty'])
def test_pickup_checkpoint_on_real_session_socket_and_empty_return(decision):
    child=subprocess.Popen([sys.executable,'-c',FAKE_SESSION,'place_pickup_'+decision],
        stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
    try:
        assert select.select([child.stdout],[],[],5)[0]
        control=Path(json.loads(child.stdout.readline())['socket'])
        def command(name):
            return json.loads(send_command(control,name))
        def wait_for(state):
            until=time.monotonic()+5
            while time.monotonic()<until:
                if command('status')['state']==state:return
                time.sleep(.01)
            pytest.fail(f'expected {state}; process exit {child.poll()}')
        wait_for('holding_start')
        assert command('confirm-pickup')['outcome']=='pickup_rejected'
        command('move-ready');wait_for('holding');command('pick-place-once')
        wait_for('place_await_pickup_check');time.sleep(.15)
        assert command('status')['state']=='place_await_pickup_check'
        assert command('confirm-release')['outcome']=='release_rejected'
        if decision=='empty':
            assert command('confirm-empty-pickup')['outcome']=='empty_pickup_confirmed'
        else:
            assert command('confirm-pickup')['outcome']=='pickup_confirmed'
            wait_for('place_await_release');command('confirm-release')
        output,error=child.communicate(timeout=6)
        assert child.returncode==0,error
        events=[json.loads(line) for line in output.splitlines()]
        assert events[-1]['status']==('empty_grasp_parked' if decision=='empty' else 'released')
        if decision=='empty':
            assert not any(e.get('state')=='place_transfer' for e in events)
            assert any(e.get('state')=='place_empty_pickup_lower_to_grasp' for e in events)
    finally:
        if child.poll() is None:child.kill();child.wait(timeout=3)


@pytest.mark.parametrize("scenario", [
    "place_top_survey", "place_survey_reject", "lift_success", "lift_stale", "lift_stop_with_load", "place_empty", "place_clearance_blocked", "backup_success", "backup_stale",
    "place_auto_success", "place_auto_normal", "place_auto_again", "place_auto_old_frame",
    "place_once_accepted", "place_once_rejected", "place_capture_normal", "place_capture_backup", "place_open_timeout", "place_top", "place_top_open_lost", "place_top_payload",
])
def test_supervised_lift_on_the_existing_session_socket(scenario):
    child = subprocess.Popen(
        [sys.executable, "-c", FAKE_SESSION, scenario],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
    )
    try:
        assert select.select([child.stdout], [], [], 5)[0]
        control = Path(json.loads(child.stdout.readline())["socket"])

        def command(name):
            return json.loads(send_command(control, name))

        def wait_for(state):
            until = time.monotonic() + 4
            while time.monotonic() < until:
                if command("status")["state"] == state:
                    return
            pytest.fail(f"expected {state}")

        place = scenario.startswith("place_")
        backup = scenario.startswith("backup_")
        capture_only = scenario.startswith("place_capture_")
        kind = "backup" if backup else ("place" if place else "lift")
        trial_command = "preflight-once" if capture_only else ("move-backup" if backup else ("pick-place-once" if place else "lift-once"))
        if not scenario.startswith("place_once_"):
            wait_for("holding_start")
            assert command(trial_command)["outcome"] == f"{kind}_rejected"
            assert command("move-ready")["outcome"] == "move_queued"
            wait_for("holding")
            assert command("confirm-support")["outcome"] == "support_rejected"
            if capture_only:
                assert command("pick-place-once")["outcome"] == "unknown_command"
            assert command(trial_command)["outcome"] == f"{kind}_preflight_requested"
        if scenario == "lift_success":
            wait_for("lift_await_support")
            assert command("confirm-support")["outcome"] == "support_confirmed"
        elif scenario == "lift_stop_with_load":
            wait_for("lift_await_support")
            assert command("shutdown")["outcome"] == "shutdown_requested"
            wait_for("lift_fault")
            assert command("confirm-support")["outcome"] == "support_rejected"
            assert child.poll() is None
            return
        elif scenario == "backup_success":
            wait_for("backup_holding")
            assert command("move-backup")["outcome"] == "backup_rejected"
            assert command("shutdown")["outcome"] == "shutdown_requested"
        elif scenario in {"place_once_accepted", "place_top_survey", "place_auto_success", "place_auto_normal", "place_top", "place_top_open_lost", "place_top_payload"}:
            wait_for("place_await_release")
            if scenario == "place_once_accepted":
                # Leave the arm waiting while an offline worker prepares the evidence.
                time.sleep(.1)
                assert command("status")["state"] == "place_await_release"
            if scenario.startswith("place_top"):
                assert command("confirm-placement")["outcome"] == "placement_rejected"
            assert command("confirm-release")["outcome"] == "release_confirmed"
            if scenario.startswith("place_top"):
                wait_for("place_await_placement_check")
                assert child.poll() is None
                if scenario == "place_top_payload":
                    deadline = time.monotonic() + 2
                    while command("confirm-placement")["outcome"] == "placement_rejected":
                        assert time.monotonic() < deadline, 'payload torque did not ramp out'
                        time.sleep(.01)
                else:
                    assert command("confirm-placement")["outcome"] == "placement_confirmed"
            if scenario == "place_top_open_lost":
                wait_for("place_fault")
                assert command("status")["cause"] == "release_opening_changed"
                assert child.poll() is None
                return
        elif scenario == "place_open_timeout":
            wait_for("place_fault")
            assert command("status")["cause"] == "gripper_open_timeout"
            assert command("confirm-release")["outcome"] == "release_rejected"
            # Allow the delayed Reset acknowledgement while both arm and CAN
            # remain held, then request the normal supervised home path.
            time.sleep(0.15)
            assert command("shutdown")["outcome"] == "shutdown_requested"
            wait_for("homing")
        output, error = child.communicate(timeout=5)
        assert child.returncode == 0, error
        events = [json.loads(line) for line in output.splitlines()]
        if scenario.startswith("place_once_"):
            outcomes = [(e["command"], e["outcome"]) for e in events if "command" in e]
            assert outcomes == [("move-ready", "move_queued"), ("pick-place-once", "place_preflight_requested")]
            if scenario == "place_once_rejected":
                assert any(e.get("status") == "place_preflight_rejected" for e in events)
                assert not any(e.get("state") == "place_await_release" for e in events)
            else:
                evidence = [e for e in events if e.get("status") == "placement_evidence_ready"]
                assert [e["phase"] for e in evidence] == ["await_release"]
        if scenario == "lift_success":
            assert events[-2:] == [{"status": "home_confirmed"}, {"status": "released", "trial": "short_lift"}]
        elif scenario == "lift_stale":
            assert {"status": "lift_preflight_rejected", "cause": "scene_frame_expired"} in events
            assert not any(event.get("state", "").startswith("lift_") for event in events)
        elif scenario == "place_empty":
            assert [event["state"] for event in events if event.get("state", "").startswith("place_")][-4:] == [
                "place_await_empty_reset", "place_empty_back_to_pregrasp", "place_empty_back_to_ready",
                "place_empty_return_to_mechanical_zero",
            ]
            assert events[-2:] == [{"status": "home_confirmed"}, {"status": "empty_grasp_parked", "trial": "wrist_pick_and_place"}]
        elif backup:
            assert events[-2:] == [{"status": "home_confirmed"}, {"status": "released"}]
            if scenario == "backup_stale":
                assert {"status": "backup_preflight_rejected", "cause": "scene_frame_expired"} in events
                assert not any(event.get("state") == "backup_holding" for event in events)
        elif scenario.startswith("place_auto_"):
            captures = [event for event in events if event.get("status") == "place_backup_capture_requested"]
            assert len(captures) == (0 if scenario == "place_auto_normal" else 1)
            if scenario in {"place_auto_success", "place_auto_normal"}:
                assert events[-2:] == [{"status": "home_confirmed"}, {"status": "released", "trial": "wrist_pick_and_place"}]
            else:
                cause = "scene_frame_expired" if scenario == "place_auto_old_frame" else "no_pick_and_place_with_verified_clearance"
                assert {"status": "place_preflight_rejected", "cause": cause} in events
                assert not any(event.get("state") == "place_opening" for event in events)
                assert events[-2:] == [{"status": "home_confirmed"}, {"status": "released"}]
        elif scenario == "place_survey_reject":
            assert {"status":"place_preflight_rejected","cause":"occluded bottle"} in events
            assert all(r.get("state") != "place_opening" for r in events)
            assert events[-1]["status"] == "released"
        elif scenario == "place_top_survey":
            assert [r["place_preflight"]["view"] for r in events if r.get("place_preflight",{}).get("status")=="survey_observation_ready"] == [1,2,3]
            assert sum(r.get("status")=="home_confirmed" for r in events)==1
            assert events[-1]["status"]=="released"
        elif scenario in {"place_once_accepted", "place_top", "place_top_payload"}:
            assert events[-2:] == [{"status": "home_confirmed"}, {"status": "released", "trial": "wrist_pick_and_place"}]
        elif scenario == "place_open_timeout":
            assert not any(event.get("state") in {"place_pregrasp", "place_grasp", "place_closing"} for event in events)
            assert any(event.get("status") == "gripper_home_confirmed" for event in events)
            assert events[-2:] == [{"status": "home_confirmed"}, {"status": "released"}]
        elif capture_only:
            count = 2 if scenario == "place_capture_backup" else 1
            assert {"status": "place_capture_verified", "frames": count} in events
            assert not any(event.get("state") == "place_opening" for event in events)
            assert events[-2:] == [{"status": "home_confirmed"}, {"status": "released"}]
        else:
            assert {"status": "place_preflight_rejected", "cause": "no_pick_and_place_with_verified_clearance"} in events
            assert not any(event.get("status") == "place_backup_capture_requested" for event in events)
            assert not any(event.get("state", "").startswith("place_") for event in events)
    finally:
        if child.poll() is None:
            child.kill()
            child.wait(timeout=3)
