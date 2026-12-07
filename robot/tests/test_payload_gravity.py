from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
from reBotArm_control_py.kinematics import load_robot_model
from rebot_line_robot.payload_gravity import PayloadGravity,validate_payload,check_payload_path
from rebot_line_robot.sdk_trajectory_preview import PreviewKinematics

@pytest.fixture
def kin():
    path=Path(__file__).resolve().parents[2]/'sdk/reBotArm_control_py/urdf/RS/urdf/ReBot_Arm_RS.urdf'
    return PreviewKinematics(load_robot_model(str(path)),'base_link','gripper_end')


def test_payload_matches_potential_energy_gradient_at_rotated_offset_com(kin):
    q=np.array([.34,1.32,.46,.59,-.017,.10]); center=np.array([.01,-.004,-.07]);mass=.38
    payload=PayloadGravity(kin.model,'gripper_end',mass,center)
    def potential(q):
        t=kin.fk(q);return -mass*np.dot(kin.model.gravity.linear,t[:3,:3]@center+t[:3,3])
    fd=np.array([(potential(q+np.eye(6)[j]*1e-6)-potential(q-np.eye(6)[j]*1e-6))/2e-6 for j in range(6)])
    np.testing.assert_allclose(payload(q),fd,atol=1e-8)
    np.testing.assert_array_equal(payload.combine(np.zeros(6),q,0),np.zeros(6))


def test_payload_effort_limit_fails_closed(kin):
    p=PayloadGravity(kin.model,'gripper_end',.4,[0,0,0]);q=np.array([.3,1.3,.5,.6,0,0])
    base=np.sign(p(q))*kin.model.effortLimit[:6]
    with pytest.raises(ValueError,match='effort limits'):p.combine(base,q)


@pytest.mark.parametrize('mass,uncertainty',[(0,.01),(.6,0),(.49,.02),(.3,-.01),(float('nan'),.01)])
def test_invalid_mass_never_reaches_hardware(mass,uncertainty):
    with pytest.raises(ValueError):validate_payload({'placement':{'mode':'on_top'},'payload':{'mass_kg':mass,'mass_uncertainty_kg':uncertainty,'source':'test'}})


def test_missing_mass_does_not_enable_compensation():
    validate_payload({})
    with pytest.raises(ValueError):validate_payload({'placement':{'mode':'on_top'},'payload':{}})


def test_loaded_compensation_ramps_and_freezes_on_fault_without_changing_position_targets():
    from rebot_line_robot.skills.wrist_pick_and_place.live_lift import LiveLift
    from rebot_line_robot.ready_motion import JointFeedback,ReadyLimits
    class Load:
        def combine(self,base,q,fraction):return base+np.full(6,fraction)
    class Drive:
        held_position=np.arange(6,dtype=float)/10
        def set_hold_target(self,q,torque):
            np.testing.assert_array_equal(q,self.held_position)
            self.torque=torque
    live=LiveLift.__new__(LiveLift);live.drive=Drive();live.gravity_at=lambda q:np.zeros(6)
    live._payload=Load();live._payload_fraction=0.;live._payload_last_s=None
    live.limits=ReadyLimits();live.sequence=SimpleNamespace(state='lift',gripper=SimpleNamespace(state='holding'))
    for t in np.arange(0,1.11,.01):
        live.feedback=JointFeedback(np.zeros(6),t);live._refresh_payload(t)
    np.testing.assert_allclose(live.drive.torque,np.ones(6))
    live.sequence.state='fault';live.feedback=JointFeedback(np.zeros(6),1.2)
    live.sequence.gripper.state='released';live._refresh_payload(1.2)
    np.testing.assert_allclose(live.drive.torque,np.ones(6))
    live.sequence.state='retreat'
    for t in np.arange(1.3,2.5,.01):
        live.feedback=JointFeedback(np.zeros(6),t);live._refresh_payload(t)
    np.testing.assert_allclose(live.drive.torque,np.zeros(6),atol=1e-12)


def test_payload_requires_fresh_feedback_before_any_torque_change():
    from rebot_line_robot.skills.wrist_pick_and_place.live_lift import LiveLift
    from rebot_line_robot.ready_motion import JointFeedback,ReadyLimits
    live=LiveLift.__new__(LiveLift);live._payload=object();live.limits=ReadyLimits()
    live.sequence=SimpleNamespace(state='lift');live.feedback=JointFeedback(np.zeros(6),0)
    with pytest.raises(RuntimeError,match='fresh arm feedback'):live._refresh_payload(1)


def test_release_keeps_payload_until_feedback_confirms_separation_then_ramps_down():
    from rebot_line_robot.gripper_cycle import GripperCycle, GripperFeedback, GripperSettings
    from rebot_line_robot.skills.wrist_pick_and_place.live_lift import LiveLift
    from rebot_line_robot.ready_motion import JointFeedback, ReadyLimits

    class Load:
        def combine(self, base, q, fraction):
            return base + fraction

    class Drive:
        held_position = np.zeros(6)

        def set_hold_target(self, q, tau):
            np.testing.assert_array_equal(q, self.held_position)
            self.torque = tau

    live = LiveLift.__new__(LiveLift)
    live.drive = Drive()
    live.gravity_at = lambda q: np.zeros(6)
    live._payload = Load()
    live._payload_fraction = 1.
    live._payload_last_s = 0.
    live.limits = ReadyLimits()
    jaw = GripperCycle(GripperSettings(.09, hold_torque_nm=-1.))
    jaw.state = "holding"
    jaw.feedback = GripperFeedback(0.0, 0.0, 0.0, -.76)
    assert jaw.request_release(0.0)
    live.sequence = SimpleNamespace(state="releasing", gripper=jaw)

    def tick(t, angle, effort):
        live.feedback = JointFeedback(np.zeros(6), t)
        jaw.update(t, GripperFeedback(angle, 1., t, effort))
        live._refresh_payload(t)
        return live._payload_fraction

    # Match the failed opening window: effort goes down before clear travel.
    for t in np.arange(.01, .19, .01):
        assert tick(t, 1.25*t, -.10) == pytest.approx(1.)
    # Adequate travel with continuing load must not count as separation.
    for t in np.arange(.19, .37, .01):
        assert tick(t, .3 + t/2, -.66) == pytest.approx(1.)
    ramp = [tick(t, .4+t, -.10) for t in np.arange(.37, .97, .01)]
    assert ramp[0] == pytest.approx(1.)
    assert any(0 < fraction < 1 for fraction in ramp)
    assert np.all(np.diff(ramp) <= 1e-12)
    assert ramp[-1] == pytest.approx(0.)
    assert jaw.state == "releasing"
