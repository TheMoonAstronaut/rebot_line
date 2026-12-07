from types import SimpleNamespace
import numpy as np
import pytest
from rebot_line_robot.commissioning.pickup_evidence import validate_sample


def sample():
    return SimpleNamespace(frame=SimpleNamespace(frame_t_s=10.,camera_model='D405',timestamp_kind='host_receipt'),
        base_from_optical=np.eye(4),base_status='nominal_urdf_static',feedback={'source':'passive_can'},joints_rad=np.zeros(6))


@pytest.mark.parametrize('failure',['stale','replay','pose','wrong_endpoint','old_scene'])
def test_pickup_evidence_rejects_unregistered_replay_stale_or_wrong_endpoint(failure):
    report={'verify_pickup':True,'status':'trajectory_preflight_passed','target':'water bottle','frame_t_s':9.}
    s=sample();now=11.
    if failure=='stale':now=16.
    elif failure=='replay':s.feedback['source']='rgbd_replay'
    elif failure=='pose':s.base_from_optical=None
    elif failure=='wrong_endpoint':s.joints_rad[2]=.03
    elif failure=='old_scene':report['frame_t_s']=10.5
    with pytest.raises(ValueError):validate_sample(report,s,np.zeros(6),now_s=now)


def test_registered_pickup_images_do_not_automatically_confirm_a_grasp():
    report={'verify_pickup':True,'status':'trajectory_preflight_passed','target':'water bottle','frame_t_s':9.}
    assert validate_sample(report,sample(),np.zeros(6),now_s=11.) is None
