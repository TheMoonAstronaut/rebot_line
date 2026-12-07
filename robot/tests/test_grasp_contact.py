from pathlib import Path
from types import SimpleNamespace
from xml.etree import ElementTree as ET
import numpy as np
import pytest
from rebot_line_robot.skills.wrist_pick_and_place.grasp_contact import contact_x
from rebot_line_robot.gripper_geometry import geometry_urdf
from rebot_line_robot.perception.rgbd import RgbdFrame
from rebot_line_robot.perception.observe import LiveWristFrame
from rebot_line_robot.perception.localization import DepthWindow
from rebot_line_robot.perception.yolo import Detection
from rebot_line_robot.skills.wrist_pick_and_place.grasp_preview import preview_grasp_instance


@pytest.mark.parametrize('value',[True,-.001,.041,float('nan'),float('inf'),'0.02'])
def test_invalid_contact_reference_is_rejected(value):
    with pytest.raises(ValueError,match='contact_point'):contact_x({'grasp_preview':{'contact_point_tool_x_m':value}})


def test_zero_contact_preserves_default_and_box_top_is_not_implicitly_changed():
    assert contact_x({})==0
    with pytest.raises(ValueError,match='inside_box'):contact_x({'grasp_preview':{'contact_point_tool_x_m':.02},'placement':{'mode':'on_top'}})


def test_contact_reference_maps_back_to_observed_point_before_actual_ik(monkeypatch):
    mask=np.zeros((50,50),bool);mask[15:35,22:28]=True
    frame=RgbdFrame(np.zeros((50,50,3),np.uint8),np.full((50,50),.3),np.array([[300.,0,25],[0,300.,25],[0,0,1.]]))
    sample=LiveWristFrame(frame,np.eye(4),'test',joints_rad=np.zeros(6));target=Detection('yellow banana',.9,(22,15,28,35),mask)
    config=dict(image_border_px=1,insertion_depth_m=0.,jaw_contact_half_span_m=.02,opening_clearance_m=.024,max_jaw_width_m=.09,pregrasp_offset_m=.08,contact_point_tool_x_m=.02)
    observer=SimpleNamespace(grasp_preview_config=config,gripper_rs_config={},limits=DepthWindow(.07,.65,5),arm_profile=Path('unused'))
    captured=[]
    def ik(arm,q,pre,grasp):captured.append((pre.copy(),grasp.copy()));return {'status':'ik_preview_ready'}
    monkeypatch.setattr('rebot_line_robot.skills.wrist_pick_and_place.grasp_preview.check_ik',ik)
    result=preview_grasp_instance(observer,sample,target,approach_tilt_ratio=.35)
    assert result['status']=='ik_preview_ready'
    contact=np.array(result['observed_contact_base_matrix']);grasp=np.array(result['grasp_base_matrix']);pre=np.array(result['pregrasp_base_matrix'])
    np.testing.assert_allclose(grasp[:3,3]+grasp[:3,0]*.02,contact[:3,3],atol=1e-12)
    np.testing.assert_allclose(pre[:3,3],grasp[:3,3]-grasp[:3,0]*.08,atol=1e-12)
    np.testing.assert_allclose(captured[0][1],grasp)


def test_mesh_override_cannot_change_joint_or_mount_coordinates(tmp_path):
    from rebot_line_robot.model_assembly import export_arm_model
    r=Path(__file__).resolve().parents[2];stock=r/'sdk/reBotArm_control_py/urdf/RS/urdf/ReBot_Arm_RS.urdf'
    soft=export_arm_model(stock,r/'robot/configs/grippers/soft.yaml',tmp_path/'soft.urdf')
    arm=dict(urdf=str(stock),gripper_geometry_urdf=str(soft));profile=tmp_path/'arm.yaml'
    assert geometry_urdf(arm,profile)==soft
    tree=ET.parse(soft);tree.getroot().find("joint[@name='joint2']/origin").set('xyz','0 0 0');tree.write(soft)
    with pytest.raises(ValueError,match='preserve'):geometry_urdf(arm,profile)
