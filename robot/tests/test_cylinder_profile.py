from types import SimpleNamespace
import numpy as np
import pytest
from rebot_line_robot.skills.wrist_pick_and_place.depth_clearance import _corners
from rebot_line_robot.skills.wrist_pick_and_place.support_surface import cylinder_radius_profile
from rebot_line_robot.skills.wrist_pick_and_place.surface_place import pickup_body_clearance


def bottle_points():
    angle=np.linspace(0,2*np.pi,120,endpoint=False)
    return np.vstack([np.c_[r*np.cos(angle),r*np.sin(angle),np.full(len(angle),z)]
                      for z in np.arange(.005,.181,.005) for r in [.035 if z<.12 else .015]])


def test_neck_profile_keeps_wide_base_and_rejects_real_neck_collision():
    points=bottle_points(); body=_corners([-.038,-.038,-.003],[.038,.038,.183])
    profile=cylinder_radius_profile(points,body,.003,30)
    assert all(row[2]>=.038-1e-9 for row in profile if row[0]<.11)
    assert max(row[2] for row in profile if row[0]>.14)<.020
    fingers=_corners([-.01,.025,.145],[.01,.028,.175])
    clearance=SimpleNamespace(pose=SimpleNamespace(fk=lambda q: np.eye(4)),margin=.003)
    legs={k:SimpleNamespace(path=SimpleNamespace(points=[np.zeros(6)])) for k in ['pregrasp','grasp']}
    assert pickup_body_clearance(clearance,legs,body,fingers,.038)['status']=='target_approach_collision'
    assert pickup_body_clearance(clearance,legs,body,fingers,.038,profile=profile)['status']=='passed'
    fingers[:,1]-=.012
    assert pickup_body_clearance(clearance,legs,body,fingers,.038,profile=profile)['status']=='target_approach_collision'


def test_missing_depth_uses_full_radius_and_neighboring_shoulder_is_inflated():
    points=bottle_points();body=_corners([-.038,-.038,-.003],[.038,.038,.183])
    points=points[(points[:,2]<.14)|(points[:,2]>.17)]
    profile=cylinder_radius_profile(points,body,.003,30)
    assert all(row[2]==pytest.approx(.038) for row in profile if .15<row[0]<.16)
    assert any(row[2]>=.038-1e-9 for row in profile if row[0]<.12<row[1])
