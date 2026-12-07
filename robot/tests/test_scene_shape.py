from pathlib import Path
from types import SimpleNamespace
import hashlib,json,time
import numpy as np
import pytest
from rebot_line_robot.skills.wrist_pick_and_place.scene_shape import convex_layer_gap,transform_layers,load_scene_shape
from rebot_line_robot.skills.wrist_pick_and_place.support_surface import SupportTop,plan_top_release
from rebot_line_robot.skills.wrist_pick_and_place.depth_clearance import _corners


def layer():return {'z_min':.1,'z_max':.2,'polygon':np.array([[-.03,-.03],[.03,-.03],[.03,.03],[-.03,.03]])}


def test_convex_layer_checks_the_outer_polygon_without_inventing_a_circular_corner():
    lo=np.array([[.035,.020,.12]]);hi=np.array([[.040,.025,.18]])
    assert convex_layer_gap(lo,hi,[layer()])==pytest.approx(.005)
    lo[0,0]=.028
    assert convex_layer_gap(lo,hi,[layer()])<=0
    lo[0,2]=.204;hi[0,2]=.22
    assert convex_layer_gap(lo,hi,[layer()])==pytest.approx(.004)


def test_placed_profile_rotates_translates_and_expands_vertical_uncertainty():
    grasp=np.eye(4);release=np.eye(4);release[:2,:2]=[[0,-1],[1,0]];release[:3,3]=[.4,-.1,.2]
    out=transform_layers([layer()],grasp,release,.18,.22)[0]
    np.testing.assert_allclose(out['polygon'],layer()['polygon']@release[:2,:2].T+[.4,-.1])
    assert out['z_min']==pytest.approx(.28);assert out['z_max']==pytest.approx(.42)


def test_verified_footprint_retains_all_outer_vertices_and_rejects_overhang():
    poly=np.array([[-.055,-.0575],[.055,-.0575],[.055,.0575],[-.055,.0575]],dtype=np.float32)
    top=SupportTop(poly,np.zeros(2),np.eye(2),poly.min(0),poly.max(0),np.array([0,0,.1]),.003,1000,.003)
    settings={'release_yaw_deg':0,'release_gap_m':.008,'maximum_release_gap_m':.025,'landing_margin_m':.008}
    payload=_corners([-.042,-.044,-.15],[.042,.044,.03]);fingers=_corners([-.01,-.01,.02],[.01,.01,.04]);foot=np.c_[poly*np.array([.084/.11,.088/.115]),np.zeros(4)]
    assert plan_top_release(np.eye(4),payload,fingers,top,settings,.008,footprint_radius_m=.055)[1]['status']=='target_footprint_outside_support'
    assert plan_top_release(np.eye(4),payload,fingers,top,settings,.008,footprint_vertices=foot)[1]['landing_margin_m']>=.008
    foot[:,:2]*=2
    assert plan_top_release(np.eye(4),payload,fingers,top,settings,.008,footprint_vertices=foot)[1]['status']=='target_footprint_outside_support'


def test_shape_hash_target_and_live_age_are_checked(tmp_path):
    p=tmp_path/'shape.npz';meta={'version':1,'kind':'registered_silhouette_outer_hull','target':'water bottle','voxel_m':.002,'lateral_margin_m':.003,'cap_center_max_difference_m':.002,'views':[{'base_from_optical':np.array([[1,0,0,x],[0,1,0,0],[0,0,1,.45],[0,0,0,1]]).tolist(),'frame_t_s':time.monotonic()-3700,'registration':{'inliers':30,'reprojection_p95_px':1.5}} for x in [0,.15,.22]]};np.savez(p,points=np.zeros((1200,3)),metadata=json.dumps(meta));values={'placement':{'mode':'on_top'},'scene_clearance':{'depth_margin_m':.003},'scene_shape':{'file':str(p),'sha256':hashlib.sha256(p.read_bytes()).hexdigest()}}
    assert load_scene_shape(values,tmp_path/'config.yaml','water bottle',live=False) is not None
    with pytest.raises(ValueError,match='expired'):load_scene_shape(values,tmp_path/'config.yaml','water bottle',live=True)
    with pytest.raises(ValueError,match='different target'):load_scene_shape(values,tmp_path/'config.yaml','red soda can')
    values['scene_shape']['sha256']='bad'
    with pytest.raises(ValueError,match='hash'):load_scene_shape(values,tmp_path/'config.yaml')
