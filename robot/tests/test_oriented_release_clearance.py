from pathlib import Path
from types import SimpleNamespace
import json
import numpy as np
import pytest
from rebot_line_robot.ready_motion import JointPath
from rebot_line_robot.skills.wrist_pick_and_place.surface_place import _body_clearance
from rebot_line_robot.skills.wrist_pick_and_place.scene_shape import oriented_convex_layer_gap
from rebot_line_robot.skills.wrist_pick_and_place.depth_clearance import _corners


def test_rotated_real_release_boxes_are_checked_without_their_empty_aabb_corners():
    record=json.loads((Path(__file__).parent/'fixtures/lowered-grasp-release.json').read_text())
    boxes=np.asarray(record['fingers'])
    layers=[{**p,'polygon':np.asarray(p['polygon'])} for p in record['layers']]
    body=np.vstack([np.c_[p['polygon'],np.full(len(p['polygon']),z)]
                    for p in layers for z in (p['z_min'],p['z_max'])])
    pose=SimpleNamespace(fk=lambda _:np.eye(4))
    clearance=SimpleNamespace(pose=pose,margin=.003)
    path=JointPath(np.zeros((2,6)),.02)
    result=_body_clearance(clearance,{'retreat':SimpleNamespace(path=path)},body,
                          {'retreat':boxes.reshape(-1,3)},convex_profile=layers)
    assert result['status']=='passed'
    assert .003 <= result['minimum_gap_m'] < .0043
    # Requesting a tighter certificate refines every pair below 10 mm.
    assert .0042 < oriented_convex_layer_gap(boxes,layers,required_gap_m=.01) < .0043


def parallel_faces(gap, angle=0.):
    theta=np.pi/4+angle
    rotation=np.array([[np.cos(theta),-np.sin(theta)],[np.sin(theta),np.cos(theta)]])
    base=np.array([[0,-.1],[.1,0],[0,.1],[-.1,0]])
    spin=np.array([[np.cos(angle),-np.sin(angle)],[np.sin(angle),np.cos(angle)]])
    polygon=base@spin.T
    box=_corners([-.01,-.02,.02],[.01,.02,.04])
    box[:,:2]=box[:,:2]@rotation.T+rotation[:,0]*(.1/np.sqrt(2)+.01+gap)
    return box[None], [{'polygon':polygon,'z_min':0.,'z_max':.1}]


@pytest.mark.parametrize('angle', [0.,.17,.73,1.9])
@pytest.mark.parametrize('gap', [-.002,0.,.002,.005])
def test_projection_certificate_keeps_contacts_and_small_gaps_rejected(angle,gap):
    boxes,layers=parallel_faces(gap,angle)
    certified=oriented_convex_layer_gap(boxes,layers)
    assert certified <= gap+1e-9
    assert certified == pytest.approx(gap,abs=1e-9)
    assert (certified>=.003)==(gap>=.003)


def test_motion_radius_is_subtracted_without_losing_swept_collision_protection():
    boxes,layers=parallel_faces(.006)
    assert oriented_convex_layer_gap(boxes,layers,pad_m=.004)==pytest.approx(.002)


def test_oriented_certificate_rejects_invalid_geometry():
    boxes,layers=parallel_faces(.005)
    boxes[0,0,0]=np.nan
    with pytest.raises(ValueError):
        oriented_convex_layer_gap(boxes,layers)
