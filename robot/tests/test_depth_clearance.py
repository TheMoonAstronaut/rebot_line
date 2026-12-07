import numpy as np
import pytest
from types import SimpleNamespace
from pathlib import Path
from xml.etree import ElementTree as ET

from rebot_line_robot.perception.rgbd import RgbdFrame
from rebot_line_robot.skills.wrist_pick_and_place import depth_clearance
from rebot_line_robot.skills.wrist_pick_and_place.depth_clearance import DepthClearance, TablePlane, _corners, _finger_depth_mask, fit_table
from rebot_line_robot.skills.wrist_pick_and_place.pick_place_preflight import BoxDrop


def test_table_fit_recovers_tilt_and_requires_depth_on_both_sides_of_pick():
    x, y = np.meshgrid(np.linspace(-0.065, 0.065, 25), np.linspace(-0.065, 0.065, 22))
    z = 0.012 + 0.07 * x - 0.04 * y
    points = np.column_stack((x.ravel(), y.ravel(), z.ravel()))
    plane = fit_table(points, np.zeros(2), nominal_z=0.0, depth_margin_m=0.003)
    assert plane is not None
    np.testing.assert_allclose(plane.coefficients, [0.07, -0.04, 0.012], atol=1e-10)
    assert plane.reserve_m == pytest.approx(0.003)
    assert fit_table(points[points[:, 0] > 0.02], np.zeros(2), 0.0, 0.003) is None


def test_rim_gap_allows_parts_that_clear_the_box_side_but_rejects_a_low_crossing():
    outer_lo, outer_hi = np.array([-0.07, -0.07]), np.array([0.07, 0.07])
    floor = np.array([[-0.06, -0.06], [0.06, -0.06], [0.06, 0.06], [-0.06, 0.06]], dtype=np.float32)
    box = BoxDrop(np.zeros(2), np.eye(2), outer_lo, outer_hi, floor, 0.08, 0.012, 0.003)
    nearby = _corners([0.095, -0.02, 0.035], [0.14, 0.02, 0.045])
    above = _corners([-0.02, -0.02, 0.12], [0.02, 0.02, 0.16])
    assert box.rim_gap(np.vstack((nearby, above))) == pytest.approx(0.022)
    assert box.rim_gap(above - [0.0, 0.0, 0.04]) < 0


def test_finger_depth_follows_near_tip_and_preserves_depth_behind_it():
    frame = RgbdFrame(
        np.zeros((1, 6, 3), dtype=np.uint8),
        np.array([[0.14, 0.16, 0.40, 0.14, np.nan, 0.17]]),
        np.diag([10, 10, 1]),
    )
    spans = [(np.array([-0.001, -0.001, 0.13]), np.array([0.004, 0.001, 0.15]))]

    removed = _finger_depth_mask(frame, np.eye(4), spans, near_m=0.07, margin_m=0.003, tip_reserve_m=0.015)

    np.testing.assert_array_equal(removed, [[True, True, False, False, False, False]])
    assert frame.depth_m[0, 0] == 0.14


def test_selected_standard_urdf_matches_original_finger_envelope():
    pytest.importorskip('coal')
    root = Path(__file__).resolve().parents[2]
    urdf = root / 'sdk/reBotArm_control_py/urdf/RS/urdf/ReBot_Arm_RS.urdf'
    dtype = np.dtype([('normal', '<f4', (3,)), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')])
    for side in ('left', 'right'):
        old = np.fromfile(urdf.parent.parent / f'meshes/visual/pla_{side}.STL', dtype=dtype, offset=84)['vertices'].reshape(-1, 3)
        actual = depth_clearance._finger_visual_vertices(urdf, urdf.stat().st_mtime_ns, side, False)
        np.testing.assert_allclose(actual.min(axis=0), old.min(axis=0), atol=1e-12)
        np.testing.assert_allclose(actual.max(axis=0), old.max(axis=0), atol=1e-12)
        old_bounds = depth_clearance._span_bounds(old)
        new_bounds = depth_clearance._span_bounds(actual)
        np.testing.assert_allclose(np.array(new_bounds), np.array(old_bounds), atol=1e-12)


def test_soft_fingers_use_actual_meshes_and_visual_origins(tmp_path):
    pytest.importorskip('coal')
    from rebot_line_robot.model_assembly import export_arm_model
    root = Path(__file__).resolve().parents[2]
    urdf = export_arm_model(root / 'sdk/reBotArm_control_py/urdf/RS/urdf/ReBot_Arm_RS.urdf',
                            root / 'robot/configs/grippers/soft.yaml', tmp_path / 'soft.urdf')
    points = depth_clearance._finger_visual_vertices(urdf, urdf.stat().st_mtime_ns, 'left', False)
    assert points[:, 1].min() < -.070
    tree = ET.parse(urdf)
    visuals = tree.getroot().findall("link[@name='gripper_left']/visual")
    # Use identical transforms on both nonmetal parts to verify declared origin/scale.
    for visual in visuals[:2]:
        visual.find('origin').set('xyz', '0.1 0.2 0.3')
        visual.find('geometry/mesh').set('scale', '2 2 2')
    changed = tmp_path / 'transformed.urdf'
    tree.write(changed)
    shifted = depth_clearance._finger_visual_vertices(changed, changed.stat().st_mtime_ns, 'left', False)
    np.testing.assert_allclose(shifted.min(axis=0), points.min(axis=0) * 2 + [.1, .2, .3], atol=1e-8)
    np.testing.assert_allclose(shifted.max(axis=0), points.max(axis=0) * 2 + [.1, .2, .3], atol=1e-8)


@pytest.mark.parametrize(("table_gap", "rim_gap", "table_threshold", "expected"), [
    (0.001, 0.008, 0.0, "passed"),
    (0.0, 0.010, 0.0, "insufficient_clearance"),
    (-0.001, 0.010, 0.0, "insufficient_clearance"),
    (0.006, 0.007, 0.0, "insufficient_clearance"),
    (0.006, 0.010, 0.008, "insufficient_clearance"),
    (0.009, 0.010, 0.008, "passed"),
])
def test_table_threshold_is_independent_of_box_rim(monkeypatch, table_gap, rim_gap, table_threshold, expected):
    table = TablePlane(np.zeros(2), np.zeros(3), 0.003, 200, 200)
    monkeypatch.setattr(depth_clearance, "fit_table", lambda *args: table)
    checker = DepthClearance.__new__(DepthClearance)
    checker.background = np.empty((0, 3))
    checker.nominal_z = 0.0
    checker.margin = 0.003
    checker.minimum_gap = 0.008
    checker.minimum_table_gap = table_threshold
    checker.fingers = np.array([[0.0, 0.0, table.reserve_m + table_gap]])
    checker.pose = SimpleNamespace(fk=lambda q: np.eye(4))
    legs = {"empty_back_to_pregrasp": SimpleNamespace(path=SimpleNamespace(points=[np.zeros(6)]))}

    result = checker.check(legs, np.eye(4), drop=SimpleNamespace(rim_gap=lambda points: rim_gap))

    assert result["status"] == expected
    assert result["required_table_gap_m"] == table_threshold
    assert result["required_box_rim_gap_m"] == 0.008
