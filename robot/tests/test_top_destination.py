from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from rebot_line_robot.perception.yolo import Detection
from rebot_line_robot.skills.wrist_pick_and_place.top_destination import (
    project_destination, region_occupancy, independently_measured_table,
)


def scene():
    image = np.full((160, 220, 3), 100, np.uint8)
    mask = np.zeros((160, 220), bool)
    mask[30:130, 50:170] = True
    image[mask] = 255
    frame = SimpleNamespace(bgr=image, depth_m=np.ones(mask.shape), camera_model='Gemini 305',
                            serial='test', optical_frame='top_optical', intrinsics=np.eye(3), frame_t_s=10.)
    d = Detection('white sheet of paper', .9, (50., 30., 170., 130.), mask)
    board = np.array([[i * 2., i * 3.] for i in range(24)])
    r = {'purpose': 'supervised_fixed_base_trial', 'slide_stationary': True,
         'coordinate_frame': 'base_link', 'camera_model': frame.camera_model, 'serial': frame.serial,
         'optical_frame': frame.optical_frame, 'image_wh': [220, 160], 'K': np.eye(3).tolist(),
         'H_base_xy_m_from_top_pixel': [[.002, 0., 0.], [0., -.002, .3], [0., 0., 1.]],
         'reference_board_uv': board.tolist(), 'table_height_reserve_m': .006,
         'table_z_m': -.05,
         'table_height_source': 'independent physical measurement', 'evidence': 'test'}
    region = {'label': d.label, 'roi_normalized_xyxy': [0., 0., 1., 1.], 'minimum_mask_fraction_inside': .9}
    settings = {'surface_min_span_m': .05, 'surface_depth_margin_m': .003}
    return frame, d, board, r, region, settings


def call(frame, detections, board, registration, region, settings):
    return project_destination(frame, detections, region, registration, -.05, settings, board_corners=board)


def test_top_xy_is_independent_of_top_depth_and_preserves_measured_table_height():
    f, d, b, r, region, settings = scene()
    a, report = call(f, [d], b, r, region, settings)
    f.depth_m[:] = np.nan
    other, _ = call(f, [d], b, r, region, settings)
    np.testing.assert_equal(a.floor_polygon, other.floor_polygon)
    np.testing.assert_equal(a.coefficients, [0., 0., -.05])
    assert a.inliers == 0  # No fabricated depth-plane measurements.
    assert report['depth_occupancy_evaluated'] is False
    assert report['top_depth_used_for_position'] is False


def test_placement_cannot_substitute_a_different_safety_table_height():
    f, d, b, r, region, settings = scene()
    with pytest.raises(ValueError, match='registered physical table height'):
        project_destination(f, [d], region, r, 0., settings, board_corners=b)


def test_blank_sheet_with_uniform_blue_lighting_still_rejects_a_black_cable():
    f, d, b, r, region, settings = scene()
    f.bgr[d.mask] = [240, 190, 170]
    call(f, [d], b, r, region, settings)
    f.bgr[65:70, 80:140] = 0
    with pytest.raises(ValueError, match='nonwhite/occluded'):
        call(f, [d], b, r, region, settings)


def test_legacy_depth_gate_stays_closed_and_top_mode_needs_its_own_positive_evidence():
    assert region_occupancy(12)[1] is False
    assert region_occupancy(11)[1] is True
    assert region_occupancy(1000, {})[1] is False
    f, d, b, r, region, settings = scene()
    _, report = call(f, [d], b, r, region, settings)
    report['capture_source'] = 'rgbd_replay'
    audit, accepted = region_occupancy(6813, report)
    assert accepted
    assert audit['occupied_depth_points'] is None
    assert audit['depth_occupancy_evaluated'] is False
    assert audit['wrist_depth_above_region_points_diagnostic_only'] == 6813
    report['nonwhite_interior_pixels'] = 12
    assert region_occupancy(0, report)[1] is False


def test_entry_height_uses_explicit_physical_measurement_without_fabricating_depth(tmp_path):
    import json, yaml
    _, _, _, registration, _, _ = scene()
    registration['table_z_m'] = -.05
    path = tmp_path / 'registration.json'
    path.write_text(json.dumps(registration))
    config = tmp_path / 'skill.yaml'
    config.write_text(yaml.safe_dump({'placement': {'top_destination': {'registration': str(path)}}}))
    wrc = tmp_path / 'safety.yaml'
    wrc.write_text(yaml.safe_dump({'safety': {'table_z': -.05}}))
    table = independently_measured_table(config, wrc, [.4, -.2])
    assert table.height([.4, -.2]) == pytest.approx(-.05)
    assert table.inliers == table.sample_count == 0
    wrc.write_text(yaml.safe_dump({'safety': {'table_z': 0.}}))
    with pytest.raises(ValueError, match='must match'):
        independently_measured_table(config, wrc, [.4, -.2])


@pytest.mark.parametrize('failure', ['camera', 'board', 'ambiguous', 'cable', 'person', 'moving_base'])
def test_top_destination_rejects_wrong_frame_or_unclear_empty_region(failure):
    f, d, b, r, region, settings = scene()
    ds = [d]
    if failure == 'camera':
        f.serial = 'other'
    elif failure == 'board':
        b += 3
    elif failure == 'ambiguous':
        ds.append(replace(d))
    elif failure == 'cable':
        f.bgr[65:70, 80:140] = 0
    elif failure == 'person':
        ds.append(replace(d, label='person'))
    else:
        r['slide_stationary'] = False
    with pytest.raises(ValueError):
        call(f, ds, b, r, region, settings)
