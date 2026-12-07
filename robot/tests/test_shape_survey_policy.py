import pytest

from rebot_line_robot.skills.wrist_pick_and_place.shape_survey import needs_shape_survey


def test_intermediate_survey_changes_preserve_fixed_entry_and_grasp_view():
    from rebot_line_robot.skills.wrist_pick_and_place.shape_survey import VIEWS, survey_views
    cfg={'shape_survey': {'intermediate_views': {'c':{'xyz_m':[.3,-.22,.38],'rpy_rad':[0,.95,0]}}}}
    views=survey_views(cfg)
    assert views['a']==VIEWS['a'] and views['d']==VIEWS['d']
    assert views['c']==([.3,-.22,.38],[0,.95,0])
    assert VIEWS['c'][0][2]==.3
    cfg['shape_survey']['intermediate_views']['a']=cfg['shape_survey']['intermediate_views']['c']
    with pytest.raises(ValueError,match='only intermediate'):
        survey_views(cfg)


@pytest.mark.parametrize("target,mode,measured,expected", [
    ("yellow banana", "inside_box", False, False),
    ("marker pen", "inside_box", False, False),
    ("plastic test tube", "inside_box", False, False),
    ("red soda can", "on_top", False, False),
    ("water bottle", "on_top", False, True),
    ("water bottle", "on_top", True, False),
])
def test_only_bottle_top_placement_acquires_a_missing_shape(target, mode, measured, expected):
    cfg = {"placement":{"mode":mode}}
    if measured:
        cfg["scene_shape"] = {"file":"checked-at-entry.npz"}
    assert needs_shape_survey(cfg,target) is expected


def test_explicit_remeasurement_does_not_reuse_the_known_profile(tmp_path):
    cfg = {'placement': {'mode': 'on_top'}, 'shape_survey': {'force': True},
           'scene_shape': {'file': 'must-not-be-loaded.npz', 'scope': 'known_blue_cap_water_360'}}
    assert needs_shape_survey(cfg, 'water bottle', tmp_path/'config.yaml')
    assert not needs_shape_survey(cfg, 'red soda can', tmp_path/'config.yaml')


@pytest.mark.parametrize("cap_z,table_z,accepted", [
    (.125, -.033, True),
    (.192, .034, True),
    (.125, 0., False),
    (.195, -.033, False),
])
def test_parked_bottle_height_is_measured_from_the_current_table(monkeypatch, tmp_path, cap_z, table_z, accepted):
    from types import SimpleNamespace
    import numpy as np
    from rebot_line_robot.skills.wrist_pick_and_place import depth_clearance, shape_survey

    xx, yy = np.meshgrid(np.linspace(-.08, .08, 20), np.linspace(-.08, .08, 20))
    table = np.c_[xx.ravel() + .4, yy.ravel(), np.full(xx.size, table_z)]
    cap = np.tile([.4, 0., cap_z], (160, 1))
    mask = np.ones((12, 16), dtype=bool)
    image = np.zeros((12, 16, 3), dtype=np.uint8)
    image[:, :, 0] = 255
    frame = SimpleNamespace(bgr=image, frame_t_s=10.)
    sample = SimpleNamespace(frame=frame, joints_rad=np.zeros(6))
    detector = SimpleNamespace(detect=lambda _: [SimpleNamespace(label="water bottle", mask=mask)])
    observer = SimpleNamespace(capture_replay=lambda: sample, detector=detector, limits=None)
    guard = SimpleNamespace(sample=sample, background=table, nominal_z=0., margin=.003)
    monkeypatch.setattr(shape_survey, "WristObserver", lambda *args, **kwargs: observer)
    monkeypatch.setattr(shape_survey, "read_config", lambda _: {"scene_clearance": {}})
    monkeypatch.setattr(depth_clearance, "DepthClearance", lambda *args: guard)
    monkeypatch.setattr(depth_clearance, "points_in_base", lambda *args: cap)
    survey = shape_survey.ShapeSurvey(*(tmp_path for _ in range(5)))
    if accepted:
        survey.inspect_entry(replay=tmp_path / "scene.npz")
        assert survey.entry_observation["cap_height_above_table_m"] == pytest.approx(.158)
        assert survey.entry_body[:, 2].min() <= table_z
    else:
        with pytest.raises(ValueError, match="above the fitted table"):
            survey.inspect_entry(replay=tmp_path / "scene.npz")


@pytest.mark.parametrize("worker_result", ["valid", "expired", "disconnected"])
@pytest.mark.parametrize("capture_from_hold", [False, True])
def test_held_entry_uses_worker_result_only_with_fresh_scene_and_matching_paths(
    monkeypatch, tmp_path, worker_result, capture_from_hold,
):
    import json
    from types import SimpleNamespace
    import numpy as np
    from rebot_line_robot.skills.wrist_pick_and_place import shape_survey

    monkeypatch.setattr(shape_survey, 'read_config', lambda _: {})
    survey = shape_survey.ShapeSurvey(*(tmp_path for _ in range(5)))
    survey.entry_time = 100.
    survey.entry_body = np.zeros((8, 3))
    survey.entry_clearance = SimpleNamespace(fingers=np.zeros((8, 3)), margin=.01, minimum_gap=.001)
    held = np.full(6, .01)
    endpoint = np.full(6, .2)
    now = 101.
    monkeypatch.setattr(shape_survey.time, "monotonic", lambda: now)

    def run_worker(command, **kwargs):
        nonlocal now
        assert "survey_entry_worker" in command[2]
        request = json.loads(kwargs["input"])
        if capture_from_hold:
            assert request["capture"] == [str(tmp_path)] * 5
            assert "frame_t_s" not in request
        else:
            assert request["frame_t_s"] == survey.entry_time
        assert np.array_equal(request["held"], held)
        assert kwargs["env"]["OPENBLAS_NUM_THREADS"] == "1"
        exit_start = endpoint + .1 if worker_result == "disconnected" else endpoint
        np.savez(command[-1], entry=[held, endpoint], exit=[exit_start, np.zeros(6)],
                 entry_period=.03, exit_period=.04, frame_t_s=survey.entry_time)
        if worker_result == "expired":
            now += 60.
        return SimpleNamespace(returncode=0)

    monkeypatch.setattr(shape_survey.subprocess, "run", run_worker)
    args = (held, {}, {}, tmp_path, tmp_path, {}, .25)
    if worker_result == "valid":
        path = survey.plan_entry_from_hold(*args, capture_from_hold=capture_from_hold)
        assert np.array_equal(path.points, [held, endpoint]) and path.period_s == .03
        assert np.array_equal(survey.entry_exit.points, [endpoint, np.zeros(6)])
        assert survey.entry_exit.period_s == .04
    else:
        error = "expired" if worker_result == "expired" else "discontinuous"
        with pytest.raises(ValueError, match=error):
            survey.plan_entry_from_hold(*args, capture_from_hold=capture_from_hold)
        assert not hasattr(survey, "entry_exit")


def test_known_bottle_profile_reuses_archived_geometry_with_fresh_observation():
    from pathlib import Path
    from rebot_line_robot.perception.observe import read_config
    from rebot_line_robot.skills.wrist_pick_and_place.scene_shape import KNOWN_WATER_SCOPE, load_scene_shape

    config = Path(__file__).resolve().parents[1] / "configs/skills/wrist_place_known_water.yaml"
    cfg = read_config(config)
    assert not needs_shape_survey(cfg, "water bottle", config)
    _, metadata, _ = load_scene_shape(cfg, config, "water bottle", live=True)
    assert metadata["scope"] == KNOWN_WATER_SCOPE
    assert cfg["scene_shape"]["axisymmetric"] is True
    cfg["scene_shape"]["axisymmetric"] = False
    with pytest.raises(ValueError, match="explicitly axisymmetric"):
        load_scene_shape(cfg, config, "water bottle", live=True)
    cfg.pop("scene_shape")
    assert needs_shape_survey(cfg, "water bottle", config)


def test_symmetric_profile_uses_the_tightest_bound_at_each_height_for_any_heading():
    import numpy as np
    from rebot_line_robot.skills.wrist_pick_and_place.scene_shape import RADIAL_SIDES, radial_envelope

    # The permissive visual hull contains an axisymmetric bottle. Its longer
    # sides are extra volume from the four-view reconstruction.
    layers = np.array([
        [x, y, z] for half_x, half_y, z in ((.03, .05, .04), (.012, .022, .15))
        for x in (-half_x, half_x) for y in (-half_y, half_y)
    ])
    angle = np.deg2rad(67)
    rotation = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
    rotated = layers.copy()
    rotated[:, :2] = layers[:, :2] @ rotation.T
    base_envelope = radial_envelope(layers, np.zeros(2), .002)
    rotated_envelope = radial_envelope(rotated, np.zeros(2), .002)
    np.testing.assert_allclose(base_envelope, rotated_envelope, atol=1e-8)
    radii = np.linalg.norm(base_envelope[:, :2], axis=1) * np.cos(np.pi / RADIAL_SIDES)
    np.testing.assert_allclose(radii[base_envelope[:, 2] == .04], .03)
    np.testing.assert_allclose(radii[base_envelope[:, 2] == .15], .012)



def test_cap_height_matches_when_the_two_table_estimates_overlap():
    from rebot_line_robot.skills.wrist_pick_and_place.scene_shape import common_bottle_height

    # The two table fits contribute independently to the derived bottle height.
    lower, upper = common_bottle_height(.1465, .00755, .15668, .00777)
    assert lower == pytest.approx(.14891)
    assert upper == pytest.approx(.15405)
    with pytest.raises(ValueError, match="cap-to-table height"):
        common_bottle_height(.130, .00755, .15668, .00777)
