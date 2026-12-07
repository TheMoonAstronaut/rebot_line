from types import SimpleNamespace

import pytest

from rebot_line_robot.perception.orbbec import (
    apply_color_controls, restore_color_controls, validate_profile,
)


def fake_device():
    props = SimpleNamespace(OB_PROP_COLOR_AUTO_EXPOSURE_BOOL="ae", OB_PROP_COLOR_EXPOSURE_INT="exposure",
                            OB_PROP_COLOR_GAIN_INT="gain", OB_PROP_COLOR_AUTO_WHITE_BALANCE_BOOL="awb",
                            OB_PROP_COLOR_WHITE_BALANCE_INT="wb", OB_PROP_COLOR_SHARPNESS_INT="sharp")
    ob = SimpleNamespace(OBPropertyID=props, OBPermissionType=SimpleNamespace(PERMISSION_READ_WRITE="rw"))
    values = dict(ae=True, exposure=156, gain=16, awb=True, wb=4600, sharp=50)
    writes = []
    def setter(key, value):
        writes.append((key, value)); values[key] = value
    device = SimpleNamespace(is_property_supported=lambda *_: True,
                             get_bool_property=lambda k: values[k], get_int_property=lambda k: values[k],
                             get_int_property_range=lambda k: SimpleNamespace(min=1, max=6500, step=1),
                             set_bool_property=setter, set_int_property=setter)
    return ob, device, values, writes


def test_camera_controls_restore_values_before_reenabling_automatic_modes():
    ob, device, values, writes = fake_device()
    original = dict(values)
    saved = apply_color_controls(device, dict(auto_exposure=False, exposure=78,
                                             auto_white_balance=False, white_balance=5600), ob)
    assert values["exposure"] == 78 and values["ae"] is False
    restore_color_controls(device, saved, ob)
    assert values == original
    assert writes[-2:] == [("ae", True), ("awb", True)]


def test_invalid_or_unsupported_camera_control_does_not_partially_write_settings():
    ob, device, values, writes = fake_device()
    with pytest.raises(ValueError, match="range"):
        apply_color_controls(device, dict(auto_exposure=False, exposure=9999), ob)
    assert not writes
    device.is_property_supported = lambda *_: False
    with pytest.raises(RuntimeError, match="supported"):
        apply_color_controls(device, dict(auto_exposure=False), ob)
    assert not writes


def test_partial_camera_control_failure_rolls_back_previous_writes():
    ob, device, values, writes = fake_device()
    original = dict(values)
    setter = device.set_int_property
    def fail_once(key, value):
        if key == "exposure" and value == 78:
            raise RuntimeError("camera disconnected")
        setter(key, value)
    device.set_int_property = fail_once
    with pytest.raises(RuntimeError, match="disconnected"):
        apply_color_controls(device, dict(auto_exposure=False, exposure=78), ob)
    assert values == original


def test_color_control_config_types_and_conflicts_are_checked_without_hardware():
    config = dict(model="Gemini 305", optical_frame="top_camera_color_optical_frame", width=1280,
                  height=800, fps=10, timeout_ms=3000)
    for controls in [dict(unknown=3), dict(exposure=True), dict(auto_exposure="false"),
                     dict(auto_exposure=True, exposure=78), dict(auto_white_balance=True, white_balance=5600)]:
        with pytest.raises(ValueError, match="color_controls"):
            validate_profile({**config, "color_controls": controls})
