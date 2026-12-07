from pathlib import Path

import numpy as np
import pytest

from rebot_line_robot.operating_limits import OperatingLimits
from rebot_line_robot.perception.observe import read_config


def test_site_limit_is_applied_to_planning_model_without_changing_fk():
    pin = pytest.importorskip('pinocchio')
    root = Path(__file__).resolve().parents[2]
    arm = read_config(root / 'robot/configs/arm_rs_cola_top.yaml')
    path = root / 'sdk/reBotArm_control_py/urdf/RS/urdf/ReBot_Arm_RS.urdf'
    model = pin.buildModelFromUrdf(str(path))
    data = model.createData()
    q = pin.neutral(model)
    pin.framesForwardKinematics(model, data, q)
    before = data.oMf[model.getFrameId('gripper_end')].homogeneous.copy()
    old_lo, old_hi = model.lowerPositionLimit.copy(), model.upperPositionLimit.copy()
    OperatingLimits(arm).apply_to_model(model)
    assert model.lowerPositionLimit[0] == pytest.approx(np.deg2rad(-79))
    assert model.upperPositionLimit[0] == pytest.approx(np.deg2rad(79))
    np.testing.assert_equal(model.lowerPositionLimit[1:], old_lo[1:])
    np.testing.assert_equal(model.upperPositionLimit[1:], old_hi[1:])
    pin.framesForwardKinematics(model, data, q)
    np.testing.assert_equal(data.oMf[model.getFrameId('gripper_end')].homogeneous, before)
