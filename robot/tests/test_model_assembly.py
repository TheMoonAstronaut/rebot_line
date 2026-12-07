from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import pytest

from rebot_line_robot.model_assembly import export_arm_model, gripper_profile


ROOT = Path(__file__).resolve().parents[2]
STOCK = ROOT / 'sdk/reBotArm_control_py/urdf/RS/urdf/ReBot_Arm_RS.urdf'
STANDARD = ROOT / 'robot/configs/grippers/standard.yaml'
SOFT = ROOT / 'robot/configs/grippers/soft.yaml'


def test_standard_export_preserves_arm_and_moves_all_geometry(tmp_path):
    pin = pytest.importorskip('pinocchio')
    output = export_arm_model(STOCK, STANDARD, tmp_path / 'mounted.urdf', mount_height_m=.048)
    original, mounted = [pin.buildModelFromUrdf(str(p)) for p in (STOCK, output)]
    assert original.nq == mounted.nq == 8
    np.testing.assert_array_equal(original.lowerPositionLimit, mounted.lowerPositionLimit)
    np.testing.assert_array_equal(original.upperPositionLimit, mounted.upperPositionLimit)
    q = pin.neutral(original)
    q[:6] = [.3, 1.2, 1.4, -.6, .1, -.3]
    q[6:] = .019
    poses = []
    for model in (original, mounted):
        data = model.createData()
        pin.framesForwardKinematics(model, data, q)
        poses.append({f.name: data.oMf[i].homogeneous.copy() for i, f in enumerate(model.frames)})
    for name in ('base_link', 'gripper_end', 'gripper_left', 'gripper_right'):
        expected = poses[0][name].copy()
        expected[2, 3] += .048
        np.testing.assert_allclose(poses[1][name], expected, atol=1e-12)
    for tag in ('visual', 'collision'):
        old = ET.parse(STOCK).getroot().findall(f'.//{tag}/geometry/mesh')
        new = ET.parse(output).getroot().findall(f'.//{tag}/geometry/mesh')
        assert len(old) == len(new)
        assert sorted((STOCK.parent / m.get('filename')).resolve() for m in old) == sorted(
            (output.parent / m.get('filename')).resolve() for m in new)


def test_missing_assets_are_reported_and_do_not_replace_output(tmp_path):
    import yaml
    fragment = tmp_path / 'jaws.urdf'
    fragment.write_text('''<robot name="missing"><link name="gripper_end"/>
      <link name="gripper_left"><visual><geometry><mesh filename="missing.STL"/></geometry></visual></link>
      <link name="gripper_right"/>
      <joint name="gripper_joint1" type="prismatic"><parent link="gripper_end"/><child link="gripper_left"/><limit lower="0" upper=".05"/></joint>
      <joint name="gripper_joint2" type="prismatic"><parent link="gripper_end"/><child link="gripper_right"/><limit lower="0" upper=".05"/></joint>
    </robot>''')
    profile = tmp_path / 'profile.yaml'
    profile.write_text(yaml.safe_dump(dict(model='missing', assembly_urdf='jaws.urdf', max_opening_mm=90)))
    assert not gripper_profile(profile)['available']
    output = tmp_path / 'output.urdf'
    output.write_text('previous valid export')
    with pytest.raises(FileNotFoundError, match='missing.STL'):
        export_arm_model(STOCK, profile, output)
    assert output.read_text() == 'previous valid export'


def test_refuses_duplicate_installation(tmp_path):
    installed = export_arm_model(STOCK, STANDARD, tmp_path / 'installed.urdf', mount_height_m=.048)
    with pytest.raises(ValueError, match='duplicate mount'):
        export_arm_model(installed, STANDARD, tmp_path / 'twice.urdf', mount_height_m=.048)


def test_finger_source_is_independent_of_arm_and_camera(tmp_path):
    # Even before optional STL assets are installed, the assembly contract is inspectable.
    soft = gripper_profile(SOFT)
    fragment = ET.parse(soft['assembly_urdf']).getroot()
    assert {n.get('name') for n in fragment.findall('link')} == {'gripper_end', 'gripper_left', 'gripper_right'}
    assert len(fragment.find("link[@name='gripper_end']")) == 0
    assert not fragment.findall(".//link[@name='camera_color_optical_frame']")
    root = ET.parse(STOCK).getroot()
    assert root.find("link[@name='link3']/inertial/mass").get('value') == '1.0273'


def test_soft_selection_replaces_shapes_preserving_calibrated_model(tmp_path):
    pin = pytest.importorskip('pinocchio')
    output = export_arm_model(STOCK, SOFT, tmp_path / 'soft.urdf', mount_height_m=.048)
    original, soft = [ET.parse(p).getroot() for p in (STOCK, output)]
    for name in ('base_link', 'link1', 'link2', 'link3', 'link4', 'link5', 'link6',
                 'gripper_end', 'gripper_left', 'gripper_right'):
        def attributes(root):
            inertial = root.find(f"link[@name='{name}']/inertial")
            return [(node.tag, node.attrib) for node in inertial.iter()]
        assert attributes(original) == attributes(soft)
    for old in original.findall('joint'):
        new = soft.find(f"joint[@name='{old.get('name')}']")
        assert [(n.tag, n.attrib) for n in old.iter()] == [(n.tag, n.attrib) for n in new.iter()]
    all_meshes = soft.findall('.//mesh')
    assert all((output.parent / m.get('filename')).is_file() for m in all_meshes)
    assert len(soft.findall("link[@name='gripper_left']/visual")) == 3
    for side in ('left', 'right'):
        meshes = soft.findall(f"link[@name='gripper_{side}']/collision/geometry/mesh")
        assert {Path(m.get('filename')).name for m in meshes} == {
            f'cnc_{side}.STL', f'soft_gripper_{side}_mount.STL', f'soft_gripper_{side}_finger.STL'}
    m0, m1 = [pin.buildModelFromUrdf(str(p)) for p in (STOCK, output)]
    q = pin.neutral(m0)
    q[:6] = [.3, 1.2, 1.4, -.6, .1, -.3]
    d0, d1 = m0.createData(), m1.createData()
    pin.framesForwardKinematics(m0, d0, q)
    pin.framesForwardKinematics(m1, d1, q)
    expected = d0.oMf[m0.getFrameId('gripper_end')].homogeneous.copy()
    expected[2, 3] += .048
    np.testing.assert_allclose(d1.oMf[m1.getFrameId('gripper_end')].homogeneous, expected, atol=1e-12)
    np.testing.assert_allclose(pin.computeGeneralizedGravity(m0, d0, q),
                               pin.computeGeneralizedGravity(m1, d1, q), atol=1e-12)
