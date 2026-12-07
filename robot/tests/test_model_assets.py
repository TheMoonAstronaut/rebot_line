"""Verify model asset ownership, relocatability and unchanged camera geometry."""
from pathlib import Path
from xml.etree import ElementTree as ET
import json
import shutil

import numpy as np
import pytest
import yaml

from rebot_line_robot.geometry import fixed_transform
from rebot_line_robot.model_assembly import export_arm_model

ROOT = Path(__file__).resolve().parents[2]
SDK = ROOT / 'sdk'
ASSETS = SDK / 'model_assets'
STOCK = SDK / 'reBotArm_control_py/urdf/RS/urdf/ReBot_Arm_RS.urdf'
CAMERA = ROOT / 'robot/configs/cameras/d405.yaml'
SOFT = ROOT / 'robot/configs/grippers/soft.yaml'


def test_catalog_models_load_after_relocating_without_original_projects(tmp_path):
    pin = pytest.importorskip('pinocchio')
    catalog = json.loads((ASSETS / 'catalog.json').read_text())
    relocated = tmp_path / 'relocated_sdk'
    models = []
    dependencies = set()
    for entry in catalog['runtime_urdfs']:
        source = (ASSETS / entry).resolve()
        assert source.is_relative_to(SDK)
        models.append(source)
        dependencies.add(source)
        for mesh in ET.parse(source).getroot().iter('mesh'):
            name = mesh.get('filename')
            assert not Path(name).is_absolute() and '://' not in name
            path = (source.parent / name).resolve()
            assert path.is_file() and path.is_relative_to(SDK)
            dependencies.add(path)
    for source in dependencies:
        target = relocated / source.relative_to(SDK)
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source, target)
    for source in models:
        target = relocated / source.relative_to(SDK)
        model = pin.buildModelFromUrdf(str(target))
        geometry = pin.buildGeomFromUrdf(model, str(target), pin.GeometryType.VISUAL,
                                         package_dirs=[str(target.parent)])
        for obj in geometry.geometryObjects:
            assert Path(obj.meshPath).resolve().is_relative_to(relocated)


def test_camera_attachment_preserves_control_kinematics_and_optical_transform(tmp_path):
    pin = pytest.importorskip('pinocchio')
    bare = export_arm_model(STOCK, SOFT, tmp_path / 'bare.urdf', mount_height_m=.051)
    full = export_arm_model(STOCK, SOFT, tmp_path / 'full.urdf', mount_height_m=.051,
                            camera_profile_path=CAMERA)
    m0, m1 = [pin.buildModelFromUrdf(str(p)) for p in (bare, full)]
    assert m0.nq == m1.nq == 8
    np.testing.assert_array_equal(m0.lowerPositionLimit, m1.lowerPositionLimit)
    np.testing.assert_array_equal(m0.upperPositionLimit, m1.upperPositionLimit)
    camera_urdf = (CAMERA.parent / yaml.safe_load(CAMERA.read_text())['wrist_urdf']).resolve()
    legacy = ROOT / 'robot/models/wrist_assemblies/d405/d405.urdf'
    optical = fixed_transform(camera_urdf, 'gripper_end', 'camera_color_optical_frame')
    np.testing.assert_allclose(optical, fixed_transform(legacy, 'gripper_end', 'camera_color_optical_frame'), atol=1e-12)
    for q in (np.zeros(8), np.array([.3, 1.2, 1.4, -.6, .1, -.3, .019, .019])):
        data = [m.createData() for m in (m0, m1)]
        for m, d in zip((m0, m1), data):
            pin.framesForwardKinematics(m, d, q)
        w0, w1 = [d.oMf[m.getFrameId('gripper_end')] for m, d in zip((m0, m1), data)]
        np.testing.assert_allclose(w0.homogeneous, w1.homogeneous, atol=1e-12)
        camera_pose = data[1].oMf[m1.getFrameId('camera_color_optical_frame')]
        np.testing.assert_allclose((w1.inverse() * camera_pose).homogeneous, optical, atol=1e-12)
        np.testing.assert_allclose(pin.computeGeneralizedGravity(m0, data[0], q),
                                   pin.computeGeneralizedGravity(m1, data[1], q), atol=1e-12)


@pytest.mark.parametrize('mutation', ['moving_joint', 'duplicate_frame'])
def test_invalid_camera_attachment_does_not_replace_existing_export(tmp_path, mutation):
    camera = tmp_path / 'camera.urdf'
    source = ASSETS / 'cameras/d405/d405.urdf'
    tree = ET.parse(source)
    if mutation == 'moving_joint':
        tree.getroot().find('joint').set('type', 'revolute')
    else:
        tree.getroot().find("link[@name='camera_mount_link']").set('name', 'base_link')
    tree.write(camera)
    profile = tmp_path / 'camera.yaml'
    profile.write_text(yaml.safe_dump({'wrist_urdf': 'camera.urdf', 'optical_frame': 'camera_color_optical_frame'}))
    output = tmp_path / 'result.urdf'
    output.write_text('previous valid export')
    with pytest.raises(ValueError, match='fixed joints'):
        export_arm_model(STOCK, SOFT, output, camera_profile_path=profile)
    assert output.read_text() == 'previous valid export'
