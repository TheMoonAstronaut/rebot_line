"""Register the upstream soft gripper to the RS visual URDF (2026-12-02).

Run: uv run --no-project --with cadquery==2.5.2 python models/soft_gripper/source/build_meshes.py
STEP dimensions and registration datums are in mm; exported STL coordinates are m.
The source solids are unchanged. Only rigid placement and unit conversion apply.
"""
import hashlib
import json
from pathlib import Path

import cadquery as cq
from OCP.BRepAdaptor import BRepAdaptor_Surface

SOURCE = Path(__file__).resolve().parent
ROOT = SOURCE.parents[2]
OUTPUT = ROOT / 'assets/robot/description/meshes_rs'
COMMIT = 'f33fa5feb56ef16ee292ff6db28d9aff9e1d8d0c'
# Mount's three Z-axis holes, matched to the finger's three Z-axis holes.
FINGER_TO_MOUNT_MM = (-94.209253443794, 141.1257606384, 0.0)
# Existing cnc_left.STL: front face Y=22.870356, four hole centers
# X=-7.506966 / +7.493034, Z=14.776618 / 24.776618 (15 x 10 mm).
# Rotating the new mount swaps its 10 x 15 mm pattern into that frame.
MOUNT_TO_LEFT_MM = (-0.006966, 7.870356, 19.626618)


def holes(shape, radius, direction):
    result = set()
    for face in shape.Faces():
        if face.geomType() != 'CYLINDER':
            continue
        cylinder = BRepAdaptor_Surface(face.wrapped).Cylinder()
        axis = cylinder.Axis()
        vector = axis.Direction()
        if (abs(cylinder.Radius() - radius) < 1e-6
                and abs(abs(vector.Dot(cq.Vector(*direction).toDir())) - 1) < 1e-6):
            point = axis.Location()
            result.add(tuple(round(value, 6) for value in (point.X(), point.Y(), point.Z())))
    return sorted(result)


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def build():
    mount = cq.importers.importStep(str(SOURCE / 'Soft_Gripper_Mount.step')).val()
    finger = cq.importers.importStep(str(SOURCE / 'Soft_Gripper_Finger.step')).val()
    assert mount.isValid() and finger.isValid()
    finger = finger.rotate((0, 0, 0), (1, 0, 0), 180).translate(FINGER_TO_MOUNT_MM)
    # The bore axes coincide; their axial reference positions may differ.
    mount_holes = holes(mount, 1.65, (0, 0, 1))
    finger_holes = holes(finger, 1.35, (0, 0, 1))
    assert len(mount_holes) == len(finger_holes) == 3
    assert max(abs(a[i] - b[i]) for a, b in zip(mount_holes, finger_holes)
               for i in (0, 1)) < 1e-5
    assert mount.intersect(finger).Volume() < 0.1  # STEP tolerances, mm^3.

    def place_left(shape):
        # (X, Y, Z) -> (-Z, -Y, -X), tips point towards the grasp center.
        return shape.rotate((0, 0, 0), (1, 0, -1), 180).translate(MOUNT_TO_LEFT_MM)

    left_mount, left_finger = map(place_left, (mount, finger))
    # Confirm all four mounting holes meet the existing metal jaw interface.
    interface = holes(left_mount, 1.75, (0, 1, 0))
    expected = sorted((x, 22.870356, z)
                      for x in (-7.506966, 7.493034) for z in (14.776618, 24.776618))
    assert len(interface) == 4
    assert max(abs(a[i] - b[i]) for a, b in zip(interface, expected)
               for i in range(3)) < 1e-5
    assert left_mount.BoundingBox().zmin > 0 and left_finger.BoundingBox().zmin > 0

    manifest = {
        'source_repository': 'https://github.com/Yang-Ci/reBot-DevArm',
        'source_commit': COMMIT,
        'source_directory': 'hardware/reBot_B601_DM/3D_Printed_Parts/Soft_Gripper',
        'license': 'CERN-OHL-W-2.0',
        'cadquery_version': cq.__version__,
        'source_sha256': {p.name: sha256(p) for p in sorted(SOURCE.glob('*.step'))},
        'finger_to_mount': {'rotation_axis': [1, 0, 0], 'rotation_deg': 180,
                            'translation_mm': FINGER_TO_MOUNT_MM},
        'mount_to_left': {'rotation_axis': [1, 0, -1], 'rotation_deg': 180,
                          'translation_mm': MOUNT_TO_LEFT_MM},
        'left_to_right': {'rotation_axis': [0, 0, 1], 'rotation_deg': 180},
        'mesh_units': 'm',
        'nominal_undeformed_tip_gap_m': 2 * left_finger.BoundingBox().zmin / 1000,
        'meshes': {},
    }
    OUTPUT.mkdir(parents=True, exist_ok=True)
    for side in ('left', 'right'):
        for part, shape in (('mount', left_mount), ('finger', left_finger)):
            if side == 'right':
                shape = shape.rotate((0, 0, 0), (0, 0, 1), 180)
            path = OUTPUT / f'soft_gripper_{side}_{part}.STL'
            cq.exporters.export(shape.scale(0.001), str(path),
                                tolerance=0.00005, angularTolerance=0.12)
            bb = shape.BoundingBox()
            manifest['meshes'][path.name] = {
                'sha256': sha256(path),
                'bounds_m': [[bb.xmin / 1000, bb.ymin / 1000, bb.zmin / 1000],
                             [bb.xmax / 1000, bb.ymax / 1000, bb.zmax / 1000]],
            }
            print(path.relative_to(ROOT))
    (SOURCE.parent / 'source.json').write_text(
        json.dumps(manifest, indent=2) + '\n', encoding='utf-8')


if __name__ == '__main__':
    build()
