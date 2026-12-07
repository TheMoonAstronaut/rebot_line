"""Compose interchangeable jaw assemblies without changing the arm or camera frames."""

from copy import deepcopy
import math
import os
from pathlib import Path
from xml.etree import ElementTree as ET

import yaml


FINGER_LINKS = {'gripper_left', 'gripper_right'}
FINGER_JOINTS = {'gripper_joint1', 'gripper_joint2'}


def _absolute_meshes(root: ET.Element, directory: Path) -> None:
    for mesh in root.iter('mesh'):
        path = Path(mesh.attrib['filename'])
        mesh.set('filename', str((directory / path).resolve()))


def gripper_profile(path: Path) -> dict:
    """Read a model-only profile, reporting missing meshes before loading a viewer."""
    path = Path(path).resolve()
    profile = yaml.safe_load(path.read_text())
    if not isinstance(profile, dict) or not isinstance(profile.get('model'), str):
        raise ValueError('gripper profile must name its model')
    assembly = (path.parent / profile['assembly_urdf']).resolve()
    root = ET.parse(assembly).getroot()
    links = [link.get('name') for link in root.findall('link')]
    joints = [joint.get('name') for joint in root.findall('joint')]
    if len(links) != 3 or set(links) != FINGER_LINKS | {'gripper_end'}:
        raise ValueError('jaw assembly must contain gripper_end and two finger links')
    if len(joints) != 2 or set(joints) != FINGER_JOINTS:
        raise ValueError('jaw assembly must contain exactly two original finger joints')
    if len(root.find("link[@name='gripper_end']")):
        raise ValueError('gripper_end is an anchor; its arm geometry/inertia must be preserved')
    opening = float(profile['max_opening_mm'])
    if not math.isfinite(opening) or opening <= 0:
        raise ValueError('invalid maximum opening')
    children = set()
    for joint in root.findall('joint'):
        child = joint.find('child').get('link')
        if (joint.get('type') != 'prismatic'
                or joint.find('parent').get('link') != 'gripper_end'
                or child not in FINGER_LINKS or child in children):
            raise ValueError('finger joints must independently slide from gripper_end')
        children.add(child)
        limit = joint.find('limit')
        if float(limit.get('lower')) > 0 or float(limit.get('upper')) < opening / 2000:
            raise ValueError('symmetric opening exceeds a finger joint limit')
    _absolute_meshes(root, assembly.parent)
    missing = sorted({mesh.get('filename') for mesh in root.iter('mesh')
                      if not Path(mesh.get('filename')).is_file()})
    return {**profile, 'profile': str(path), 'assembly_urdf': str(assembly),
            'available': not missing, 'missing_meshes': missing}


def _attach_camera(root: ET.Element, profile_path: Path) -> Path:
    """Append one fixed wrist assembly, preserving its original frame chain."""
    profile_path = Path(profile_path).resolve()
    settings = yaml.safe_load(profile_path.read_text())
    source = (profile_path.parent / settings['wrist_urdf']).resolve()
    camera = ET.parse(source).getroot()
    anchor = 'gripper_end'
    attachment = camera.find(f"link[@name='{anchor}']")
    if attachment is None or len(attachment):
        raise ValueError('camera assembly must contain an empty gripper_end anchor')
    existing_links = {n.get('name') for n in root.findall('link')}
    existing_joints = {n.get('name') for n in root.findall('joint')}
    new_links = [n.get('name') for n in camera.findall('link') if n.get('name') != anchor]
    joints = camera.findall('joint')
    if (anchor not in existing_links or len(new_links) != len(set(new_links))
            or existing_links.intersection(new_links)
            or len(joints) != len({n.get('name') for n in joints})
            or existing_joints.intersection(n.get('name') for n in joints)
            or any(n.get('type') != 'fixed' for n in joints)):
        raise ValueError('camera assembly must have unique frames and only fixed joints')
    # Also reject disconnected/cyclic chains and an unknown optical frame.
    from .geometry import fixed_transform
    for name in new_links:
        fixed_transform(source, anchor, name)
    fixed_transform(source, anchor, settings['optical_frame'])
    _absolute_meshes(camera, source.parent)
    for node in camera:
        if node.tag == 'link' and node.get('name') == anchor:
            continue
        root.append(deepcopy(node))
    return source


def export_arm_model(arm_urdf: Path, profile_path: Path, output: Path,
                     *, mount_height_m: float = 0., camera_profile_path: Path | None = None) -> Path:
    """Export a standalone URDF with selected fingers and an optional table mount.

    Replaces only the finger visual/collision shapes. The wrist/TCP anchor,
    calibrated inertias, joint mapping/limits and camera attachment stay intact.
    No driver or hardware modules are loaded.
    """
    if not math.isfinite(mount_height_m):
        raise ValueError('mount height must be finite')
    profile = gripper_profile(profile_path)
    if not profile['available']:
        raise FileNotFoundError('Missing gripper meshes: ' + ', '.join(profile['missing_meshes']))
    arm_urdf = Path(arm_urdf).resolve()
    tree = ET.parse(arm_urdf)
    root = tree.getroot()
    if root.find("link[@name='table_surface']") is not None:
        raise ValueError('use the unmounted arm URDF to avoid a duplicate mount')
    _absolute_meshes(root, arm_urdf.parent)
    fragment_path = Path(profile['assembly_urdf'])
    fragment = ET.parse(fragment_path).getroot()
    _absolute_meshes(fragment, fragment_path.parent)
    for name in FINGER_LINKS:
        existing = root.find(f"link[@name='{name}']")
        if existing is None:
            raise ValueError(f'arm model must contain finger link {name}')
        replacement = fragment.find(f"link[@name='{name}']")
        for tag in ('visual', 'collision'):
            for node in list(existing.findall(tag)):
                existing.remove(node)
            for node in replacement.findall(tag):
                existing.append(deepcopy(node))
    material_names = {node.get('name') for node in root.findall('material')}
    for material in fragment.findall('material'):
        if material.get('name') not in material_names:
            root.append(deepcopy(material))
    camera_source = _attach_camera(root, camera_profile_path) if camera_profile_path is not None else None
    if mount_height_m:
        ET.SubElement(root, 'link', name='table_surface')
        joint = ET.SubElement(root, 'joint', name='table_to_base', type='fixed')
        ET.SubElement(joint, 'parent', link='table_surface')
        ET.SubElement(joint, 'child', link='base_link')
        ET.SubElement(joint, 'origin', xyz=f'0 0 {mount_height_m:.9g}', rpy='0 0 0')
    output = Path(output).resolve()
    if output in {arm_urdf, fragment_path, camera_source}:
        raise ValueError('output must not overwrite a source model')
    for mesh in root.iter('mesh'):
        mesh_path = Path(mesh.get('filename'))
        if not mesh_path.is_file():
            raise FileNotFoundError(mesh_path)
        mesh.set('filename', os.path.relpath(mesh_path, output.parent))
    root.set('name', root.get('name') + '_' + profile['model'])
    output.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(tree, space='  ')
    tree.write(output, encoding='utf-8', xml_declaration=True)
    return output
