"""Resolve alternate finger meshes while preserving the SDK control model contract."""
from pathlib import Path
from xml.etree import ElementTree as ET


def geometry_urdf(arm, profile_path):
    root=Path(profile_path).resolve().parent
    control=(root/arm['urdf']).resolve()
    shape=(root/arm.get('gripper_geometry_urdf',arm['urdf'])).resolve()
    if shape!=control:
        original,candidate=[ET.parse(path).getroot() for path in (control,shape)]
        def joints(model):
            return {j.get('name'):[(n.tag,dict(n.attrib)) for n in j.iter()] for j in model.findall('joint')}
        if joints(original)!=joints(candidate) or {n.get('name') for n in original.findall('link')}!={n.get('name') for n in candidate.findall('link')}:
            raise ValueError('alternate gripper geometry must preserve the control model links and all joint transforms/limits')
    return shape
