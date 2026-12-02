"""Apply a registered printed-fork fixture to a production MuJoCo scene."""

import xml.etree.ElementTree as ET
from simulacrum import mjcf

base_builder = mjcf.build_mjcf


def printed_scene(fixture_path, *scene_args, **kwargs):
    # Transfer only registered mesh geometry. Keep all production contact
    # properties, wrist/body mass, and controller indices from the base scene.
    root = ET.fromstring(base_builder(*scene_args, **kwargs))
    fork = root.find(".//body[@name='lift_fork']")
    reference = fork.find("geom[@name='lift_fork_geom']")
    attrs = {
        k: v
        for k, v in reference.attrib.items()
        if k not in ("name", "type", "pos", "size", "mass")
    }
    for g in fork.findall("geom"):
        g.attrib.update(contype="0", conaffinity="0")
    fixture = ET.parse(fixture_path)
    parts = fixture.findall(".//body[@name='fork']/geom[@type='mesh']")
    assert len(parts) == 58
    asset = root.find("asset")
    if asset is None:
        asset = ET.SubElement(root, "asset")
    for g in parts:
        name = g.attrib["mesh"]
        mesh = fixture.find(f".//asset/mesh[@name='{name}']")
        asset.append(mesh)
        ET.SubElement(
            fork, "geom", dict(attrs, name=name, mesh=name, type="mesh", mass="0")
        )
    return ET.tostring(root, encoding="unicode")
