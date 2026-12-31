"""Map the local servicing generator's SDF subset into the same MuJoCo world."""
from math import cos, radians, sin
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

from lander.typing_state import Keyboard
from .rover import CACHE, ROVER, STATION, TUBE, add_inertia, dimensions, mesh_name, vector

ROOT = Path(__file__).resolve().parents[1] / "lander"
ASSETS = ROOT / "urc_lander"


def prepare():
    # Use the existing generator, including the decals and 15 independent rods.
    # --drive-world keeps the checked-in world template unchanged.
    world = ASSETS / "lite.sdf"
    sources = (ROOT/"build.py", ROOT/"fit.json", ROOT/"servicing.sdf")
    generated = [world, *(ASSETS/f"{name}.sdf" for name in
                          ("model", "sample_cache", "rack_tube", "sample_tube"))]
    newest = max(path.stat().st_mtime for path in sources)
    if any(not path.exists() or path.stat().st_mtime < newest for path in generated):
        subprocess.run([sys.executable, str(ROOT/"build.py"), "--drive-world", str(world)], check=True)
    return ET.parse(world).findall("world/include")


def pose(item):
    return tuple(map(float, item.findtext("pose").split()))


def transform(frame, point, *, inverse=False):
    # The generator uses level parent frames. Rods and individual shapes can tilt.
    x, y, z, roll, pitch, yaw = frame
    if not inverse and not any(point):
        return frame
    if roll or pitch:
        raise ValueError("Expected a level station frame")
    if inverse:
        yaw = -yaw
    c, s = cos(yaw), sin(yaw)
    u, v, h, a, b, t = point
    if inverse:
        u, v, h = u-x, v-y, h-z
        x = y = z = 0
    return x+c*u-s*v, y+s*u+c*v, z+h, a, b, t+yaw


def placement(p):
    return dict(pos=vector(p[:3]), euler=vector(p[3:]))


def add_link(body, link, asset, group):
    mass = link.find("inertial")
    add_inertia(body, mass.findtext("mass"), {k.tag: k.text for k in mass.find("inertia")},
                vector(pose(mass)[:3]))
    for role in ("visual", "collision"):
        for item in link.findall(role):
            shape = item.find("geometry")[0]
            g = ET.SubElement(body, "geom", type=shape.tag, **placement(pose(item)))
            if shape.tag == "mesh":
                path = ASSETS / Path(shape.findtext("uri")).name
                g.set("mesh", mesh_name(asset, path))
            else:
                g.set("size", dimensions(shape.tag, {k.tag: k.text for k in shape}))
            if role == "collision":
                # Overlapping primitives on one assembly must not fight each other.
                # Separate tubes still collide with one another and both assemblies.
                mask = ROVER | TUBE | (CACHE if group == STATION else STATION)
                g.attrib.update(contype=str(group), conaffinity=str(mask), rgba="0 0 0 0")
                continue
            g.attrib.update(contype="0", conaffinity="0", group="2", rgba=item.findtext("material/diffuse"))
            texture = item.findtext("material/pbr/metal/albedo_map")
            if texture:
                path = ASSETS / Path(texture).name
                if asset.find(f"texture[@name='{path.stem}']") is None:
                    ET.SubElement(asset, "texture", name=path.stem, type="2d", file=str(path))
                    ET.SubElement(asset, "material", name=path.stem, texture=path.stem)
                g.set("material", path.stem)


def station(scene):
    world = scene.find("worldbody")
    frames = {None: (0.,)*6}
    for item in prepare():
        name = item.findtext("name")
        frame = frames[item.find("pose").get("relative_to")]
        frames[name] = transform(frame, pose(item))
        file = item.findtext("uri").removeprefix("model://urc_lander").lstrip("/") or "model.sdf"
        model = ET.parse(ASSETS/file)
        group = {"urc_lander": STATION, "sample_cache": CACHE}.get(name, TUBE)
        joints = {j.findtext("child"):j for j in model.findall("model/joint") if j.get("type") != "fixed"}
        parents = {}
        for link in model.findall("model/link"):
            child = link.get("name")
            p = pose(link)
            frames[f"{name}::{child}"] = transform(frames[name], p)
            joint = joints.get(child)
            if joint is not None:
                parent, origin = parents[joint.findtext("parent")]
                local = transform(origin, p, inverse=True)
            else:
                parent, local = world, frames[f"{name}::{child}"]
            body = ET.SubElement(parent, "body", name=name if group == TUBE else child, **placement(local))
            parents[child] = body, p
            if joint is not None:
                axis = joint.find("axis")
                # At 2 ms these small hinges need numerical inertia for stable stops.
                small = joint.get("name").startswith(("cover_", "switch_"))
                ET.SubElement(body, "joint", name=joint.get("name"),
                              armature=".00001" if small else "0",
                              solreffriction=".004 1", solimpfriction=".9999 .9999 .001",
                              type="slide" if joint.get("type") == "prismatic" else "hinge",
                              axis=axis.findtext("xyz"), range="0 "+axis.findtext("limit/upper"),
                              damping=axis.findtext("dynamics/damping"),
                              frictionloss=axis.findtext("dynamics/friction"),
                              stiffness=axis.findtext("dynamics/spring_stiffness"))
            elif group != STATION:
                ET.SubElement(body, "freejoint", name=name)
            add_link(body, link, scene.find("asset"), group)

    # One loose, amber-marked practice tube in addition to the preloaded rack.
    tube = ET.SubElement(world, "body", name="sample_tube", pos="1.18 .2 .001")
    ET.SubElement(tube, "freejoint", name="sample_tube")
    add_link(tube, ET.parse(ASSETS/"sample_tube.sdf").find("model/link"), scene.find("asset"), TUBE)


class Mechanisms:
    """Apply the same position stops as lander/interlocks.cc before integration."""
    def __init__(self, m, d):
        pairs = [("latch", "hatch", 60), ("cache_lock", "cache_lid", 88)]
        pairs.extend((f"cover_{i}", f"switch_{i}", 70) for i in range(1, 8))
        self.pairs = [(d.joint(gate).qpos, d.joint(driven).qpos,
                       m.joint(gate).range, m.joint(driven).range,
                       radians(angle), m.joint(driven).range[1]) for gate, driven, angle in pairs]
        self.keys = {m.joint(i).name: d.joint(i).qpos
                     for i in range(m.njnt) if m.joint(i).name.startswith("key_")}
        self.hatch = d.joint("hatch").qpos

    def reset(self):
        self.keyboard = Keyboard()
        for _, _, gate, driven, _, _ in self.pairs:
            gate[0], driven[1] = 0, .0001

    def update(self):
        for gate, driven, gate_range, driven_range, threshold, travel in self.pairs:
            held = driven_range[1] == travel and driven[0] > .008
            gate_range[0] = threshold if held else 0
            driven_range[1] = travel if gate[0] >= threshold or held else .0001
        positions = {k: q[0] for k, q in self.keys.items()}
        positions["hatch"] = self.hatch[0]
        self.keyboard.update(positions)
