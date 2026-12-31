"""Translate the assembled training URDF without collapsing measurement frames."""
from math import isfinite, pi
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_path

ZERO = "0 0 0"
ROVER, STATION, CACHE, TUBE, FLOOR = 1, 2, 4, 8, 16


def vector(values):
    return " ".join(map(str, values))


def origin(parent):
    pose = parent.find("origin")
    if pose is None:
        return {}
    return {"pos": pose.get("xyz", ZERO), "euler": pose.get("rpy", ZERO)}


def dimensions(kind, params):
    if kind == "box":
        size = [float(s)/2 for s in params["size"].split()]
    elif kind in ("cylinder", "capsule"):
        size = [float(params["radius"]), float(params["length"])/2]
    elif kind == "sphere":
        size = [float(params["radius"])]
    else:
        raise ValueError(f"Unsupported primitive {kind}")
    if not all(isfinite(x) and x > 0 for x in size):
        raise ValueError(f"Invalid {kind} dimensions: {size}")
    return vector(size)


def add_inertia(body, mass, inertia, pos):
    tensor = vector(inertia.get(i, "0") for i in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz"))
    ET.SubElement(body, "inertial", mass=mass, pos=pos, fullinertia=tensor)


def mesh_name(asset, path, scale="1 1 1"):
    # Deduplicate repeated tires, supports and lander labels.
    name = f"{path.stem}_{scale.replace(' ', '_')}"
    if asset.find(f"mesh[@name='{name}']") is None:
        ET.SubElement(asset, "mesh", name=name, file=str(path), scale=scale,
                      inertia="shell", maxhullvert="64")
    return name


def render_assets(scene):
    """Cluster render-only STL vertices at 1 mm. Native STL input is capped
    at 200,000 faces per asset. All contacts use the original primitives.
    """
    assets = {}
    for mesh in scene.findall("asset/mesh"):
        path = Path(mesh.get("file"))
        if path.suffix != ".stl" or path.stat().st_size < 500000:
            continue
        faces = np.fromfile(path, offset=84, dtype=[
            ("normal", "<3f"), ("vertices", "<(3,3)f"), ("attr", "<u2")])
        vertices = faces["vertices"]
        vertices[:] = np.rint(vertices * 1000) * .001
        normals = np.cross(vertices[:, 1]-vertices[:, 0], vertices[:, 2]-vertices[:, 0])
        areas = np.linalg.norm(normals, axis=1)
        valid = areas > 1e-10
        faces["normal"][valid] = normals[valid] / areas[valid, None]
        key = mesh.get("name") + ".stl"
        mesh.set("file", key)
        assets[key] = bytes(80) + int(valid.sum()).to_bytes(4, "little") + faces[valid].tobytes()
    return assets


def add_geoms(body, link, asset, share):
    name = link.get("name")
    for role in ("visual", "collision"):
        for i, item in enumerate(link.findall(role)):
            shape = item.find("geometry")[0]
            geom = ET.SubElement(body, "geom", type=shape.tag, name=f"{name}_{role}_{i}", **origin(item))
            if role == "collision":
                geom.attrib.update(contype=str(ROVER), conaffinity=str(STATION|CACHE|TUBE|FLOOR))
                if name.endswith("_finger"):
                    geom.attrib.update(friction="1.3 0.002 0.0001", condim="4")
            else:
                color = item.find("material/color")
                if color is not None:
                    geom.set("rgba", color.get("rgba"))
                elif "wheel" in name:
                    geom.set("rgba", ".12 .13 .15 1")
            if shape.tag == "mesh":
                uri = shape.get("filename")
                if uri.startswith("package://mr2_rover_description/"):
                    path = share / uri.split("/", 3)[3]
                else:
                    path = Path(uri.removeprefix("file://"))
                geom.set("mesh", mesh_name(asset, path, shape.get("scale", "1 1 1")))
            else:
                geom.set("size", dimensions(shape.tag, shape.attrib))
            if role == "visual":
                geom.attrib.update(contype="0", conaffinity="0", group="2")
            else:
                geom.set("rgba", "0 0 0 0")


def rover(scene, urdf, year, arm, cameras):
    if year not in ("2026", "2027") or arm not in ("none", "2027", "legacy") or (
            arm == "2027" and year != "2027"):
        raise ValueError(f"Unsupported rover: {year}/{arm}")
    robot = ET.fromstring(urdf)
    share = get_package_share_path("mr2_rover_description")
    drive = yaml.safe_load((share/year/"controllers/drive.yaml").read_text())
    steer = drive["rover_controller"]["ros__parameters"]["max_steer"]
    limits = yaml.safe_load((share/year/"controllers/arm.yaml").read_text()) if arm == "2027" else {}
    initial = {"J3": pi/2} if arm == "2027" else {}
    if arm == "legacy":
        home = robot
        if robot.find("ros2_control/joint[@name='arm_j3']/state_interface/param[@name='initial_value']") is None:
            # The CAN description only carries device parameters. Reuse the
            # direct training home instead of interpreting motor offsets as pose.
            from mr2_simulation.training import description
            home = ET.fromstring(description("direct", year=year, arm=arm))
        for j in home.findall("ros2_control/joint"):
            angle = j.findtext("state_interface/param[@name='initial_value']")
            if angle is not None and j.get("name").startswith("arm_"):
                initial[j.get("name")] = float(angle)
    joints = {j.get("name"): j for j in robot.findall("joint")}
    links = {l.get("name"): l for l in robot.findall("link")}
    bodies = {}
    asset = scene.find("asset")
    actuator = scene.find("actuator")
    speeds = {}

    def add_joint(body, node):
        name = node.get("name")
        limit = node.find("limit")
        attrs = dict(name=name, axis=node.find("axis").get("xyz"),
                     type="slide" if node.get("type") == "prismatic" else "hinge")
        if name.endswith("_steering_joint"):
            attrs["range"] = vector([-steer, steer])
        elif name in limits:
            attrs["range"] = vector(limits[name][:2])
        elif "lower" in limit.attrib:
            attrs["range"] = vector([limit.get("lower"), limit.get("upper")])
        joint = ET.SubElement(body, "joint", **attrs)
        mimic = node.find("mimic")
        if mimic is not None:
            coefficients = [mimic.get("offset", "0"), mimic.get("multiplier", "1"), 0, 0, 0]
            ET.SubElement(scene.find("equality"), "joint", joint1=name, joint2=mimic.get("joint"),
                          polycoef=vector(coefficients), solref=".004 1", solimp=".995 .999 .001")
            return
        if name.endswith("_rocker_joint"):
            return
        effort = float(limit.get("effort"))
        speed = float(limit.get("velocity"))
        args = dict(name=name, joint=name, forcerange=vector([-effort, effort]))
        if name.endswith("_wheel_joint") and year == "2027":
            ET.SubElement(actuator, "motor", ctrlrange=args["forcerange"], **args)
        elif name.endswith(("_steering_joint", "_wheel_joint")):
            ET.SubElement(actuator, "velocity", kv="15", ctrlrange=vector([-speed, speed]), **args)
        else:
            # The outer controller limits speed and acceleration. Rate-limit the
            # simulated position servo too, including direct training setpoints.
            speeds[name] = limits[name][2] if name in limits else speed
            joint.set("armature", ".02")
            ET.SubElement(actuator, "position", kp="5000", dampratio="1",
                          ctrlrange=attrs["range"], **args)

    def visit(parent, name, node=None):
        body = ET.SubElement(parent, "body", name=name, **(origin(node) if node is not None else {}))
        bodies[name] = body
        if node is None:
            ET.SubElement(body, "freejoint", name="chassis_pose")
        elif node.get("type") != "fixed":
            add_joint(body, node)
        link = links[name]
        inertia = link.find("inertial")
        if inertia is not None:
            add_inertia(body, inertia.find("mass").get("value"), inertia.find("inertia").attrib,
                        origin(inertia).get("pos", ZERO))
        add_geoms(body, link, asset, share)
        for j in joints.values():
            if j.find("parent").get("link") == name:
                visit(body, j.find("child").get("link"), j)

    visit(scene.find("worldbody"), "base_link")
    for name, parent, pos, quat, fovy in cameras:
        ET.SubElement(bodies[parent], "camera", name=name, pos=vector(pos), quat=vector(quat),
                      fovy=str(fovy))
    return initial, speeds
