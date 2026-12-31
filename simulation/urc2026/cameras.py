"""Compile one training calibration for Xacro, the ROS encoder and Gateway."""

import math

from ament_index_python.packages import get_package_share_path

CONFIG = get_package_share_path("mr2_simulation") / "config/cameras.yaml"
PRESETS = {"off": (), "front": ("front",), "all": ("front",)}


def _stream(name, cam, order, arm):
    if not isinstance(cam, dict):
        raise TypeError(f"Missing camera {name}")

    def integer(key, low, high, even=False):
        n = cam.get(key)
        if type(n) is not int or not low <= n <= high or (even and n % 2):
            raise ValueError(f"Invalid {name}.{key}: {n}")
        return n

    def finite(v):
        return type(v) in (float, int) and math.isfinite(v)

    if arm == "2027" and name == "wrist":
        cam = {**cam, **cam["arm_2027"]}
    xyz = cam.get("legacy_xyz", cam.get("xyz")) if arm == "legacy" else cam.get("xyz")
    if not isinstance(xyz, list) or len(xyz) != 3 or not all(map(finite, xyz)):
        raise ValueError(f"Invalid {name}.xyz")
    if (
        not all(finite(cam.get(k)) for k in ("yaw_deg", "pitch_deg", "hfov_deg"))
        or not 0 < cam["hfov_deg"] < 180
    ):
        raise ValueError(f"Invalid angles for {name}")
    port = integer("udp_port", 1024, 65535)
    fps = integer("fps", 1, 120)
    return {
        "stream_id": name,
        "mount": {
            "xyz": xyz,
            "pitch": math.radians(cam["pitch_deg"]),
            "yaw": math.radians(cam["yaw_deg"]),
            "hfov": math.radians(cam["hfov_deg"]),
        },
        "source": {
            "type": "ros_topic",
            "ros_topic": f"/training/{name}/image_raw",
            "ros_encoding": "rgb8",
        },
        "width": integer("width", 16, 4096, True),
        "height": integer("height", 16, 4096, True),
        "framerate": fps,
        "udp_port": port,
        "encoder": {
            "type": "x264enc",
            "bitrate_kbps": integer("bitrate_kbps", 100, 50000),
            "keyframe_interval": fps,
            "speed_preset": "ultrafast",
            "tune": "zerolatency",
        },
        "display": {"label": name.title(), "order": order + 1, "panel": "delivery"},
    }


def camera_config(calibration, preset, arm="none"):
    names = ("front_sbs",) if preset == "sbs" else PRESETS[preset]
    if preset in ("all", "sbs") and arm in ("legacy", "2027"):
        names += ("wrist",)
    streams = []
    for order, name in enumerate(names):
        if name != "front_sbs":
            streams.append(_stream(name, calibration.get(name), order, arm))
            continue
        camera = {**calibration["front"], **calibration["sbs"]}
        baseline = camera["baseline_m"]
        if type(baseline) not in (float, int) or not math.isfinite(baseline) or baseline <= 0:
            raise ValueError("Invalid stereo baseline")
        stream = _stream(name, camera, order, arm)
        stream["mount"]["baseline_m"] = baseline
        stream["width"] *= 2
        stream["display"]["label"] = "Front SBS"
        stream["stereo"] = {"layout": "sbs", "eye_order": "left-right"}
        streams.append(stream)
    if arm == "2027" and "wrist" in names:
        streams[names.index("wrist")]["mount"]["parent"] = "gripper_link"
    if len({stream["udp_port"] for stream in streams}) != len(streams):
        raise ValueError("Duplicate UDP port")
    return {"version": 1, "streams": streams}
