"""Resolve a single generation before starting a controller manager."""

import math
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_path


def validate_geometry(geometry):
    for key in ("wheel_base", "track_width", "wheel_radius"):
        value = geometry.get(key)
        if type(value) is not float or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{key} must be a finite positive distance in metres")


def model_directory(year):
    if year not in ("2026", "2027"):
        raise ValueError(f"Unknown rover year {year}")
    folder = get_package_share_path("mr2_rover_description") / year
    geometry = yaml.safe_load((folder / "chassis/geometry.yaml").read_text())
    validate_geometry(geometry["rover_controller"]["ros__parameters"])
    return folder


def controller_files(year, *, arm=False, override=None):
    folder = model_directory(year)
    drive = folder / "controllers/drive.yaml"
    if override:
        requested = Path(override)
        other = folder.parent / ("2026" if year == "2027" else "2027")
        if requested.resolve() == (other / "controllers/drive.yaml").resolve():
            raise ValueError("Mismatched rover and controller generation")
        drive = requested
    files = [drive, folder / "chassis/geometry.yaml"]
    if arm:
        if year != "2026":
            raise ValueError("2027 arm hardware is not configured")
        files.append(folder.parent / "2026/controllers/arm.yaml")
    return [str(path) for path in files]
