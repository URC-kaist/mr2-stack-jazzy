from pathlib import Path

from setuptools import setup

name = "mr2_simulation"
share = f"share/{name}"
assets = {}
for folder in ("2026", "2027", "common", "config", "launch", "meshes", "worlds"):
    for path in sorted(Path(folder).rglob("*")):
        if path.is_file() and "__pycache__" not in path.parts:
            assets.setdefault(f"{share}/{path.parent}", []).append(str(path))

setup(
    name=name,
    version="0.1.0",
    packages=[name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + name]),
        (share, ["package.xml", "model.config"]),
        *assets.items(),
    ],
    install_requires=["setuptools"],
    maintainer="MR2",
    maintainer_email="mr2@todo.todo",
    description="MR2 simulation models, worlds, sensor configuration and launch files.",
    license="MIT",
)
