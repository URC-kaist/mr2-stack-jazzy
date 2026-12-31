"""Flat-ground MuJoCo training world. No rendering or ROS callbacks in the physics loop."""
import math
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from .rover import render_assets, rover


def make_scene():
    return ET.fromstring("""
    <mujoco model="MR2 Lite">
      <compiler angle="radian" eulerseq="XYZ" inertiafromgeom="false"/>
      <option timestep="0.002" integrator="implicitfast" cone="elliptic" iterations="30"/>
      <visual>
        <global offwidth="1280" offheight="720"/>
        <headlight ambient=".45 .45 .45" diffuse=".55 .55 .55"/>
        <map znear=".002" zfar="30"/>
      </visual>
      <default>
        <geom solref=".006 1" solimp=".97 .995 .001" friction="1 .004 .0001"/>
        <joint solreflimit=".004 1" solimplimit=".995 .999 .001"/>
      </default>
      <asset/>
      <worldbody>
        <geom name="floor" type="plane" size="0 0 .1" contype="16" conaffinity="15"
              rgba=".61 .49 .35 1"/>
      </worldbody>
      <equality/>
      <actuator/>
    </mujoco>
    """)


class World:
    """Use velocity commands on steering and 2026 wheels, torque on 2027
    wheels, and position targets on arm joints. Names and units follow URDF.
    """
    def __init__(self, urdf, year, arm, *, lander=True, cameras=()):
        scene = make_scene()
        initial, speeds = rover(scene, urdf, year, arm, cameras)
        if lander:
            from .station import Mechanisms, station
            station(scene)
        assets = render_assets(scene)
        self.model = m = mj.MjModel.from_xml_string(ET.tostring(scene, encoding="unicode"), assets)
        self.data = d = mj.MjData(m)
        mj.mj_forward(m, d)
        tire = m.geom("fl_wheel_collision_0")
        m.qpos0[2] += tire.size[0] - d.geom(tire.id).xpos[2]
        self._mechanisms = Mechanisms(m, d) if lander else None
        self._initial = initial
        self._axes = {m.actuator(i).name: i for i in range(m.nu)}
        self._servos = [(self._axes[name], speed*m.opt.timestep) for name, speed in speeds.items()]
        self._dofs = [m.joint(name).dofadr[0] for name in speeds]
        self._target = np.zeros(m.nu)
        self.reset()

    def reset(self):
        mj.mj_resetData(self.model, self.data)
        if self._mechanisms:
            self._mechanisms.reset()
            self.keyboard = self._mechanisms.keyboard
        self._target.fill(0)
        for name, value in self._initial.items():
            self.data.joint(name).qpos[0] = value
            self._target[self._axes[name]] = value
        self.data.ctrl[:] = self._target
        mj.mj_forward(self.model, self.data)

    def step(self, commands):
        m, d = self.model, self.data
        for name, value in commands.items():
            if not math.isfinite(value):
                raise ValueError(f"Non-finite command for {name}")
            i = self._axes[name]
            self._target[i] = min(max(value, m.actuator_ctrlrange[i, 0]), m.actuator_ctrlrange[i, 1])
        for name, i in self._axes.items():
            if name.endswith(("_wheel_joint", "_steering_joint")):
                d.ctrl[i] = commands.get(name, 0.)
        for i, delta in self._servos:
            d.ctrl[i] += max(-delta, min(delta, self._target[i]-d.ctrl[i]))
        if self._dofs:
            d.qfrc_applied[self._dofs] = d.qfrc_bias[self._dofs]
        if self._mechanisms:
            self._mechanisms.update()
        mj.mj_step(m, d)
