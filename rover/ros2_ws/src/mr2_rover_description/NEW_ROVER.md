# 2027 drive chassis

Build up to `mr2_simulation` in Jazzy
and source its install space. For Gazebo Harmonic with Bullet Featherstone, run

```bash
ros2 launch mr2_simulation new_rover_sim.launch.py
```

Use `headless:=true` for server-only operation. Send `geometry_msgs/msg/Twist`
on `/base/cmd_vel` in an isolated simulation domain. The controller publishes
`/wheel_encoder/odometry`. Compare the two rocker angles using Gazebo's
`/new_rover/physics_joints` topic. Their sum should stay close to zero.

To export the kinematic model with package mesh URIs, run

```bash
xacro "$(ros2 pkg prefix --share mr2_rover_description)/2027/rover.urdf.xacro" > new_rover.urdf
```

## Geometry and assumptions

- The STEP assembly uses +Y forward, −X left and +Z up. The model uses ROS
  axes with the origin at the midpoint of the rocker pivots. The four
  steering assemblies are straightened from their ±20° CAD poses.
- Left fixed bearing parts and moving adapter plates are reflected across
  the chassis centre plane onto the right side. Each stays on its own
  rigid link. Mesh dimensions are in metres.
- The wheelbase is 0.9603659 m and the track is 0.8095446 m. The model
  uses the V3 wheel with 0.167 m unloaded radius and 0.090 m width. The
  wheel STEP Z midpoint coincides with the original wheel centre plane.
  The tire and six holders share a rigid link with the hub. Contact uses
  a smooth cylinder. Wheel inertia assumes a uniform 2 kg annulus with a
  0.125 m inner radius. Keep field calibration separate.
- The ideal averaging linkage uses a native −1 mimic constraint. Both Bullet training models
  disable ros2_control mimic tracking. The individual linkage bars
  have no independent dynamics. The legacy DART conversion strips native
  mimic and must be avoided for this model.
- Mass, inertia, rocker travel, damping and contact coefficients are
  simulation estimates. Collision shapes are simplified. The default model covers
  the drive chassis. Arm mounting is provisional.
- For a custom `world:=/absolute/path.sdf`, copy the ground contact settings
  from `mr2_simulation/worlds/new_rover.sdf` to the driving surfaces. High torsional
  friction on the ground can prevent steering under load.

## Simulation motor model

The launch file loads `2027/controllers/drive.yaml`, `2027/chassis/geometry.yaml` and
`mr2_simulation/2027/overrides.yaml`. This keeps the motion limits and controller geometry
shared with the physical rover. The overlay enables vector-fit odometry
and disables thermal protection because Gazebo has no winding temperatures.
The unloaded collision radius is 0.167 m and the controller uses 0.166956 m.

The standalone URDF exports operational limits. The low-level Gazebo launch
defaults to `direct` and loads the `mr2_rover_gazebo/Motors` ros2_control system.
With `mode:=vcan` it loads CanHW and the production motor Devices in a separate
controller manager. The Gazebo CanSystem plugin responds on an active Linux
vcan link. Both paths share output-shaft dynamics and passive rocker joints.
For manual operation use the [URC training launcher](../../../../simulation/urc2026/README.ko.md)
to start the dashboard and virtual XBee together with either path.

- GIM6010-36 steering uses a position target, ±135° travel and a 90°/s
  speed ceiling. The speed profile uses the per-wheel DA acceleration and
  deceleration from `2027/hardware/devices.yaml` (180°/s² each). Gazebo applies
  the resulting velocity command subject to the joint effort limit.
- RS06 drive caps the requested speed at 0.8 m/s divided by the rolling
  radius. The reference ramps at 12 rad/s². A PI loop compares this
  reference to the actual wheel speed on each physics tick and applies a
  bounded torque. Wheel speed can change under external loads. Published
  wheel effort is the simulated motor torque command.
- The 2026-11-26 configuration readbacks give 5.5 A steering Iq, 16 A
  drive current, 36 Nm drive torque limit and drive speed gains 6 and
  0.02. The 36 Nm limit comes from register 0x700B. CAN feedback scaling
  has no role in the torque calculation. The velocity profile setting
  0x7022 is acceleration in rad/s².
- Current limits and gain readbacks live in `2027/motors/limits.yaml`.
  The assumed control frequency lives in `mr2_simulation/2027/motors.yaml`. Assuming sinusoidal
  peak currents, the model uses Kt times current divided by √2 and caps
  drive torque at the register limit. This gives approximately 16.72 Nm
  for steering and 12.33 Nm for drive. The [GIM GDZ468H specification](https://www.steadywin.cn/en/pd.jsp?id=13)
  gives 4.3 Nm/A without specifying the current convention. The
  [RS06 manual](https://files.seeedstudio.com/products/RobStride/Product%20Literature/RS06/RS06User%20Manual251112.pdf#page=3)
  gives 1.09 Nm/Arms. The native speed gains are approximated as peak
  current gains with the integral increment normalized to a 1 kHz loop.
  Calibrate these assumptions against loaded motor measurements before
  using the model to predict absolute traction or current draw.
- Motor electrical transients, internal filters, gearbox losses, thermal
  behavior and CAN watchdogs are outside this mechanical simulation.
