# neroarm_control

Minimal Nero arm package with:

- Vendored Nero URDF, left/right Revo2 hand URDFs, and RViz meshes from the
  official AgileX `agx_arm_urdf` repository.
- Same side-mounted base transforms as `demo2v2`.
- Same Nero physical joint limits as `demo2v2`.
- A shared `joint_direction_matrix` for simulation and real `move_j` commands.
- Safe real-arm driver: `execute_motion=false` by default.

## One-click Run

Build the package and start both real arms. The default mapping is left arm on
`can1`, right arm on `can0`, with physical motion enabled and dance group `0`
(all dance groups in sequence):

```bash
./run.sh
```

Before launching the drivers, the script configures both CAN interfaces at
`1000000` bit/s using `sudo ip link`. Override the bitrate when necessary:

```bash
CAN_BITRATE=500000 ./run.sh
```

At startup, choose the input backend from the interactive menu:

```text
1) Keyboard device (/dev/input/event3)
2) X11 input
```

For non-interactive startup, select it through the environment:

```bash
NERO_INPUT_BACKEND=evdev NERO_INPUT_DEVICE=/dev/input/event3 ./run.sh
NERO_INPUT_BACKEND=x11 DISPLAY=:0 ./run.sh
```

> **Warning:** `./run.sh` now controls physical hardware. Clear the arm workspace
> and confirm the CAN mapping before running it.

Launch arguments can be appended directly. Use `--no-build` to skip rebuilding:

```bash
./run.sh dance_group:=2
./run.sh --no-build dual:=false side:=left
./run.sh mode:=sim execute_motion:=false
```

The Nero and Revo2 assets are installed by this package, so a separate
`agx_arm_description` workspace is no longer required.

## Create And Build

This package is already laid out like a normal ROS 2 Python package:

```bash
cd ~/demo_ws
colcon build --packages-select neroarm_control
source install/setup.bash
```

## Base Direction

The launch files use the same base orientation as `demo2v2`:

- `side:=left`: `y=0.35`, `pitch=-1.5707963`, `yaw=-1.5707963`
- `side:=right`: `y=-0.35`, `pitch=-1.5707963`, `yaw=1.5707963`

## Unified Launch

All simulation, real-arm, single-arm, dual-arm, and dance modes use one launch file:

```bash
ros2 launch neroarm_control neroarm.launch.py
```

Common parameters:

- `mode:=sim` or `mode:=real`
- `dual:=true` or `dual:=false`
- `side:=left` or `side:=right` when `dual:=false`
- `dance:=true` to start the dance node
- `dance_group:=1` for the normal dance, `dance_group:=2` for wotagei
- `dance_group:=3` for mechanical bow/orbit/fold motions
- `dance_group:=4` for low `j2 < 0` under-scoop motions
- `execute_motion:=false` for real-arm dry-run, `execute_motion:=true` for real motion

Show both arms in RViz simulation:

```bash
ros2 launch neroarm_control neroarm.launch.py mode:=sim dual:=true
```

Make both simulated arms dance:

```bash
ros2 launch neroarm_control neroarm.launch.py mode:=sim dual:=true dance:=true
```

Use dance group 2 for wotagei:

```bash
ros2 launch neroarm_control neroarm.launch.py mode:=sim dual:=true dance:=true dance_group:=2
```

Use dance group 3 for mechanical bow/orbit/fold motions:

```bash
ros2 launch neroarm_control neroarm.launch.py mode:=sim dual:=true dance:=true dance_group:=3
```

Use dance group 4 for low `j2 < 0` under-scoop motions:

```bash
ros2 launch neroarm_control neroarm.launch.py mode:=sim dual:=true dance:=true dance_group:=4
```

Faster or slower, or set each key action duration:

```bash
ros2 launch neroarm_control neroarm.launch.py dance:=true speed_scale:=1.4 action_duration:=1.0
```

The current dance action number is published as an integer:

```bash
ros2 topic echo /neroarm_dance/action_id
```

The current dance group number is also published:

```bash
ros2 topic echo /neroarm_dance/group_id
```

Adjust wrist joints `j5` to `j7`. Smaller values make wrist motion calmer:

```bash
ros2 launch neroarm_control neroarm.launch.py dance:=true wrist_scale:=0.65
```

The dance subtracts `45` degrees from `j2` before physical-limit clamping:

```bash
ros2 launch neroarm_control neroarm.launch.py dance:=true j2_offset_deg:=-45
```

Safety filtering is enabled by default. Commands that enter either base keepout
zone or the vertical center space between the two bases are rejected:

```bash
ros2 launch neroarm_control neroarm.launch.py \
  center_keepout_half_x:=0.28 center_keepout_half_y:=0.45
```

Send commands to each side:

```bash
ros2 run neroarm_control neroarm_command --ros-args \
  -p command_topic:=/left/neroarm/command_joints \
  -p target_joints_deg:="[0,90,0,20,0,0,0]"

ros2 run neroarm_control neroarm_command --ros-args \
  -p command_topic:=/right/neroarm/command_joints \
  -p target_joints_deg:="[0,90,0,-20,0,0,0]"
```

Show one arm only:

```bash
ros2 launch neroarm_control neroarm.launch.py mode:=sim dual:=false side:=left
```

Publish a target in degrees:

```bash
ros2 run neroarm_control neroarm_command --ros-args \
  -p target_joints_deg:="[0,90,0,30,0,0,0]"
```

The command topic is `/neroarm/command_joints`, in radians, as `std_msgs/Float32MultiArray`
with seven values for the single command tool. The launch-controlled arms use
`/left/neroarm/command_joints` and `/right/neroarm/command_joints`.

## Direction Matrix

`joint_direction_matrix` maps logical commands to motor/URDF joint directions:

```text
motor_joints = joint_direction_matrix @ logical_joints + joint_zero_offset
```

Default launch directions are:

```text
left_joint_direction_matrix  = [1,1,1,1,1,1,1]
right_joint_direction_matrix = [1,1,1,1,1,1,1]
```

`neroarm_dance` mirrors the right arm with `mirror_right:=true` by default, so
the right arm direction matrix should stay identity unless you are correcting a
real hardware joint sign.

To flip joint 2 only:

```bash
ros2 launch neroarm_control neroarm.launch.py \
  left_joint_direction_matrix:="[1,0,0,0,0,0,0, 0,-1,0,0,0,0,0, 0,0,1,0,0,0,0, 0,0,0,1,0,0,0, 0,0,0,0,1,0,0, 0,0,0,0,0,1,0, 0,0,0,0,0,0,1]"
```

You can also pass a short diagonal form:

```bash
ros2 launch neroarm_control neroarm.launch.py \
  left_joint_direction_matrix:="[1,-1,1,1,1,1,1]"
```

## Real Arm Dry Run

This connects and reads the arm but will not call `move_j`:

```bash
ros2 launch neroarm_control neroarm.launch.py \
  mode:=real dual:=false side:=left left_can_interface:=can1 execute_motion:=false
```

Send the same command:

```bash
ros2 run neroarm_control neroarm_command --ros-args \
  -p target_joints_deg:="[0,90,0,10,0,0,0]"
```

Dry-run both real arms with the dance program:

```bash
ros2 launch neroarm_control neroarm.launch.py \
  mode:=real dual:=true dance:=true \
  left_can_interface:=can1 right_can_interface:=can0 execute_motion:=false
```

## Real Arm Motion

Only after RViz and dry-run are correct:

```bash
ros2 launch neroarm_control neroarm.launch.py \
  mode:=real dual:=false side:=left left_can_interface:=can1 \
  execute_motion:=true max_command_delta:=0.10
```

The driver clamps every command to Nero physical limits. Large jumps are stepped
toward the target with `max_command_delta`.

When you press `Ctrl+C`, each connected real arm moves to logical home
`[0,90,0,0,0,0,0]` before disable/disconnect. Disable that behavior with
`home_on_shutdown:=false`, or tune it with `shutdown_home_timeout:=4.0`.

Run the real dual-arm dance after dry-run is correct:

```bash
ros2 launch neroarm_control neroarm.launch.py \
  mode:=real dual:=true dance:=true \
  left_can_interface:=can1 right_can_interface:=can0 \
  dance_group:=1 execute_motion:=true max_command_delta:=0.10
```

Run wotagei on the real arms:

```bash
ros2 launch neroarm_control neroarm.launch.py \
  mode:=real dual:=true dance:=true \
  left_can_interface:=can1 right_can_interface:=can0 \
  dance_group:=2 execute_motion:=true max_command_delta:=0.10
```

Run the low `j2 < 0` group on the real arms:

```bash
ros2 launch neroarm_control neroarm.launch.py \
  mode:=real dual:=true dance:=true \
  left_can_interface:=can1 right_can_interface:=can0 \
  dance_group:=4 execute_motion:=true max_command_delta:=0.10
```
