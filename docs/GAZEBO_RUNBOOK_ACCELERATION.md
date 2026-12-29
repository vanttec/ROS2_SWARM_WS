# Gazebo Runbook (acceleration) — four-drone rehearsal

> [!IMPORTANT]
> **Acceleration interface, `formation_controller` branch only.** Controllers publish
> `/droneN/cmd_accel` and every drone runs **`GUID_OPTIONS` 48**. For velocity, and on `main`, use
> [`GAZEBO_RUNBOOK_VELOCITY.md`](GAZEBO_RUNBOOK_VELOCITY.md). The topics for an external
> controller, and how to build and run Noe's Basalt controller, are at the end:
> [Interface for an external controller](#interface-for-an-external-controller-acceleration).

Same simulation as the velocity runbook; only the formation's interface changes. One-time setup,
the terminal layout, troubleshooting for Gazebo, SITL and MAVROS, and shutdown are there and are
not repeated here. Field procedure: [FIELD_RUNBOOK_ACCELERATION.md](FIELD_RUNBOOK_ACCELERATION.md).

---

## What changes from velocity

| | Velocity | **Acceleration** |
| --- | --- | --- |
| `interface:` in [`formation.yaml`](../src/swarm_formation/config/formation.yaml) | `velocity` | **`acceleration`** (this branch's default) |
| Drones' `GUID_OPTIONS` | 0 (ArduCopter's default) | **48**, set before arming (Step 5) |
| Controllers publish | `/droneN/cmd_vel` | `/droneN/cmd_accel` |
| Bridge | `ros2 launch swarm_formation bridge.launch.py` | the same command |
| When commands stop, the bridge | sends zero velocity | holds the position the drone had |
| `first_flight`, `teleop_velocity`, `sequence_player` | yes | **no**: they are velocity. Rehearse them in the velocity runbook, at 0 |

**Why 48.** With 0, ArduCopter integrates every acceleration into a velocity and a position of its
own and keeps correcting towards them, on top of the controller: measured open-loop, a 1 m/s²
pulse overshoots its velocity by ~35 % and sinks back. Bits 4 and 5 (16 + 32) turn that off in xy,
so the drone does what it is asked. Bit 5 also makes ArduCopter **ignore velocity targets** in xy,
which is why velocity needs 0. Details: [README](../README.md#plugging-in-a-controller) and
[`swarm_formation/README.md`](../src/swarm_formation/README.md#acceleration-interface-a-cascade).

The bridge reads each drone's `GUID_OPTIONS` every 2 s and **ignores the commands of a drone that
does not match the interface**, so a forgotten Step 5 cannot fly the wrong way. It never changes
the parameter itself.

To fly velocity on this branch instead, set `interface: velocity` in `formation.yaml` and follow
the velocity runbook.

---

## Procedure

### Steps 1–4 — Gazebo, SITL, MAVROS, shared frame

Exactly the velocity runbook's [Steps 1–4](GAZEBO_RUNBOOK_VELOCITY.md#procedure); details, expected
output and fixes are there. One terminal each, from the workspace root, sourced:

```bash
./tools/sim_gazebo.sh                         # G: wait for "FDM ports bound: 9002 9012 9022 9032"
```

```bash
X500_PARAMS="$(realpath -e src/swarm_bringup/config/x500_v2.parm)" && \
cd "${ARDUPILOT_DIR:-../ardupilot}" && \
./Tools/autotest/sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON \
    --count 4 --auto-sysid -L CMAC --no-mavproxy \
    --add-param-file="$X500_PARAMS"           # S
```

```bash
ros2 launch swarm_bringup mavros_sitl_x4.launch.py      # T1: four "Got HEARTBEAT, connected"
```

```bash
ros2 run swarm_nodes odom_relay --ros-args -p namespaces:="['drone1','drone2','drone3','drone4']"   # T3
```

**Go / no-go:** four MAVROS connected, and `/droneN/odom` reads east ≈ 0, 3, 6, 9 m with
`frame_id: swarm_origin`.

### Step 5 — `GUID_OPTIONS` 48, before arming

**T9**, once MAVROS is connected:

```bash
for i in 1 2 3 4; do ros2 param set /drone$i/mavros/param GUID_OPTIONS 48; done
for i in 1 2 3 4; do ros2 param get /drone$i/mavros/param GUID_OPTIONS; done
```

**Go / no-go:** four `Integer value is: 48`. It is stored in each SITL's EEPROM, so it survives
restarts until Step 9 sets it back.

### Step 6 — command bridge

**T4:**

```bash
ros2 launch swarm_formation bridge.launch.py
```

```
[INFO] [command_bridge]: bridging 4 drones at 20 Hz, acceleration interface | limits 1.5 m/s xy,
0.5 m/s z, 0.5 rad/s yaw, 1.5 m/s^2 xy, 0.5 m/s^2 z | expects GUID_OPTIONS 48 | position hold
after 0.5s, then hold in GUIDED (ArduPilot's GUID_TIMEOUT is the backstop)
[INFO] [command_bridge]: drone1: GUID_OPTIONS 48 as expected          (then drone2, 3, 4)
```

**Go / no-go:** four lines `GUID_OPTIONS 48 as expected`. A line ending in `IGNORED` names a drone
that Step 5 missed: set it, and the bridge picks it up within 2 s, no restart. No lines at all
means MAVROS is still pulling parameters; the bridge keeps asking every 2 s.

### Step 7 — the formation

In the **Formation** terminal:

```bash
ros2 launch swarm_formation formation.launch.py use_sim_time:=true record:=false
```

Then the panel, exactly as with velocity ([Step 6 there](GAZEBO_RUNBOOK_VELOCITY.md#step-6--launch-the-experiment-and-take-off)):
**ALL → GUIDED**, **ALL → ARM**, **ALL → TAKEOFF**, wait for 3 m, **RESET LEADER to swarm**,
**ALL → CTRL ON**.

**Go / no-go:** four controllers **ON**, and each column's position error settles to a few
centimetres while hovering.

### Step 8 — follow the recorded mochila (optional)

As the velocity runbook's [Step 7](GAZEBO_RUNBOOK_VELOCITY.md#step-7--follow-the-recorded-mochila):

```bash
bag=rosbags/rosbag_11_nov_2026_mochilartk_3
ros2 bag play "$bag" --topics /mochila_rtk/odom
```

Then **FOLLOW MOCHILA** in the panel; select **MANUAL** before playback ends.

### Step 9 — land, and set the drones back to 0

**LAND ALL** in the panel, and wait for all four to disarm. Then, in **T9**:

```bash
for i in 1 2 3 4; do ros2 param set /drone$i/mavros/param GUID_OPTIONS 0; done
```

> [!WARNING]
> `main`'s bridge does not check `GUID_OPTIONS`. Drones left at 48 ignore its velocity commands in
> xy, including its zero-velocity stop. **Always do Step 9** before velocity or `main`.

Then stop everything as in the velocity runbook's [Shutting down](GAZEBO_RUNBOOK_VELOCITY.md#shutting-down).

---

## Noe's Basalt controller in SITL

His `control_node` flies the same drones through `basalt_adapter`, without changing his code.
How it plugs in, and how to build it: [below](#noes-basalt-controller-through-basalt_adapter).

1. Build his workspace ([Building Basalt](#building-basalt)) and source it in the **Formation**
   terminal.
2. Steps 1–5 as above (48 on every drone).
3. **T4**, the bridge with his limits (1.0 m/s, 3.6 m/s² xy, 1.1 m/s² z):

   ```bash
   ros2 launch swarm_formation bridge.launch.py basalt:=true
   ```

4. **Formation**, instead of `formation.launch.py` (add `basalt_package:=<name>` if his
   `control_node` comes from another package):

   ```bash
   ros2 launch swarm_formation basalt.launch.py use_sim_time:=true
   ```

   The panel is the same; **CTRL ON** enables the adapters.
5. Step 9 when done.

---

## Troubleshooting (acceleration only)

For Gazebo, SITL and MAVROS problems see the [velocity runbook](GAZEBO_RUNBOOK_VELOCITY.md#troubleshooting).

| Symptom | Cause | Fix |
| --- | --- | --- |
| Bridge: `GUID_OPTIONS is 0, expected 48 ... IGNORED` | Step 5 missed for that drone | Step 5; picked up within 2 s |
| Bridge: `GUID_OPTIONS is 48, expected 0 ... IGNORED` | `interface: velocity` in the yaml, drones still at 48 | Step 9, or set the yaml back to `acceleration` and rebuild |
| Controllers ON, errors shown, drones do not move | bridge started with `ros2 run`, so on the default velocity interface | stop it and use Step 6 |
| No `as expected` lines at all | MAVROS not up yet, or still pulling parameters | wait; the bridge keeps asking every 2 s |
| `package 'basalt_sim' not found` | his workspace is not sourced in that terminal | `source ~/basalt_ws/install/setup.bash`, then this workspace |
| Basalt: `enable refused: no fresh control_force (is Basalt control_node running?)` | `control_node` died or never started | read the launch output for `basalt_control`; check `ros2 topic hz /drone1/basalt/control_force` |
| Basalt drones hover ~0.2 m off their targets | his sliding mode's boundary layer (μ = 0.75 in `control.cpp`) | expected, not the interface |

---

## Status of these tests

Measured in SITL, ArduCopter 4.7.2, four X500 V2, on the same scripted flight (leader at
0.3 m/s, a yaw at 0.1 rad/s, line → square, triangle), three runs per interface:

| | Acceleration (48) | Velocity (0) |
| --- | --- | --- |
| max position error, normal manoeuvres | 0.08–0.10 m | 0.15–0.27 m |
| error at the end of each phase | ≤ 0.01 m | 0.01–0.07 m |
| rebounds | none | none |
| body-rate peaks, normal manoeuvres | 0.26–0.29 rad/s | 0.11–0.14 rad/s |
| body-rate peaks, triangle change | 0.41 rad/s | 0.68 rad/s |

Acceleration tracks tighter, and starts a little harder (0.51 m/s at the leader's start for a
0.30 m/s target, against 0.45 with velocity).

Basalt in SITL: max error 0.21–0.49 m, ~0.2 m hovering, at most 3.0 m/s² commanded; all four
stayed enabled and landed. Killing drone1's `control_node` in flight: the adapter stopped it and
the bridge held it after 0.33 m. Neither interface nor Basalt has been flown on real aircraft yet.

---

## Interface for an external controller (acceleration)

What a controller of your own needs to fly these drones on acceleration, in place of
`formation_controller`. Steps 1–6 stay as they are, and `formation.launch.py` still gives the
leader, the targets and the panel. Leave our controllers **CTRL OFF**: disabled, they publish no
commands, so yours is the only one. Noe's Basalt controller is plugged in exactly this way, through
an adapter: [below](#noes-basalt-controller-through-basalt_adapter).

**Inputs, published by the stack:**

| Topic | Type | QoS | Contents |
| --- | --- | --- | --- |
| `/droneN/odom` | `nav_msgs/Odometry` | best effort | Pose in `swarm_origin`, world ENU (x east, y north, z up), metres. Twist in the **body** frame (`child_frame_id: droneN/base_link`). 25 Hz |
| `/droneN/mavros/local_position/velocity_local` | `geometry_msgs/TwistStamped` | best effort | Measured velocity in world ENU, m/s. The same velocity the bridge's speed limit uses |
| `/droneN/formation_target` | `nav_msgs/Odometry` | best effort | Where drone N should be: pose and twist in `swarm_origin`, world ENU. 20 Hz, only after **RESET LEADER** |
| `/formation/leader` | `nav_msgs/Odometry` | reliable | The virtual leader itself, same frames as the targets |
| `/droneN/mavros/state` | `mavros_msgs/State` | best effort | `mode` and `armed` |

A best-effort topic is only heard by a best-effort subscription (`rclcpp::SensorDataQoS()`,
`qos_profile_sensor_data` in Python); a default reliable one receives nothing.

**Output, published by the controller:**

| Topic | Type | QoS | Contents |
| --- | --- | --- | --- |
| `/droneN/cmd_accel` | `geometry_msgs/Accel` | reliable (the default) | `linear`: acceleration in world ENU, m/s², **without gravity** (all zeros = no change of velocity). `angular.z`: **yaw rate**, rad/s, counter-clockwise positive, not an angular acceleration (ArduCopter takes only a yaw or a yaw rate). The other fields are ignored |

**What ArduCopter and the bridge do with it:**

- **Every drone must run `GUID_OPTIONS` 48.** The bridge ignores a drone that does not. With 48,
  ArduCopter applies the acceleration in xy as asked, p̈ = a, with no position or velocity loop of
  its own; it only limits the jerk (`PSC_NE_JERK`, 5 m/s³). z keeps ArduCopter's own loop, because
  there is no option for z.
- Clamps it: ‖a_xy‖ to 1.5 m/s² (3.6 with `basalt:=true`), |a_z| to 0.5 m/s² (1.1), yaw rate to
  0.5 rad/s. A NaN or inf is dropped.
- Limits the speed, which nothing in ArduCopter does any more: it drops the part of the
  acceleration that would push the drone past 1.5 m/s in xy (1.0 with `basalt:=true`) or 0.5 m/s
  in z. A large acceleration can overshoot that a little before the limit bites (1.30 m/s against
  1.0 measured with Basalt).
- **Zero acceleration does not stop a drone**: it keeps its velocity. So when the command is older
  than 0.5 s, or the measured velocity is, the bridge sends a position target where the drone was
  at that moment: it brakes and holds there, in GUIDED. If MAVROS is gone too, ArduCopter's
  `GUID_TIMEOUT` brakes it after 3 s.

**What the controller must do:**

- Close its own velocity and position loops. With 48 nothing else does, and braking is the
  controller's job.
- Publish only while its drone is **GUIDED and armed**, after takeoff. Mode, arming and takeoff
  come from the panel or `first_flight`, never from the controller.
- Publish at 10 Hz or more (ours run at 20 Hz), so the 0.5 s watchdog never trips in flight.
- Keep its targets inside the fence, (−15, −15, 1) to (25, 15, 10) m in `swarm_origin`
  (`fence_min` / `fence_max` in `formation.yaml`). Our controllers clamp to it; the bridge does not.
- Rotate the odometry twist by the pose's orientation if it needs the velocity in world ENU, or use
  `velocity_local`.

### Noe's Basalt controller through `basalt_adapter`

His `control_node` ([Basalt](https://github.com/Noe-Sanchez/Basalt), `basalt_sim/src/control.cpp`)
runs **unmodified**. `basalt.launch.py` starts, per drone, one `control_node` and one
`basalt_adapter`. The adapter is the external controller above, acting for him:

```
/droneN/odom              ─┐                     ┌─> /droneN/basalt/odom      ─┐
/droneN/formation_target  ─┴─> basalt_adapter ───┴─> /droneN/basalt/reference ─┴─> control_node
                                    │                                               │
/droneN/cmd_accel  <─ a = (−Fx, −Fy, Fz)/m <───── /droneN/basalt/control_force <────┘
      │
      └─> command_bridge ─> ArduCopter (GUID_OPTIONS 48)
```

His topics are absolute, so each copy is remapped into its drone's namespace:

| In `control.cpp` | On our drones | Type | Who |
| --- | --- | --- | --- |
| `/model/x500_1/odometry` (in) | `/droneN/basalt/odom` | `nav_msgs/Odometry` | the adapter: our `/droneN/odom` unchanged, republished reliable |
| `/control_1/reference/pose` (in) | `/droneN/basalt/reference` | `nav_msgs/Odometry` | the adapter: our `/droneN/formation_target` unchanged, republished reliable |
| `/control_1/control_force` (out) | `/droneN/basalt/control_force` | `geometry_msgs/Wrench` | read by the adapter, sent as acceleration |
| `/x500_1/command/motor_speed` (out) | `/droneN/basalt/motor_speed` | `actuator_msgs/Actuators` | ignored: ArduCopter flies attitude and motors |
| `/control_1/{error, sigma, K_values, feedforward, gains, gains2, gains3, kill_switch, feed_toggle}` | `/droneN/basalt/...` | his own | untouched, for his plots and tuning |

The `tf_namespace` parameter is set to `droneN_basalt`, so the four copies' TF frames do not clash.

**What his code can count on, and what we assume about it:**

- `basalt/odom` keeps Gazebo's conventions: pose in the world frame, twist in the body frame.
  `basalt/reference` has its twist in the world frame. Both reliable, as he subscribes.
- `control_force` is read as **a = (−F_x, −F_y, F_z) / m**, with m = 2.0 kg and gravity already
  removed from F_z. The xy minus is his attitude convention: for a target 1 m east he reports
  F_x = −2.5 N and tilts towards +x (checked offline and in flight).
- His motor speeds and attitude loop are not used. Yaw goes as a rate towards the target's yaw,
  as in `formation_controller` (gain 0.8 /s, at most 0.5 rad/s).
- His node streams all the time, and aims for z = 2 m before its first reference. The adapter
  forwards nothing until **CTRL ON** in the panel, and only in GUIDED, armed, above 1.5 m, within
  2 m of the target, with odometry, target and force all fresher than 0.5 s. It disables on a mode
  change or a pose jump over 1 m, and sends one stop if any of them goes stale.
- The bridge's limits for him (`basalt.yaml`) sit just above his saturation, 2.5 m/s² per axis in
  xy (3.5 on a diagonal) and 1.0 in z, so it never trims what his sliding mode asks for. The leader
  is slowed to 0.3 m/s and 0.1 rad/s so the targets stay under the bridge's 1.0 m/s.

**If he changes his code**, this is what follows on our side:

| He changes | Change here |
| --- | --- |
| the mass `m` in `control.cpp` | `mass` in [`basalt.yaml`](../src/swarm_formation/config/basalt.yaml) |
| his saturation | `max_xy_accel` / `max_z_accel` in `basalt.yaml`, just above it |
| a topic name | the remaps in [`basalt.launch.py`](../src/swarm_formation/launch/basalt.launch.py) |
| the sign or frame of `control_force` | `on_force` in [`basalt_adapter.py`](../src/swarm_formation/swarm_formation/basalt_adapter.py) |
| the package name | `basalt_package:=<name>` on `basalt.launch.py` |

### Building Basalt

In its own workspace, next to this one. His `basalt_sim` package also builds other nodes that
need `crazyflie_interfaces`; `control_node` itself needs only what this stack already has.

```bash
sudo apt install ros-humble-crazyflie-interfaces
mkdir -p ~/basalt_ws/src && cd ~/basalt_ws/src
git clone -b dev https://github.com/Noe-Sanchez/Basalt.git
cd ~/basalt_ws && source /opt/ros/humble/setup.bash
colcon build --packages-select basalt_sim
```

The version we flew in SITL is commit `1202074` on `dev`
(`git -C ~/basalt_ws/src/Basalt checkout 1202074` to get exactly that one). We flew it with
`control.cpp` built on its own. The full `basalt_sim` build above has not been tried on our
machines yet.

In the terminal that will run `basalt.launch.py`, source both workspaces:

```bash
source ~/basalt_ws/install/setup.bash
source install/setup.bash                 # this workspace, from its root
ros2 pkg executables basalt_sim           # must list: basalt_sim control_node
```
