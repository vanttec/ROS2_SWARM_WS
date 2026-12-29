# Field Runbook (acceleration) — SWARM outdoor test

> [!IMPORTANT]
> **Acceleration interface, `formation_controller` branch only.** Controllers publish
> `/droneN/cmd_accel` and every drone runs **`GUID_OPTIONS` 48** for the formation. For velocity,
> and on `main`, use [`FIELD_RUNBOOK_VELOCITY.md`](FIELD_RUNBOOK_VELOCITY.md). The topics for an
> external controller, and how to build and run Noe's Basalt controller, are at the end:
> [Interface for an external controller](#interface-for-an-external-controller-acceleration).

> [!WARNING]
> **Not flown outdoors yet.** The acceleration interface and Basalt are verified only in SITL
> (ArduCopter 4.7.2, four X500 V2). Rehearse the whole sortie in the
> [Gazebo acceleration runbook](GAZEBO_RUNBOOK_ACCELERATION.md) first, and on the first sortie
> enable **one** drone before the others.

This runbook is the velocity field runbook plus what acceleration changes. Bring-up, RTK, the
shared frame, the first flights and **[Emergencies](FIELD_RUNBOOK_VELOCITY.md#emergencies)** are
there and are not repeated here: read Emergencies before the first flight of the day, as always.

---

## What changes from velocity

| | Velocity | **Acceleration** |
| --- | --- | --- |
| `interface:` in [`formation.yaml`](../src/swarm_formation/config/formation.yaml) | `velocity` | **`acceleration`** (this branch's default) |
| Drones' `GUID_OPTIONS` | 0 (ArduCopter's default) | **48**, for Stage 6 only, set on the ground |
| Controllers publish | `/droneN/cmd_vel` | `/droneN/cmd_accel` |
| Bridge in Stage 6 | `ros2 launch swarm_formation bridge.launch.py` | the same command |
| When commands stop, the bridge | sends zero velocity | holds the position the drone had |
| Stages 0–5 (`first_flight`, teleop, `sequence_player`) | at 0 | **also at 0**: they are velocity |

**Why 48.** With 0, ArduCopter integrates every acceleration into a velocity and a position of its
own and keeps correcting towards them, on top of the controller (measured: a 1 m/s² pulse
overshoots by ~35 % and sinks back). Bits 4 and 5 (16 + 32) turn that off in xy, so the drone does
what it is asked. Bit 5 also makes ArduCopter **ignore velocity targets** in xy, so a drone at 48
does not answer teleop or the velocity bridge. That is why the day starts and ends at 0.

The bridge reads each drone's `GUID_OPTIONS` every 2 s and **ignores the commands of a drone that
does not match its interface**. It never changes the parameter itself.

---

## Before you leave the lab

- [ ] The same sortie flown in the [Gazebo acceleration runbook](GAZEBO_RUNBOOK_ACCELERATION.md).
- [ ] `interface: acceleration` in `formation.yaml` (the branch default), and the workspace built.
- [ ] For Basalt: his workspace built and checked on the ground-station laptop
      ([Building Basalt](#building-basalt)). Clone and build it before leaving; the field may
      have no internet.
- [ ] Everything in the velocity runbook's [Before you leave the lab](FIELD_RUNBOOK_VELOCITY.md#before-you-leave-the-lab).

---

# Stages 0–5 — as in the velocity runbook, at `GUID_OPTIONS` 0

Do [Stages 0 to 5](FIELD_RUNBOOK_VELOCITY.md#stage-0--ground-station-and-links) exactly as
written, with the plain `command_bridge` in T4. They fly `first_flight`, teleop and
`sequence_player`, which are velocity, so every drone must be at 0. If an earlier session left one
at 48, the bridge says so at Stage 1's clamp check (`... IGNORED`); set it back before going on:

```bash
for i in 1 2 3 4; do ros2 param set /drone$i/mavros/param GUID_OPTIONS 0; done
```

---

# Stage 6 — Leader/follower formations on acceleration

## 6a. Switch to acceleration, on the ground

After the Stage 5 landing, with all four **landed and disarmed**:

1. **T9**, set every drone to 48 and read it back, over the same link MAVROS uses:

   ```bash
   for i in 1 2 3 4; do ros2 param set /drone$i/mavros/param GUID_OPTIONS 48; done
   for i in 1 2 3 4; do ros2 param get /drone$i/mavros/param GUID_OPTIONS; done
   ```

   **Go / no-go:** four `Integer value is: 48`. It is stored in each flight controller's EEPROM,
   so it survives a battery swap until 6d sets it back.

2. **T4**, Ctrl-C the plain bridge and start it on `formation.yaml`:

   ```bash
   ros2 launch swarm_formation bridge.launch.py
   ```

   ```
   [INFO] [command_bridge]: bridging 4 drones at 20 Hz, acceleration interface | limits 1.5 m/s xy,
   0.5 m/s z, 0.5 rad/s yaw, 1.5 m/s^2 xy, 0.5 m/s^2 z | expects GUID_OPTIONS 48 | position hold
   after 0.5s, then hold in GUIDED (ArduPilot's GUID_TIMEOUT is the backstop)
   [INFO] [command_bridge]: drone1: GUID_OPTIONS 48 as expected          (then drone2, 3, 4)
   ```

   **Go / no-go:** four lines `GUID_OPTIONS 48 as expected`. A line ending in `IGNORED` names a
   drone that step 1 missed: set it, and the bridge picks it up within 2 s.

## 6b. Fly the formation

Exactly the velocity runbook's [Stage 6](FIELD_RUNBOOK_VELOCITY.md#stage-6--leaderfollower-formations):
the leader source (live mochila or recorded trajectory) and
[Start the formation and acquire the leader](FIELD_RUNBOOK_VELOCITY.md#start-the-formation-and-acquire-the-leader),
with T4 already running from 6a. Skip that Stage 6's own bridge and `interface` steps. One
difference on the **first acceleration sortie**:

- After **RESET LEADER to swarm**, press **CTRL ON in one drone's column only**. Watch it hold its
  target and its error settle. Only then **ALL → CTRL ON**.

## 6c. What is different when something goes wrong

| Event | Velocity | **Acceleration** |
| --- | --- | --- |
| A controller stops, goes stale, or CTRL OFF | zero velocity: the drone stops and holds | the controller brakes once, then the bridge sends the **position the drone had**: it stops there and holds, in GUIDED |
| The bridge dies | `GUID_TIMEOUT` holds it after 3 s | the same |
| Safety pilot takes the sticks, LAND, disarm | [Emergencies](FIELD_RUNBOOK_VELOCITY.md#emergencies) | **the same**: mode changes and RC override do not depend on the interface |

A drone at 48 has no velocity loop of ArduCopter's own in GUIDED xy: only our controller and the
bridge's position hold stop it. Any other flight mode (LOITER, ALT_HOLD, LAND, RTL) flies normally
at 48.

## 6d. End of the day — back to 0

**LAND ALL**, confirm all four landed and disarmed, then:

```bash
for i in 1 2 3 4; do ros2 param set /drone$i/mavros/param GUID_OPTIONS 0; done
for i in 1 2 3 4; do ros2 param get /drone$i/mavros/param GUID_OPTIONS; done
```

> [!WARNING]
> `main`'s bridge does not check `GUID_OPTIONS`. Drones left at 48 ignore its velocity commands in
> xy, including its zero-velocity stop. **Always do 6d** before the aircraft fly velocity or `main`.

---

# Noe's Basalt controller in the field

Not flown on real aircraft yet: treat its first sortie as a test, one drone first. How it plugs in:
[below](#noes-basalt-controller-through-basalt_adapter).

1. His workspace already built on the laptop ([Building Basalt](#building-basalt)), sourced in **F**.
2. Stages 0–5 as above, then **6a** with his limits (1.0 m/s, 3.6 m/s² xy, 1.1 m/s² z) in T4:

   ```bash
   ros2 launch swarm_formation bridge.launch.py basalt:=true
   ```

3. In **F**, instead of `formation.launch.py`:

   ```bash
   ros2 launch swarm_formation basalt.launch.py
   ```

   The panel is the same; **CTRL ON** enables the adapters. One drone first.
4. The leader is capped at **0.3 m/s and 0.1 rad/s** here (`basalt.yaml`), slower than walking:
   walk the mochila slowly, or use a recorded trajectory.
5. **6d** at the end of the day.

---

# Troubleshooting (acceleration only)

Everything else: the velocity runbook's [Troubleshooting](FIELD_RUNBOOK_VELOCITY.md#troubleshooting).

| Symptom | Cause | Fix |
| --- | --- | --- |
| Bridge: `GUID_OPTIONS is 0, expected 48 ... IGNORED` | 6a step 1 missed for that drone | set it; picked up within 2 s |
| Bridge: `GUID_OPTIONS is 48, expected 0 ... IGNORED` in Stages 0–5 | left at 48 by an earlier session | set it to 0 (Stages 0–5 above) |
| Teleop moves a drone only up and down | that drone is at 48, under `main`'s bridge, which does not check | set it to 0 |
| Controllers ON, errors shown, drones do not move | T4 still the plain bridge, on the velocity interface | 6a step 2 |
| No `as expected` lines at all | MAVROS not up yet, or still pulling parameters | wait; the bridge keeps asking every 2 s |
| `ros2 param set` times out | link busy or the drone not connected | check T1; retry, then read it back with `ros2 param get` |
| `package 'basalt_sim' not found` | his workspace not sourced in **F** | `source ~/basalt_ws/install/setup.bash`, then this workspace |
| Basalt: `enable refused: no fresh control_force (is Basalt control_node running?)` | `control_node` died or never started | read **F** for `basalt_control`; `ros2 topic hz /drone1/basalt/control_force` |

---

# Interface for an external controller (acceleration)

What a controller of your own needs to fly these drones on acceleration, in place of
`formation_controller`. Stages 0–6a stay as they are, and `formation.launch.py` still gives the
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

## Noe's Basalt controller through `basalt_adapter`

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

## Building Basalt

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
