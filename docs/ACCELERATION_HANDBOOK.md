# Acceleration interface handbook

> [!IMPORTANT]
> **This applies only to the `formation_controller` branch.** `main` is velocity only, and its
> runbooks work as written there. On this branch the formation runs on **acceleration by default**,
> which needs the extra steps **A**, **B** and **D** below on top of the
> [Gazebo runbook](GAZEBO_RUNBOOK.md) or the [field runbook](FIELD_RUNBOOK.md).

## Velocity or acceleration: what changes

| | **Velocity** | **Acceleration** |
| --- | --- | --- |
| Where it lives | `main` (the known-good fallback) and this branch | this branch only |
| `interface:` in `formation.yaml` | `velocity` | `acceleration` (this branch's default) |
| Drones' `GUID_OPTIONS` | **0** (ArduCopter's default) | **48**, set before arming (step A) |
| Controllers publish | `/droneN/cmd_vel` | `/droneN/cmd_accel` |
| Bridge (step B) | `ros2 launch swarm_formation bridge.launch.py` | the same command |
| When commands stop, the bridge | sends zero velocity | holds the position the drone had |

Why 48: with 0, ArduCopter integrates every acceleration into a velocity and a position of its own
and keeps correcting towards them, on top of the controller (measured: a 1 m/s² pulse overshoots by
~35 % and sinks back). Bits 4 and 5 turn that off, so the drone does what it is asked. Bit 5 also
makes ArduCopter **ignore velocity targets**, which is why velocity needs 0. Details:
[top-level README](../README.md#plugging-in-a-controller) and
[`swarm_formation/README.md`](../src/swarm_formation/README.md#acceleration-interface-a-cascade).

The bridge reads each drone's `GUID_OPTIONS` every 2 s and **ignores the commands of any drone that
does not match the interface**, so a forgotten step A cannot fly the wrong way. It never changes
the parameter itself.

## Choosing the interface

One line in [`src/swarm_formation/config/formation.yaml`](../src/swarm_formation/config/formation.yaml):

```yaml
    interface: acceleration      # or: velocity
```

The launches read the installed copy, so rebuild after editing it:

```bash
colcon build --packages-select swarm_formation
```

The controllers and the bridge both read that line; nothing else needs changing.

## SITL (Gazebo)

Follow the [Gazebo runbook](GAZEBO_RUNBOOK.md). **Steps 1 to 4 are unchanged** (Gazebo, SITL,
MAVROS, `odom_relay`).

**A — set `GUID_OPTIONS` before arming** (after MAVROS is connected, any terminal):

```bash
for i in 1 2 3 4; do ros2 param set /drone$i/mavros/param GUID_OPTIONS 48; done
```

It is stored in each SITL's EEPROM, so it survives restarts until you set it back (step D).

**B — bridge (Step 5, T4):**

```bash
ros2 launch swarm_formation bridge.launch.py
```

Go / no-go: four lines `droneN: GUID_OPTIONS 48 as expected`. A line ending in `IGNORED` names a
drone that step A missed; set it and the bridge picks it up within 2 s, no restart.

**C — the formation (Step 6), as in the runbook:**

```bash
ros2 launch swarm_formation formation.launch.py use_sim_time:=true
```

GUIDED → ARM → TAKEOFF → RESET LEADER → CTRL ON in the panel, exactly as with velocity.

**D — when you are done**, if the next session is velocity or `main`:

```bash
for i in 1 2 3 4; do ros2 param set /drone$i/mavros/param GUID_OPTIONS 0; done
```

> [!WARNING]
> `main`'s bridge does not check `GUID_OPTIONS`. Drones left at 48 ignore its velocity commands in
> xy, including its zero-velocity stop. Always do step D before switching back to `main`.

## Field

Same as [Stage 6 of the field runbook](FIELD_RUNBOOK.md), with:

- **A** before arming, over the same link MAVROS uses. Check every drone took it:
  `ros2 param get /droneN/mavros/param GUID_OPTIONS`.
- **B** in T4 instead of the plain bridge.
- **D** at the end of the day, so the aircraft come back to velocity-ready.

**Not flown outdoors yet.** Enable one drone first and watch it hold its target before enabling
the rest.

## Noe's Basalt controller

His `control_node` flies on this interface through `basalt_adapter`, without changing his code
([how it works](../src/swarm_formation/README.md#basalt-noe-sanchezs-controller-on-our-drones)).

1. Build `control_node` in its own workspace and source it. His whole `basalt_sim` package needs
   `crazyflie_interfaces`, GLFW and MuJoCo; a package that builds only `control.cpp` needs nothing
   beyond this machine (pass its name as `basalt_package:=`).
2. **A** as above (48).
3. **B** with his limits: `ros2 launch swarm_formation bridge.launch.py basalt:=true`
4. `ros2 launch swarm_formation basalt.launch.py use_sim_time:=true` (drop `use_sim_time` in the
   field). The panel's CTRL ON enables the adapters.
5. **D** when done.

## Troubleshooting

| Symptom | Cause | Fix |
| --- | --- | --- |
| Bridge: `GUID_OPTIONS is 0, expected 48 ... IGNORED` | step A missed for that drone | step A; picked up within 2 s |
| Bridge: `GUID_OPTIONS is 48, expected 0 ... IGNORED` | velocity selected, drones still at 48 | step D |
| Controllers ON, errors shown, drones do not move | bridge started without `bridge.launch.py`, so on the default velocity interface | stop it and use step B |
| No `as expected` lines at all | MAVROS not up yet, or still pulling parameters | wait; the bridge keeps asking every 2 s |
