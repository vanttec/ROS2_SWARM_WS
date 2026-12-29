# swarm_formation — virtual-leader formation experiment

Four ArduCopters hold a square, a line or a triangle around a virtual leader that you drive from
a panel. It is an experiment on top of the existing stack, and it uses exactly the interface
handed to RSCL: `/droneN/odom` in, `/droneN/cmd_vel` out, or `/droneN/cmd_accel` with
`interface: acceleration` ([below](#acceleration-interface-a-cascade)). Everything else (MAVROS,
stream rates, the shared frame, clamping and the command watchdog) is the stack's, unchanged.

```
formation_panel ──leader_cmd──> formation_leader ──formation_target──> formation_controller ×4
   (PyQt5)        (velocity)     integrates, shapes,                    u = v_d + sat(K e)
                                 checks separation                            │
                                                                     /droneN/cmd_vel
/droneN/odom (odom_relay, swarm_origin) ──────────────────────────────────>   │
                                                       command_bridge (clamp, watchdog)
                                                                              │
                                                  mavros/setpoint_velocity/cmd_vel_unstamped
```

| Node | Does |
| --- | --- |
| `formation_leader` | Integrates the leader's velocity (with speed and acceleration limits), computes each drone's target pose and velocity, morphs between shapes, rejects unsafe changes, keeps the formation inside the fence |
| `formation_controller` | One per drone (`-r __ns:=/droneN`). Position control law below. Commands only when enabled, in GUIDED, armed and above `min_altitude` |
| `formation_panel` | Leader buttons, shape selector, per-drone and ALL buttons (GUIDED, ARM, TAKEOFF, CTRL ON/OFF, LAND), LAND ALL, status |
| `gz_clock` | SITL only: Gazebo Harmonic's clock onto ROS `/clock`, for `use_sim_time` |
| `plot_errors` | `\|e\|` against time from a bag |

## The control law, and why it converges

In GUIDED, ArduCopter closes its own velocity loop, so seen from here each drone is a single
integrator, **ṗ = u**. With the error **e = p_d − p**:

```
u = v_d + v_max · tanh(K‖e‖ / v_max) · e/‖e‖        (horizontal and vertical saturated apart)
```

Take **V = ½ eᵀe**. Since ė = v_d − u:

```
V̇ = eᵀ(v_d − u) = −‖e‖ · v_max · tanh(K‖e‖ / v_max) < 0     for every e ≠ 0
```

so the error converges to zero. Near the target, tanh(x) ≈ x and V̇ ≈ −K‖e‖² = −2K·V, which is
exponential convergence at rate K. Far from it, the correction is capped at v_max, so a large error
never asks for a large speed. The saturation acts on the norm, not per axis, so the command keeps
pointing at the target.

**v_d is the feedforward.** For an integrator plant it plays the role a D term would, so there is
no D term on measured velocity. Without it the drones would trail a moving leader by v_L/K
(0.4 m at 0.3 m/s); with it, measured cruise error is about 1 cm.

**Authority.** The whole command is also clamped to v_max (and `command_bridge` clamps it
again). The proof above holds as long as **‖v_d‖ < v_max**, which leaves the feedback room to
act. v_d is the leader's speed plus ω × r, so the leader limits (0.8 m/s, 0.15 rad/s) are set
below v_max = 1.5 m/s: 0.8 + 0.15 × 4.5 m = 1.475 m/s at the ends of a 3 m line turning at full rate.
If you widen the formation or speed up the leader, keep that sum below v_max.

**Integral (optional, off).** `ki > 0` adds `ki·∫e dt`, for a steady wind or a velocity-loop
offset. Anti-windup: it integrates only while the output is not saturated, and its contribution
is capped at `i_max`. In still air with the feedforward, steady-state error is already zero.

**Yaw.** Every drone takes the leader's heading. Yaw rate = ω_L + sat(K_ψ · wrap(ψ_L − ψ)), with
the error wrapped to [−π, π] so a drone never turns the long way round. It goes out in
`angular.z`, which MAVROS sends as `yaw_rate` in SET_POSITION_TARGET_LOCAL_NED. **Verified on
ArduCopter 4.7.2 SITL**: after a 109° leader turn, all four drones' yaw matched the leader's to 0.1°.

## Acceleration interface: a cascade

`formation.yaml` sets `interface: acceleration` in its shared section, and `command_bridge` runs
on the same file (`bridge.launch.py`), so both sides always agree. The steps that differ from
velocity are in the acceleration runbooks ([Gazebo](../../docs/GAZEBO_RUNBOOK_ACCELERATION.md), [field](../../docs/FIELD_RUNBOOK_ACCELERATION.md)). Each drone is then a double
integrator, **p̈ = a**. The law above stays, as the **outer loop**: its output is no longer sent,
it is the velocity the drone should have. An **inner loop** turns the velocity error into an
acceleration:

```
v_ref = v_d + v_max · tanh(K‖e‖ / v_max) · e/‖e‖     (the law above, clamped to v_max)
a     = a_ff + k_v · (v_ref − v_g),   ‖a_xy‖ ≤ a_max_xy,  |a_z| ≤ a_max_z
```

Yaw is unchanged and still goes out as a yaw rate.

**a_ff** is the feedforward: how fast v_ref moves because the target accelerates (its velocity,
differentiated on the leader's stamps). Without it the drone only reacts once its error has grown;
with it the error during shape changes dropped from 0.24 to 0.07–0.12 m in SITL. While v_ref is
held at v_max only the part of the target's acceleration that *turns* v_ref passes: a target that
outruns the drone (a 3 m change in 1 s asks for 4.5 m/s) must not brake it with its own
deceleration while the drone is still far behind. That braking was the rebound in such changes.

**v_g depends on ArduCopter's `GUID_OPTIONS`.** Acceleration expects **48** on every drone and
velocity 0; `guided_options` in the yaml overrides that, which is only useful to fly acceleration on
drones left at 0:

- **0.** ArduCopter does not just apply the acceleration: it integrates it into a
  velocity and a position of its own and keeps correcting the drone towards them. Measured
  open-loop: a 1 m/s² pulse overshoots its velocity by ~35 % and then sinks back. Closing on the
  measured velocity v corrected the drone's lag a second time on top of ArduCopter (two jolts per
  manoeuvre, the drone reaching 1.7 m/s² on a 1.0 command). So v_g is a model of ArduCopter's own
  velocity: v_g' = a, from the measured velocity at enable. `k_g` can pull it back towards v,
  off by default because it brings part of the double correction back.
- **48** (bits 4 and 5), acceleration's default. ArduCopter keeps no velocity or position of its own in xy and applies the
  acceleration as asked: the same pulse lands on its velocity and stays there. v_g is then just v
  in xy. ArduCopter still limits the jerk (`PSC_NE_JERK`, 5 m/s³), so fast reversals arrive
  smoothed, and z keeps its own loop (there is no option for z). Bit 5 also makes ArduCopter
  **ignore velocity targets in xy**, so it is only for the acceleration interface; the bridge
  refuses the combination and checks every drone's value.

The same scripted flight (leader 0.3 m/s and 0.1 rad/s, then line → square) with both values: max
`|e|` was alike (0.09–0.22 m), but what was left 4–8 s after the leader's yaw and the shape change
was 0.10–0.17 m with 0 and 0.01–0.02 m with 48. With 0, v_g drifts from ArduCopter's own velocity
and only the position error corrects it; with 48 there is nothing to model.

**Why it still converges.** Call the inner loop's error s = v − v_ref. While a is not
saturated:

```
ṡ = a − v̇_ref = −k_v · s − v̇_ref
```

so s decays at rate k_v down to a residual of about ‖v̇_ref‖ / k_v. The outer loop now sees
ė = v_d − v = −sat(e) − s, and with the same V = ½ eᵀe:

```
V̇ = −‖e‖ · v_max · tanh(K‖e‖ / v_max) − eᵀs
```

The first term is the old, always negative one; −eᵀs is the price of the inner loop not being
perfect. V̇ is negative whenever the correction beats ‖s‖, so the error shrinks into a small ball
of radius about ‖s‖/K near the target (input-to-state stability). This is weaker than the
velocity case: the error is bounded and small, not proven to reach exactly zero, unless v̇_ref is
fed forward. Two things keep the ball small:

- **k_v well above K** (2.0 against 0.8), so s dies faster than the outer loop moves.
- **v̇_ref is small**: the leader's acceleration is limited to 0.5 m/s², which bounds ‖s‖ near
  0.25 m/s and the transient error near 0.3 m. Measured: 0.14 m (table below). With the leader at
  rest v̇_ref → 0, s → 0 and so does e.

a_ff covers the target's part of v̇_ref; the tanh term's part is still corrected by feedback.

**Stopping is different.** Zero acceleration does not stop a drone, it keeps its velocity. When
the controller disables, or its odometry or target goes stale, it sends one braking command
(−k_v·v) and then goes quiet; `command_bridge`, seeing no newer command, holds the position the
drone had then (a position target, because with `GUID_OPTIONS` 48 zero velocity would be ignored).
Repeating a zero acceleration would keep the drone coasting.

## Frames

Everything is in **`swarm_origin`**, the shared ENU frame `odom_relay` publishes `/droneN/odom`
in. It computes each drone's offset from its own EKF origin using GPS (see the top-level README),
so this package needs no per-instance offsets of its own. The controllers ignore odometry in any
other frame (for example `odom_relay` in passthrough mode).

Two consequences found in SITL:

- **Restarting `odom_relay` can move the frame.** By default it adopts drone1's *current* fix as
  the origin. Restarted with drone1 airborne 6 m away, the frame jumped 6.7 m, and before the fix
  below the controllers carried the whole swarm 6.7 m with it. Now a pose jump larger than
  `max_pose_jump` (1 m; a drone cannot move that far between two messages) **disables the
  controller** and asks for a leader reset. Better still, **pin the origin** so a restart
  reproduces the same frame (in the field, the RTK base's surveyed position):
  ```bash
  ros2 run swarm_nodes odom_relay --ros-args -p origin_lat:=<lat> -p origin_lon:=<lon> -p origin_alt:=<alt>
  ```
- **`min_altitude` is z in `swarm_origin`**, which is ground level only if the origin was taken
  on the ground (or pinned there). Start `odom_relay` before takeoff.

## Formations

The leader frame is x forward, y left. **`spacing` s is the closest-neighbour distance in every
shape**, so `min_separation` means the same thing for all of them:

| Shape | Offsets d₁…d₄ |
| --- | --- |
| line | abreast across the heading: y = +1.5s, +0.5s, −0.5s, −1.5s |
| square | side s: front-left, back-left, back-right, front-right |
| triangle | four drones, three corners, so **the fourth sits on the centroid**. Corners at distance s from it (side √3·s) keep the closest pair at s. Two corners forward, one behind |

Targets: **p_i = p_L + R(ψ_L)d_i** and **v_i = v_L + ω_L × (R(ψ_L)d_i) + R(ψ_L)ḋ_i**. The last term
is only non-zero during a shape change, and keeps the feedforward exact then.

**Transitions** interpolate each d_i along a straight line with smoothstep (3u² − 2u³) over
`transition_time`, so they start and end with zero velocity. Because every offset moves on a
straight line over the same interval, each pair's separation is linear in the interpolation
variable and **its minimum is computed exactly**. A change whose shape or path would come closer
than `min_separation` is **rejected** with the reason, and nothing changes. The slot order was
chosen so that every pair of shapes morphs with at least 0.707·s clearance (2.12 m at s = 3 m).

The leader stops one formation radius short of the fence, so the whole formation stays inside it
and no two targets get clamped onto the same wall point. The controller enforces the fence too,
as a backstop.

## ArduPilot specifics, and where each is handled

| Requirement | Where |
| --- | --- |
| One SYSID and one MAVROS per vehicle | Already in `swarm_bringup`: SITL `--auto-sysid` (1–4) on TCP 5760–5790, field sysids 19/17/32/31 over each ESP8266 |
| Stream rates | `stream_setup` (in the MAVROS launch) requests position at 25 Hz via `set_message_interval` |
| GUIDED → arm → takeoff service → wait → velocities | Panel buttons. The controller refuses to enable below `min_altitude`, because a velocity setpoint cancels a GUIDED takeoff in progress |
| Fixed-rate setpoints | Controller at 20 Hz while enabled; `command_bridge` keeps streaming zeros after that |
| Land with LAND, not zero z | LAND / LAND ALL buttons. Entering LAND disables the controller |

## Safety behaviour

| Situation | Response |
| --- | --- |
| Not enabled | No commands. Nothing is enabled, armed, taken off or mode-switched without a button press |
| Leaves GUIDED, or disarms | Controller disables itself; returning to GUIDED does **not** resume it |
| Odometry or target older than `stale_timeout` | Zero velocity (acceleration interface: one braking command, then the bridge's zero velocity) |
| Odometry jumps > `max_pose_jump` | Controller disables itself |
| Enable requested more than `max_enable_error` from target | Refused (leader not reset where the swarm is) |
| Leader command stream stops | Leader decelerates to rest after `cmd_timeout` |
| Reset requested with a controller active | Refused (targets would jump) |

## Running it in SITL

Follow the [Gazebo runbook](../../docs/GAZEBO_RUNBOOK_VELOCITY.md) for setup and the [formation and mochila replay procedure](../../docs/GAZEBO_RUNBOOK_VELOCITY.md#formation-and-mochila-replay) for panel operation. The launch starts the leader, one controller per drone, the panel and, with `use_sim_time:=true`, the Gazebo clock relay. Gazebo supplies the clock during bag playback.

The controllers publish acceleration by default (`interface: acceleration` in `formation.yaml`),
which needs `GUID_OPTIONS` 48 on the drones before arming: follow
[`docs/GAZEBO_RUNBOOK_ACCELERATION.md`](../../docs/GAZEBO_RUNBOOK_ACCELERATION.md). Start the bridge on the
same file, so it listens to that interface and takes the matching limits (`command_bridge` section:
`max_xy_speed` 1.5 for `v_max_xy`, `max_xy_accel` 1.5 for `a_max_xy`):

```bash
ros2 launch swarm_formation bridge.launch.py
```

To analyze a flight, set `record:=true` on the formation launch. After stopping the recorder, supply the recorded output directory to `plot_errors`:

```bash
ros2 run swarm_formation plot_errors "$experiment_bag" --out errors.png
```

Set `experiment_bag` to the recording from that launch. The mochila input bag contains the leader’s recorded source trajectory.

## Tuning

| Parameter | Raise it and… | Default |
| --- | --- | --- |
| `k` (1/s) | the error dies faster (time constant 1/k), but the outer loop gets closer to ArduCopter's own velocity-loop bandwidth, where the integrator model stops holding. Only 0.8 has been tested; raise in small steps | 0.8 |
| `v_max_xy`, `v_max_z` | large errors close faster; the cap on the whole command. Keep them at or below `command_bridge`'s limits (`max_xy_speed`, `max_z_speed`), which clamp anyway | 1.5 / 0.5 |
| `interface` (shared) | `velocity` sends `cmd_vel` as before; `acceleration` runs the cascade and sends `cmd_accel`. The bridge reads the same line | `acceleration` (yaml) |
| `guided_options` (shared) | not a gain: overrides the `GUID_OPTIONS` the drones must have (−1: the interface's own, 48 or 0). Set 0 only to fly acceleration on drones left at 0 | −1 |
| `k_v` (1/s) | velocity follows v_ref more tightly, so the error ball shrinks; too high and it hits `a_max` constantly and starts to chatter. Keep it well above `k` | 2.0 |
| `k_g` (1/s) | with `guided_options` 0, v_g drifts less from the measured velocity, at the cost of more oscillation after the leader starts or stops | 0 |
| `a_max_xy`, `a_max_z` (m/s²) | large velocity errors close faster. Keep them at or below `command_bridge`'s `max_xy_accel` / `max_z_accel` | 1.5 / 0.5 |
| `k_yaw` | heading converges faster; capped by `yaw_rate_max` | 0.8 |
| `ki` | steady wind offsets get removed; too high and it oscillates. If a constant offset appears outdoors, 0.05–0.1 is a cautious (untested) place to start | 0 |
| leader `max_speed_xy`, `max_yaw_rate` | the formation moves faster, but eats the feedback's authority (see above) | 0.8, 0.15 |
| `transition_time` | shape changes are gentler and tracking error during them shrinks | 6 s |

Start with defaults, watch `|e|` in the panel or the bag, and change one thing at a time.

## Measured in SITL (ArduCopter 4.7.2, Gazebo Harmonic, four X500 V2, 3 m spacing)

| Test | Result |
| --- | --- |
| Enable on the ground / before leader reset | refused, with the reason |
| Hand-over after reset, line matches spawn | `\|e\|` 0–2 cm |
| line → square → triangle → line, 6 s each | max `\|e\|` 0.09–0.26 m during, 0–2 cm after; closest approach 2.11 m (predicted 2.12) |
| square at 1.0 m spacing | rejected: drones would come within 0.95 m |
| Leader north at 0.3 m/s | max 0.16 m while accelerating, ~1 cm cruising |
| Leader yaw at 0.15 rad/s, 109° | outer drones max 0.37 m; all four yaws matched the leader's to 0.1° |
| `odom_relay` killed | controllers stream zero velocity, drones hold |
| `odom_relay` restarted, origin not pinned | frame moved 6.66 m → all four controllers disabled |
| `odom_relay` restarted, origin pinned | no jump, controllers kept going, `\|e\|` 1 cm |
| Leader pushed into the east fence | leader stopped at exactly 20.5 m (fence 25 − radius 4.5) |
| drone4 switched to BRAKE, then back to GUIDED | disabled on BRAKE, stayed disabled in GUIDED until re-enabled |
| LAND all four | controllers disabled on entering LAND; all four landed and disarmed |

**Velocity against acceleration interface.** The same scripted flight twice, one after the other,
with the leader limits above (0.3 m/s, 0.15 rad/s) and v_max 1.0. Max `|e|` over the four drones:

| Phase | Velocity | Acceleration |
| --- | --- | --- |
| Hover after enabling | 0.02 m | 0.02 m |
| Leader east at 0.3 m/s | 0.17 m | 0.14 m |
| Leader stops | 0.15 m | 0.13 m |
| Leader yaw at 0.15 rad/s | 0.39 m | 0.35 m |
| line → square | 0.28 m | 0.23 m |
| Follow mochila (bag 3, 110 s) | 0.33 m | 0.27 m |

Both kept all four controllers on throughout and landed all four.

Not tested yet: the integral term, wind, and anything on real aircraft, in either interface.

## Basalt: Noe Sanchez's controller on our drones

[Basalt](https://github.com/Noe-Sanchez/Basalt)'s `control_node` (`basalt_sim/src/control.cpp`)
is an adaptive sliding mode on position (σ = ė + λe) written for Gazebo motor speeds.
`basalt.launch.py` flies it on our stack **without changing its code**: per drone, one
`control_node` and one `basalt_adapter`, with our leader and panel giving the references.

What is adapted on our side, and why:

| Issue | Done in |
| --- | --- |
| Its topics are absolute (`/control_1/...`, `/model/x500_1/odometry`) | remapped into `/droneN/basalt/...` per copy (launch) |
| It subscribes reliable; our `odom` and `formation_target` are best effort | the adapter republishes them as reliable `basalt/odom`, `basalt/reference` |
| It outputs motor speeds | ignored; the adapter takes `control_force` and sends **a = (−F_x, −F_y, F_z) / m** to `cmd_accel`. The xy minus is its attitude convention: for a target 1 m east it reports F_x = −2.5 N and tilts towards +x (checked offline and in flight) |
| It closes position and velocity itself, as if p̈ = a | acceleration with `GUID_OPTIONS` 48: ArduCopter adds no loops of its own in xy |
| It saturates at 2.5 m/s² per axis, 1.0 in z, with an adaptive gain | the bridge's limits sit just above (3.6 / 1.1), so it never trims what the sliding mode asks for; the leader is slowed (0.3 m/s, 0.1 rad/s) so targets stay under the bridge's 1 m/s |
| It streams all the time, and aims for z = 2 m before its first reference | the adapter forwards only after `~/enable`, in GUIDED, armed, above `min_altitude`, with fresh odometry, target and force; disables on a mode change or a pose jump; stops on stale data (as `formation_controller`) |
| Yaw is its motor-level attitude loop | yaw rate towards the target's yaw, as in `formation_controller` |

The adapter runs under the name `formation_controller`, so the panel's CTRL buttons reach it.

**Building it.** In its own workspace, sourced before the launch: steps in
[Building Basalt](../../docs/GAZEBO_RUNBOOK_ACCELERATION.md#building-basalt). The whole
`basalt_sim` package also needs `crazyflie_interfaces` (apt) for its other nodes; `control_node`
alone needs only `rclcpp`, `actuator_msgs`, Eigen and `tf2_ros`, all already here, so its
`control.cpp` can also be built on its own in a small package (`basalt_package:=` names whichever
package provides `control_node`).

**Running it in SITL.** As in [Running it in SITL](#running-it-in-sitl) and the
[acceleration runbook](../../docs/GAZEBO_RUNBOOK_ACCELERATION.md#noes-basalt-controller-in-sitl): every drone at
`GUID_OPTIONS` 48 before arming, then the bridge with his limits and `basalt.launch.py`:

```bash
for i in 1 2 3 4; do ros2 param set /drone$i/mavros/param GUID_OPTIONS 48; done
ros2 launch swarm_formation bridge.launch.py basalt:=true
ros2 launch swarm_formation basalt.launch.py use_sim_time:=true
```

`GUID_OPTIONS` stays in each drone's EEPROM: set it back to 0 before flying velocity or `main`.

**Measured in SITL** (four drones, line at 3 m, leader limits from `basalt.yaml`), max `|e|` over
the four drones:

| Phase | max `\|e\|` | mean `\|e\|`, 2nd half | max speed | max ‖a_xy‖ sent |
| --- | --- | --- | --- | --- |
| Hover after enabling | 0.28 m | 0.19 m | 0.52 m/s | 2.1 m/s² |
| Leader east at 0.3 m/s | 0.37 m | 0.17 m | 0.90 m/s | 2.3 m/s² |
| Leader stops | 0.33 m | 0.22 m | 0.70 m/s | 2.4 m/s² |
| Leader yaw at 0.1 rad/s | 0.43 m | 0.18 m | 1.09 m/s | 2.5 m/s² |
| Yaw stops | 0.49 m | 0.19 m | 0.89 m/s | 3.0 m/s² |
| line → square | 0.38 m | 0.21 m | 1.30 m/s | 2.4 m/s² |
| drone1's `control_node` killed | adapter stopped it, bridge held position: 0.33 m travelled, then 0.02 m/s | | | |

All four stayed enabled and landed. The ~0.2 m that stays while hovering is the sliding mode's
own boundary layer (μ = 0.75 in `control.cpp`), not the interface. The bridge's speed limit,
which only caps acceleration along the velocity, let the square transition reach 1.30 m/s against
its 1.0, because at 3.6 m/s² the drone gets past the limit before the cap bites.

Not tested yet: Basalt on real aircraft, its `feedforward` and `gains` topics, and Basalt's own
reference generator (`odom_formations`), which expects the leader's velocity in its body frame.
