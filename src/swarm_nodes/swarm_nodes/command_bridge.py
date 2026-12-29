"""Validate, clamp and watchdog every velocity or acceleration command before it reaches the autopilot.

Subscribes /droneN/cmd_vel (what the formation controller and teleop_velocity publish) and
forwards it to /droneN/mavros/setpoint_velocity/cmd_vel_unstamped. Nothing else in the stack is
allowed to command a drone directly -- this is the single place where speed limits and the
loss-of-command behaviour live.

A fixed-rate timer is correct here, unlike in odom_relay. ArduPilot halts a vehicle if setpoints
stop arriving, so the bridge has to keep sending even when the controller goes quiet. The rule is
the mirror image of the telemetry one: never synthesize telemetry, always synthesize commands.

What happens when commands stop arriving:

    age < stale_timeout     forward the clamped command
    age >= stale_timeout    publish zero velocity -- stop and hold

Normally that is the end of it. The drone stays in GUIDED holding position, and the moment the
controller comes back it simply carries on, with no handover to redo.

ArduPilot has its own backstop underneath ours. After GUID_TIMEOUT seconds (a parameter, default
3.0) with no new setpoint it zeroes the target itself and holds position AUTONOMOUSLY -- needing
nothing from the ground station and nothing from a pilot. So if this node dies too, the drone still
stops and holds. Our 0.5 s does the same thing 2.5 s sooner, which at 1 m/s is 2.5 m of
uncommanded travel avoided. That is the whole value of the stale timeout, and it is real.

Switching flight mode is OFF by default, because it is not an improvement on the above. It was in
the original design and that was a mistake: taking the drone out of GUIDED moves it off a hold that
already works by itself. Set hold_mode if you specifically want a deliberate re-entry to GUIDED
before anything can command the drone again -- but know what each option costs:

    BRAKE   holds position and altitude by itself, ignores the sticks. The safe choice if you
            want the barrier.
    LOITER  holds position, but takes CLIMB RATE from the pilot's throttle stick. With nobody on
            the sticks it descends and lands, which is worse than simply staying in GUIDED.

Twist is in world ENU (x = east, y = north, z = up), angular.z is yaw rate. MAVROS converts to NED.

The acceleration interface (interface:=acceleration)
----------------------------------------------------
Instead of /droneN/cmd_vel the bridge then listens to /droneN/cmd_accel, a geometry_msgs/Accel:
linear is the acceleration in world ENU (m/s^2), angular.z is the YAW RATE in rad/s -- not an
angular acceleration, because ArduCopter only takes a yaw or a yaw rate. Only one interface is live
at a time, so two controllers can never fight over a drone.

It goes out on mavros/setpoint_raw/local with position and velocity masked off. ArduCopter's GUIDED
integrates it into its own velocity and position targets and tracks those, so the drone behaves as
p'' = a. Two things change compared with velocity:

  - Nothing in ArduPilot limits speed any more. A constant acceleration means ever more speed, so
    the bridge reads the measured velocity and drops the part of the acceleration that would push
    the speed past max_xy_speed / max_z_speed.
  - Zero acceleration does NOT stop a drone; it keeps whatever velocity it has. So a stale command,
    or a stale velocity reading, sends a POSITION target where the drone was when it went stale.
    Not zero velocity: with GUID_OPTIONS 48 (below) ArduCopter ignores velocity targets in xy. With
    no fresh position either (MAVROS gone, so nothing we send arrives anyway) the bridge goes quiet
    and ArduCopter's GUID_TIMEOUT brakes the drone.

GUID_OPTIONS
------------
With GUID_OPTIONS 0 ArduCopter also integrates our accelerations into velocity and position
targets of its own and keeps correcting towards them, on top of what we send. Bits 4 and 5 (48)
turn that off in xy, so the drone does what it is asked, p'' = a, and an external controller is
the only loop. But bit 5 also makes ArduCopter ignore velocity targets in xy, which breaks the
velocity interface. So each interface has its value -- velocity 0, acceleration 48 -- and the
drones must be set to it before arming. The bridge reads GUID_OPTIONS from each drone through
MAVROS and ignores the commands for a drone whose bits 4 and 5 differ. It never changes the
parameter itself. guided_options overrides the expected value (acceleration on drones left at 0);
velocity with bit 5 is refused.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Accel, PoseStamped, Twist, TwistStamped
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import SetMode
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters

ZERO = Twist()

# Use acceleration and yaw rate; ignore position, velocity and yaw.
ACCEL_ONLY = (PositionTarget.IGNORE_PX | PositionTarget.IGNORE_PY | PositionTarget.IGNORE_PZ
              | PositionTarget.IGNORE_VX | PositionTarget.IGNORE_VY | PositionTarget.IGNORE_VZ
              | PositionTarget.IGNORE_YAW)
# Use position only; yaw is held where it is.
POSITION_ONLY = (PositionTarget.IGNORE_VX | PositionTarget.IGNORE_VY | PositionTarget.IGNORE_VZ
                 | PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ
                 | PositionTarget.IGNORE_YAW | PositionTarget.IGNORE_YAW_RATE)
# GUID_OPTIONS bits 4 and 5: do not stabilize position / velocity in xy.
NO_POS_XY, NO_VEL_XY = 16, 32


class CommandBridge(Node):
    def __init__(self):
        super().__init__('command_bridge')
        self.drone_ns = self.declare_parameter(
            'namespaces', ['drone1', 'drone2', 'drone3', 'drone4']).value
        # How often we send to the drone, in times per second.
        stream_hz = self.declare_parameter('stream_hz', 20.0).value

        # Both timeouts are in SECONDS.
        #
        # stale_timeout -- how long we may keep flying on an out-of-date command. Short, because
        # a stale velocity is a drone moving with nobody steering it.
        self.stale_timeout = self.declare_parameter('stale_timeout', 0.5).value

        # hold_mode -- which flight mode to hand the drone to once commands have stopped for
        # hold_timeout seconds. EMPTY BY DEFAULT, meaning we never change mode: we just keep
        # streaming zeros, the drone holds in GUIDED, and if this node dies ArduPilot's own
        # GUID_TIMEOUT (default 3 s) takes over and holds it autonomously.
        #
        # Set it only if you want to force a deliberate re-entry to GUIDED afterwards:
        #   'BRAKE'   holds by itself, ignores the sticks        <- use this one
        #   'LOITER'  takes climb rate from the pilot's throttle; with nobody holding it,
        #             the drone descends and lands
        self.hold_mode = self.declare_parameter('hold_mode', '').value
        self.hold_timeout = self.declare_parameter('hold_timeout', 2.0).value

        self.max_xy = self.declare_parameter('max_xy_speed', 1.0).value
        self.max_z = self.declare_parameter('max_z_speed', 0.5).value
        self.max_yaw = self.declare_parameter('max_yaw_rate', 0.5).value

        # 'velocity' (cmd_vel, Twist) or 'acceleration' (cmd_accel, Accel). See the docstring.
        self.interface = self.declare_parameter('interface', 'velocity').value
        if self.interface not in ('velocity', 'acceleration'):
            raise ValueError(f"interface must be 'velocity' or 'acceleration', "
                             f"not {self.interface!r}")
        self.accel_mode = self.interface == 'acceleration'
        self.max_xy_accel = self.declare_parameter('max_xy_accel', 1.5).value    # m/s^2
        self.max_z_accel = self.declare_parameter('max_z_accel', 0.5).value      # m/s^2
        # 1/s. How hard the speed limit pulls back: the allowed acceleration along the velocity
        # is this times the speed still left before the limit.
        self.speed_limit_gain = self.declare_parameter('speed_limit_gain', 2.0).value
        # The GUID_OPTIONS the drones must have; -1 means the interface's own (docstring).
        options = self.declare_parameter('guided_options', -1).value
        self.guided_options = options if options >= 0 else (48 if self.accel_mode else 0)
        if not self.accel_mode and self.guided_options & NO_VEL_XY:
            raise ValueError('guided_options with bit 5 (32) makes ArduCopter ignore velocity '
                             'targets in xy; use it only with interface:=acceleration')

        self.last_cmd = {ns: None for ns in self.drone_ns}      # Twist or Accel, already clamped
        self.velocity = {ns: None for ns in self.drone_ns}      # (vx, vy, vz) ENU, receipt time
        self.last_time = {ns: None for ns in self.drone_ns}     # seconds, monotonic-ish
        self.handed_over = {ns: False for ns in self.drone_ns}  # mode switched, awaiting GUIDED
        self.handover_sent = {ns: False for ns in self.drone_ns}  # request in flight, don't spam
        self.mode = {ns: '' for ns in self.drone_ns}
        self.was_armed = {ns: False for ns in self.drone_ns}    # armed, as of the last state msg
        self.pose = {ns: None for ns in self.drone_ns}          # (x, y, z) ENU, receipt time
        self.hold_at = {ns: None for ns in self.drone_ns}       # acceleration mode: stop position
        self.fcu_options = {ns: None for ns in self.drone_ns}   # GUID_OPTIONS read from the drone
        self.options_pending = {ns: False for ns in self.drone_ns}

        self.setpoint_pubs = {}
        self.accel_pubs = {}
        self.mode_clients = {}
        self.param_clients = {}
        for ns in self.drone_ns:
            # Velocity mode streams through it; acceleration mode only for its zero-velocity stop.
            self.setpoint_pubs[ns] = self.create_publisher(
                Twist, f'/{ns}/mavros/setpoint_velocity/cmd_vel_unstamped', 10)
            # A "client" is a phone line to a service on another node. Creating it does not do
            # anything yet -- it just sets up our ability to later ask MAVROS "put this drone in
            # mode X". hand_over() below is what actually makes the call, and only
            # if hold_mode was set -- by default we never change mode at all.
            # (A topic is a broadcast: shout and move on. A service is a request: ask, get a reply.)
            self.mode_clients[ns] = self.create_client(SetMode, f'/{ns}/mavros/set_mode')
            if self.accel_mode:
                self.accel_pubs[ns] = self.create_publisher(
                    PositionTarget, f'/{ns}/mavros/setpoint_raw/local', 10)
                self.create_subscription(Accel, f'/{ns}/cmd_accel',
                                         lambda msg, ns=ns: self.on_accel(ns, msg), 10)
                # Already world ENU, unlike the body-frame twist in local_position/odom.
                self.create_subscription(TwistStamped, f'/{ns}/mavros/local_position/velocity_local',
                                         lambda msg, ns=ns: self.on_velocity(ns, msg),
                                         qos_profile_sensor_data)
                self.create_subscription(PoseStamped, f'/{ns}/mavros/local_position/pose',
                                         lambda msg, ns=ns: self.on_pose(ns, msg),
                                         qos_profile_sensor_data)
            else:
                self.create_subscription(Twist, f'/{ns}/cmd_vel',
                                         lambda msg, ns=ns: self.on_cmd(ns, msg), 10)
            self.create_subscription(State, f'/{ns}/mavros/state',
                                     lambda msg, ns=ns: self.on_state(ns, msg),
                                     qos_profile_sensor_data)
            # MAVROS mirrors the FCU parameters as ROS parameters of its param node.
            self.param_clients[ns] = self.create_client(
                GetParameters, f'/{ns}/mavros/param/get_parameters')

        self.create_timer(1.0 / stream_hz, self.stream)
        self.create_timer(2.0, self.read_guided_options)
        self.get_logger().info(
            f'bridging {len(self.drone_ns)} drones at {stream_hz:.0f} Hz, {self.interface} '
            f'interface | limits {self.max_xy} m/s xy, {self.max_z} m/s z, '
            f'{self.max_yaw} rad/s yaw'
            + (f', {self.max_xy_accel} m/s^2 xy, {self.max_z_accel} m/s^2 z'
               if self.accel_mode else '') + f' | expects GUID_OPTIONS {self.guided_options} | '
            + ('position hold' if self.accel_mode else 'zero velocity')
            + f' after {self.stale_timeout}s, then '
            + (f'{self.hold_mode} after {self.hold_timeout}s'
               if self.hold_mode else
               "hold in GUIDED (ArduPilot's GUID_TIMEOUT is the backstop)"))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def read_guided_options(self):
        """Ask each drone's MAVROS for GUID_OPTIONS, every 2 s for the whole session: the first
        answers can come back empty (MAVROS pulls parameters after connecting), and a value set
        after the bridge started, right or wrong, must take effect without a restart."""
        for ns in self.drone_ns:
            client = self.param_clients[ns]
            if self.options_pending[ns] or not client.service_is_ready():
                continue
            self.options_pending[ns] = True
            future = client.call_async(GetParameters.Request(names=['GUID_OPTIONS']))
            future.add_done_callback(lambda f, ns=ns: self.on_guided_options(ns, f))

    def on_guided_options(self, ns, future):
        self.options_pending[ns] = False
        result = future.result()
        if result is None or not result.values \
                or result.values[0].type != ParameterType.PARAMETER_INTEGER:
            return                                  # not pulled yet; asked again in 2 s
        value = result.values[0].integer_value
        if value == self.fcu_options[ns]:
            return
        self.fcu_options[ns] = value
        if self.options_mismatch(ns):
            self.get_logger().error(
                f'{ns}: GUID_OPTIONS is {self.fcu_options[ns]}, expected '
                f'{self.guided_options} (bits 4 and 5 differ) -- its commands are IGNORED')
        else:
            self.get_logger().info(f'{ns}: GUID_OPTIONS {self.fcu_options[ns]} as expected')

    def options_mismatch(self, ns):
        """True once the drone's GUID_OPTIONS is known to disagree with guided_options. Unknown
        is let through: MAVROS may take a while to pull, and without bit 5 nothing breaks."""
        bits = NO_POS_XY | NO_VEL_XY
        known = self.fcu_options[ns]
        return known is not None and known & bits != self.guided_options & bits

    def on_state(self, ns, msg):
        # Returning to GUIDED is how the operator hands control back after a mode switch.
        if self.handed_over[ns] and msg.mode == 'GUIDED':
            self.handed_over[ns] = False
            self.handover_sent[ns] = False
            self.get_logger().info(f'{ns}: back in GUIDED, bridge re-armed')

        # Landing disarms the vehicle, but last_time stays set from the flight that just ended --
        # nothing above ever clears it. Left alone, stream() in on_cmd()'s read of "last command
        # was X seconds ago" keeps going, so the bridge carries on publishing to
        # setpoint_velocity/cmd_vel_unstamped (the stale-zero branch, usually) straight through
        # the disarmed period and into the NEXT flight's takeoff, fighting it. Disarming is the
        # one unambiguous "this flight is over" signal, so that is where we wipe the slate: next
        # time is_connected and GUIDED go through fresh, with nothing left running until this
        # bridge actually receives a new /ns/cmd_vel.
        if self.was_armed[ns] and not msg.armed:
            self.last_cmd[ns] = None
            self.last_time[ns] = None
            self.hold_at[ns] = None
            self.handed_over[ns] = False
            self.handover_sent[ns] = False
            self.get_logger().info(f'{ns}: disarmed -- bridge state cleared for the next flight')
        self.was_armed[ns] = msg.armed

        self.mode[ns] = msg.mode

    def on_cmd(self, ns, msg):
        values = (msg.linear.x, msg.linear.y, msg.linear.z,
                  msg.angular.x, msg.angular.y, msg.angular.z)
        if not all(math.isfinite(v) for v in values):
            self.get_logger().warn(f'{ns}: command contains NaN or inf, ignored',
                                   throttle_duration_sec=2.0)
            return
        if self.options_mismatch(ns):
            self.get_logger().error(f'{ns}: GUID_OPTIONS mismatch, command ignored',
                                    throttle_duration_sec=5.0)
            return
        self.last_cmd[ns] = self.clamp(msg)
        self.last_time[ns] = self.now()

    def clamp(self, msg):
        """Squeeze a requested velocity down to something safe."""
        out = Twist()

        # Sideways (east/north): shrink the whole arrow, never x and y separately.
        # Trimming each axis on its own would also TURN the command. Asking for (3, 4) -- which
        # points north-east -- would come out as (1, 1), which points 45 degrees off course, at
        # full allowed speed. So we work out the total speed and scale both numbers by the same
        # factor, which keeps the direction and only shortens the arrow.
        vx, vy = msg.linear.x, msg.linear.y
        speed = math.hypot(vx, vy)                 # total speed, ignoring direction
        if speed > self.max_xy:
            scale = self.max_xy / speed            # e.g. 1.0 / 5.0 = shrink to a fifth
            vx, vy = vx * scale, vy * scale
        out.linear.x, out.linear.y = vx, vy

        # Up/down and spin do not affect each other or the sideways direction, so each can simply
        # be squeezed into its own range. Python has no built-in "clamp", so this is the usual
        # sandwich -- read it inside out:
        #     min(limit, value)       caps the top
        #     max(-limit, that)       caps the bottom
        # With max_z = 0.5:   9.0 -> 0.5     -9.0 -> -0.5     0.3 -> 0.3 (left alone)
        out.linear.z = max(-self.max_z, min(self.max_z, msg.linear.z))
        out.angular.z = max(-self.max_yaw, min(self.max_yaw, msg.angular.z))
        return out

    def on_accel(self, ns, msg):
        values = (msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.z)
        if not all(math.isfinite(v) for v in values):
            self.get_logger().warn(f'{ns}: acceleration contains NaN or inf, ignored',
                                   throttle_duration_sec=2.0)
            return
        if self.options_mismatch(ns):
            self.get_logger().error(f'{ns}: GUID_OPTIONS mismatch, command ignored',
                                    throttle_duration_sec=5.0)
            return
        out = Accel()
        # Same rules as clamp(): shrink the sideways arrow as a whole, the rest per axis.
        ax, ay = msg.linear.x, msg.linear.y
        norm = math.hypot(ax, ay)
        if norm > self.max_xy_accel:
            ax, ay = ax * self.max_xy_accel / norm, ay * self.max_xy_accel / norm
        out.linear.x, out.linear.y = ax, ay
        out.linear.z = max(-self.max_z_accel, min(self.max_z_accel, msg.linear.z))
        out.angular.z = max(-self.max_yaw, min(self.max_yaw, msg.angular.z))
        self.last_cmd[ns] = out
        self.last_time[ns] = self.now()

    def on_velocity(self, ns, msg):
        v = msg.twist.linear
        self.velocity[ns] = ((v.x, v.y, v.z), self.now())

    def on_pose(self, ns, msg):
        p = msg.pose.position
        self.pose[ns] = ((p.x, p.y, p.z), self.now())

    def stop(self, ns):
        """Stop and hold: zero velocity, or in acceleration mode the position where the drone
        was when it went stale (see the docstring for why not zero velocity)."""
        if not self.accel_mode:
            self.setpoint_pubs[ns].publish(ZERO)
            return
        if self.hold_at[ns] is None:
            pose = self.pose[ns]
            if pose is None or self.now() - pose[1] >= self.stale_timeout:
                self.get_logger().error(f'{ns}: no fresh position to hold; silent, so '
                                        f'GUID_TIMEOUT brakes', throttle_duration_sec=2.0)
                return
            self.hold_at[ns] = pose[0]
            self.get_logger().warn(f'{ns}: holding at {pose[0][0]:.1f}, {pose[0][1]:.1f}, '
                                   f'{pose[0][2]:.1f} m')
        target = PositionTarget()
        target.header.stamp = self.get_clock().now().to_msg()
        target.coordinate_frame = PositionTarget.FRAME_LOCAL_NED   # MAVROS converts from ENU
        target.type_mask = POSITION_ONLY
        target.position.x, target.position.y, target.position.z = self.hold_at[ns]
        self.accel_pubs[ns].publish(target)

    def speed_limited(self, accel, velocity):
        """Keep the speed under its limit by capping the acceleration along the velocity.

        The cap is speed_limit_gain * (limit - speed): generous far below the limit, shrinking to
        zero as the speed reaches it, and a brake once past it. Cutting only AT the limit let the
        drone overshoot it by ~20%, since ArduPilot jerk-limits the change and the velocity
        reading lags. Only the component along the velocity is touched, so the drone can still
        turn and slow down.
        """
        ax, ay, az = accel.linear.x, accel.linear.y, accel.linear.z
        vx, vy, vz = velocity
        speed = math.hypot(vx, vy)
        if speed > 0.0:
            along = (ax * vx + ay * vy) / speed
            cap = self.speed_limit_gain * (self.max_xy - speed)
            if along > cap:
                ax += (cap - along) * vx / speed
                ay += (cap - along) * vy / speed
                norm = math.hypot(ax, ay)       # a strong brake must still respect max_xy_accel
                if norm > self.max_xy_accel:
                    ax, ay = ax * self.max_xy_accel / norm, ay * self.max_xy_accel / norm
        # Vertical: the same cap, in whichever direction the drone is moving.
        cap_up = self.speed_limit_gain * (self.max_z - vz)
        cap_down = self.speed_limit_gain * (-self.max_z - vz)
        az = max(cap_down, min(cap_up, az))
        az = max(-self.max_z_accel, min(self.max_z_accel, az))
        return ax, ay, az

    def send_accel(self, ns):
        """Publish the latest acceleration, or stop the drone if its velocity reading is stale."""
        velocity = self.velocity[ns]
        if velocity is None or self.now() - velocity[1] >= self.stale_timeout:
            self.get_logger().warn(f'{ns}: no fresh velocity, cannot limit speed; stopping',
                                   throttle_duration_sec=2.0)
            self.stop(ns)
            return
        self.hold_at[ns] = None
        cmd = self.last_cmd[ns]
        target = PositionTarget()
        target.header.stamp = self.get_clock().now().to_msg()
        target.coordinate_frame = PositionTarget.FRAME_LOCAL_NED   # MAVROS converts from ENU
        target.type_mask = ACCEL_ONLY
        a = target.acceleration_or_force
        a.x, a.y, a.z = self.speed_limited(cmd, velocity[0])
        target.yaw_rate = cmd.angular.z
        self.accel_pubs[ns].publish(target)

    def stream(self):
        """Runs 20 times a second, forever, whether or not anyone is sending us commands.

        That is the point. ArduPilot halts the drone if setpoints stop arriving, so we keep
        something flowing and decide for ourselves what that something should be.
        """
        for ns in self.drone_ns:
            last = self.last_time[ns]
            if last is None or self.handed_over[ns]:
                # Never been commanded (so stay quiet and let the mission node take off in
                # peace), or already tripped and waiting to be put back in GUIDED.
                continue

            # How many seconds since the last command arrived?
            age = self.now() - last

            if age < self.stale_timeout:
                if self.accel_mode:
                    self.send_accel(ns)
                else:
                    self.setpoint_pubs[ns].publish(self.last_cmd[ns])   # fresh -- fly it
            elif not self.hold_mode or age < self.hold_timeout:
                # Stop and hold. With no hold_mode set this is where we stay: the drone holds in
                # GUIDED, recoverable the instant commands resume.
                self.stop(ns)
            else:
                self.hand_over(ns, age)                             # opt-in mode switch

    def hand_over(self, ns, age):
        """Opt-in: take the drone out of GUIDED so it cannot be commanded without a deliberate
        re-entry. Off unless hold_mode is set.

        We only stop streaming once the mode change is CONFIRMED. If the request fails or is
        refused we keep sending zeros, because going silent on a drone still in GUIDED would
        leave it on nothing but ArduPilot's own timeout.
        """
        if self.handover_sent[ns]:
            return                                  # request already in flight, don't spam at 20 Hz
        client = self.mode_clients[ns]
        if not client.service_is_ready():
            self.get_logger().error(
                f'{ns}: set_mode unavailable, cannot switch to {self.hold_mode}; '
                f'holding on zero velocity instead', throttle_duration_sec=10.0)
            return                                  # stream() keeps publishing zeros
        self.handover_sent[ns] = True
        self.get_logger().warn(
            f'{ns}: no command for {age:.1f}s, switching to {self.hold_mode}')
        req = SetMode.Request()
        req.custom_mode = self.hold_mode
        future = client.call_async(req)
        future.add_done_callback(lambda f, ns=ns: self.on_mode_set(ns, f))

    def on_mode_set(self, ns, future):
        self.handover_sent[ns] = False
        result = future.result()
        if result is None or not result.mode_sent:
            self.get_logger().error(
                f'{ns}: {self.hold_mode} was refused; staying on zero velocity')
        else:
            self.handed_over[ns] = True             # only now is it safe to stop streaming
            self.get_logger().info(f'{ns}: now in {self.hold_mode}, send GUIDED to resume')


def main():
    rclpy.init()
    rclpy.spin(CommandBridge())


if __name__ == '__main__':
    main()
