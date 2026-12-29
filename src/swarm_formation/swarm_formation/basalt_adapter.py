"""Puts Noe Sanchez's Basalt controller (control_node, basalt_sim/src/control.cpp) on our drones
without changing its code. One per namespace, next to one control_node (basalt.launch.py).

control_node was written for Gazebo motor speeds. It reads /model/x500_1/odometry and
/control_1/reference/pose with reliable QoS, so it cannot hear our best-effort odom and
formation_target; this node republishes them, unchanged, as reliable basalt/odom and
basalt/reference, and basalt.launch.py remaps control_node onto those (same conventions: body-frame
twist in odom, world-frame twist in the reference). Its motor speeds are ignored; what we take is
/control_1/control_force, the force its sliding mode asks for:

    a_xy = -F_xy / mass,   a_z = F_z / mass        (F_z already has gravity removed)

The minus is not a guess. control.cpp turns that force into the attitude it flies with a
quaternion that mirrors the xy part: for a target 1 m east it reports F_x = -2.5 N and tilts the
thrust towards +x. So the acceleration the drone actually gets has the opposite xy sign.

The result goes to cmd_accel, through command_bridge, which needs GUID_OPTIONS 48 here: control.cpp
closes the position and velocity loops itself and models the drone as p'' = a, so ArduCopter must
not add loops of its own (command_bridge docstring).

Its motor-level attitude and yaw control are left out, since ArduCopter flies the attitude; yaw goes
as a rate towards the target's yaw, as in formation_controller.

The safety rules are formation_controller's, because control_node itself streams all the time and,
before its first reference, aims for z = 2 m: nothing is forwarded until ~/enable, and only in
GUIDED, armed, above min_altitude, with fresh odometry, target and force. The node is launched as
formation_controller so the panel's CTRL buttons reach it.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from geometry_msgs.msg import Accel, Vector3Stamped, Wrench
from mavros_msgs.msg import State
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

from swarm_formation.formation_controller import clamp_norm, rotate, wrap, yaw_of


class BasaltAdapter(Node):
    def __init__(self):
        super().__init__('basalt_adapter')
        p = self.declare_parameter
        self.mass = p('mass', 2.0).value                # kg; the m hard-coded in control.cpp
        self.k_yaw = p('k_yaw', 0.8).value              # 1/s
        self.yaw_rate_max = p('yaw_rate_max', 0.5).value
        self.k_brake = p('k_brake', 2.0).value          # 1/s; the one stop sent on stale data
        self.a_brake_max = p('a_brake_max', 1.0).value  # m/s^2
        rate_hz = p('rate_hz', 20.0).value
        self.stale_timeout = p('stale_timeout', 0.5).value
        self.min_altitude = p('min_altitude', 1.5).value
        self.max_enable_error = p('max_enable_error', 2.0).value
        self.max_pose_jump = p('max_pose_jump', 1.0).value
        self.fence_min = p('fence_min', [-15.0, -15.0, 1.0]).value
        self.fence_max = p('fence_max', [25.0, 15.0, 10.0]).value
        self.frame_id = p('frame_id', 'swarm_origin').value

        self.pose = None        # (position[3], yaw, velocity[3], receipt time)
        self.target = None      # (position[3], yaw, yaw rate, receipt time)
        self.force = None       # (acceleration[3], receipt time)
        self.mode, self.armed = '', False
        self.enabled = False
        self.holding = False    # the stop for stale data was already sent

        self.cmd_pub = self.create_publisher(Accel, 'cmd_accel', 10)
        self.odom_relay = self.create_publisher(Odometry, 'basalt/odom', 10)
        self.reference_relay = self.create_publisher(Odometry, 'basalt/reference', 10)
        self.error_pub = self.create_publisher(Vector3Stamped, 'formation_error', 10)
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.active_pub = self.create_publisher(Bool, '~/active', latched)
        self.active_pub.publish(Bool(data=False))
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'formation_target', self.on_target,
                                 qos_profile_sensor_data)
        self.create_subscription(Wrench, 'basalt/control_force', self.on_force, 10)
        self.create_subscription(State, 'mavros/state', self.on_state, qos_profile_sensor_data)
        self.create_service(SetBool, '~/enable', self.on_enable)
        self.create_timer(1.0 / rate_hz, self.tick)
        self.get_logger().info(f'Basalt control_force / {self.mass} kg -> cmd_accel; '
                               f'disabled until ~/enable')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def fresh(self, item):
        return item is not None and self.now() - item[-1] < self.stale_timeout

    # -- inputs ----------------------------------------------------------------

    def on_odom(self, msg):
        if msg.header.frame_id != self.frame_id:
            self.get_logger().warn(f'odom in {msg.header.frame_id!r}, not {self.frame_id!r}; '
                                   f'ignored', throttle_duration_sec=5.0)
            return
        p = msg.pose.pose.position
        position = [p.x, p.y, p.z]
        if self.pose is not None:
            jump = math.dist(position, self.pose[0])
            if jump > self.max_pose_jump:
                self.disable(f'odometry jumped {jump:.2f} m -- the frame changed')
        q, t = msg.pose.pose.orientation, msg.twist.twist.linear
        self.pose = (position, yaw_of(q), rotate(q, [t.x, t.y, t.z]), self.now())
        self.odom_relay.publish(msg)

    def on_target(self, msg):
        p = msg.pose.pose.position
        self.target = ([p.x, p.y, p.z], yaw_of(msg.pose.pose.orientation),
                       msg.twist.twist.angular.z, self.now())
        self.reference_relay.publish(msg)

    def on_force(self, msg):
        f = msg.force
        if not all(math.isfinite(c) for c in (f.x, f.y, f.z)):
            return
        self.force = ([-f.x / self.mass, -f.y / self.mass, f.z / self.mass], self.now())

    def on_state(self, msg):
        self.mode, self.armed = msg.mode, msg.armed
        if self.enabled and (msg.mode != 'GUIDED' or not msg.armed):
            self.disable(f'drone is {"armed" if msg.armed else "disarmed"} in {msg.mode}')

    def on_enable(self, request, response):
        if not request.data:
            self.disable('requested')
            response.success, response.message = True, 'disabled'
            return response
        problem = None
        if self.mode != 'GUIDED' or not self.armed:
            problem = f'needs GUIDED and armed (is {self.mode or "?"}, armed={self.armed})'
        elif not self.fresh(self.pose):
            problem = f'no fresh odometry in {self.frame_id}'
        elif not self.fresh(self.target):
            problem = 'no fresh formation target (has the leader been reset?)'
        elif not self.fresh(self.force):
            problem = 'no fresh control_force (is Basalt control_node running?)'
        elif self.pose[0][2] < self.min_altitude:
            problem = f'at {self.pose[0][2]:.2f} m, below min_altitude {self.min_altitude} m'
        elif math.dist(self.target[0], self.pose[0]) > self.max_enable_error:
            problem = (f'more than max_enable_error {self.max_enable_error} m from its target '
                       f'-- reset the leader first')
        if problem:
            response.success, response.message = False, problem
            self.get_logger().warn(f'enable refused: {problem}')
            return response
        self.holding = False
        self.enabled = True
        self.active_pub.publish(Bool(data=True))
        self.get_logger().info('ENABLED')
        response.success, response.message = True, 'enabled'
        return response

    def disable(self, reason):
        if not self.enabled:
            return
        self.enabled = False
        self.stop()
        self.active_pub.publish(Bool(data=False))
        self.get_logger().warn(f'DISABLED: {reason}')

    def stop(self):
        """One brake against the measured velocity, then quiet: the bridge, seeing no newer
        command, holds the drone's position after its stale_timeout."""
        cmd = Accel()
        if self.fresh(self.pose):
            velocity = self.pose[2]
            a_xy, _ = clamp_norm([-self.k_brake * c for c in velocity[:2]], self.a_brake_max)
            a_z, _ = clamp_norm([-self.k_brake * velocity[2]], self.a_brake_max)
            cmd.linear.x, cmd.linear.y, cmd.linear.z = a_xy + a_z
        self.cmd_pub.publish(cmd)

    # -- forwarding ------------------------------------------------------------

    def tick(self):
        if not (self.fresh(self.pose) and self.fresh(self.target)):
            if self.enabled and not self.holding:
                self.stop()
                self.holding = True
                self.get_logger().warn('odometry or target stale: stopping',
                                       throttle_duration_sec=2.0)
            return
        position, yaw, _, _ = self.pose
        goal, yaw_d, yaw_rate_d, _ = self.target
        e = [g - x for g, x in zip(goal, position)]
        err = Vector3Stamped()
        err.header.stamp = self.get_clock().now().to_msg()
        err.header.frame_id = self.frame_id
        err.vector.x, err.vector.y, err.vector.z = e
        self.error_pub.publish(err)
        if not self.enabled:
            return
        if not self.fresh(self.force):
            if not self.holding:
                self.stop()
                self.holding = True
                self.get_logger().warn('control_force stale: stopping', throttle_duration_sec=2.0)
            return
        self.holding = False

        a = list(self.force[0])
        # Outside the fence, drop any component pointing further out.
        for k in range(3):
            if (position[k] < self.fence_min[k] and a[k] < 0.0) or \
               (position[k] > self.fence_max[k] and a[k] > 0.0):
                a[k] = 0.0
        yaw_rate = yaw_rate_d + self.k_yaw * wrap(yaw_d - yaw)
        cmd = Accel()
        cmd.linear.x, cmd.linear.y, cmd.linear.z = a
        cmd.angular.z = max(-self.yaw_rate_max, min(self.yaw_rate_max, yaw_rate))
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    rclpy.spin(BasaltAdapter())


if __name__ == '__main__':
    main()
