#!/usr/bin/env python3
"""ROS 2 wrapper around core.Arbiter.

Subscribes to the same topics the team's detectors already publish
(/constant_cmd, /stop_cmd, /lidar_cmd, /color_cmd) and publishes one
/cmd_vel for vesc_twist_node, so the detectors run unchanged.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist

from unified_arbiter.core import Arbiter, Limits, Mode, Rule, Twist2D, ZERO


class UnifiedArbiter(Node):
    def __init__(self):
        super().__init__('unified_arbiter')

        # ---- Parameters ----
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('stop_override_sec', 3.0)
        self.declare_parameter('lidar_override_sec', 0.2)
        self.declare_parameter('color_override_sec', 2.0)
        self.declare_parameter('max_linear', 1.0)
        self.declare_parameter('max_angular', 2.0)
        self.declare_parameter('max_accel', 1.0)
        self.declare_parameter('base_timeout_sec', 0.5)

        P = lambda k: float(self.get_parameter(k).value)
        rate_hz = max(P('rate_hz'), 1.0)
        self.dt = 1.0 / rate_hz

        rules = (
            Rule('stop_sign', Mode.ZERO, P('stop_override_sec')),
            Rule('lidar', Mode.FULL, P('lidar_override_sec')),
            Rule('color', Mode.SPEED, P('color_override_sec')),
        )
        limits = Limits(P('max_linear'), P('max_angular'),
                        P('max_accel'), P('base_timeout_sec'))
        self.arbiter = Arbiter(rules, limits)

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=10)

        # ---- Publisher ----
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', qos)

        # ---- Subscriptions ----
        self.create_subscription(Twist, '/constant_cmd', self._base_cb, qos)
        for topic, name in (('/stop_cmd', 'stop_sign'),
                            ('/lidar_cmd', 'lidar'),
                            ('/color_cmd', 'color')):
            self.create_subscription(
                Twist, topic, lambda msg, n=name: self._feature_cb(n, msg), qos)

        self._last_source = None
        self.create_timer(self.dt, self._tick)

        self.get_logger().info(
            f"Unified arbiter up: rate={rate_hz:.0f} Hz, "
            f"holds stop={P('stop_override_sec'):.1f}s lidar={P('lidar_override_sec'):.1f}s "
            f"color={P('color_override_sec'):.1f}s, limits v={limits.max_linear:.2f} "
            f"w={limits.max_angular:.2f} a={limits.max_accel:.2f}")

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---------- Callbacks ----------
    def _base_cb(self, msg):
        self.arbiter.update_base(Twist2D(msg.linear.x, msg.angular.z), self._now())

    def _feature_cb(self, name, msg):
        self.arbiter.update(name, Twist2D(msg.linear.x, msg.angular.z), self._now())

    # ---------- Main loop ----------
    def _tick(self):
        cmd, source = self.arbiter.step(self._now(), self.dt)
        if source != self._last_source:
            log = self.get_logger().warn if source in ('stop_sign', 'no_base') else self.get_logger().info
            log(f"source -> {source}")
            self._last_source = source
        self.cmd_pub.publish(self._to_msg(cmd))

    @staticmethod
    def _to_msg(cmd):
        out = Twist()
        out.linear.x = float(cmd.linear)
        out.angular.z = float(cmd.angular)
        return out


def main(args=None):
    rclpy.init(args=args)
    node = UnifiedArbiter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("KeyboardInterrupt -> sending stop")
        node.cmd_pub.publish(UnifiedArbiter._to_msg(ZERO))
        rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
