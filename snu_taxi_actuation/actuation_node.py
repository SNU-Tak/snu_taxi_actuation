"""Shared actuation node: /planning/<ego>/command (PlannerCommand) -> /control/<ego>/command (ControlCommand).

Every planner (planner:=sampling | rl) publishes the same (accel, curvature, stop_request); this node
holds the latest one and, at control_hz, sends the lower controller counter-phase 4WS wheel angles and
a speed / accel command (see actuation.py). No command for command_timeout -> stop.
"""
import json
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from snu_taxi_control_msgs.msg import ControlCommand
from snu_taxi_interfaces.msg import PlannerCommand
from std_msgs.msg import String

from .actuation import ActuationConfig, Actuator


class ActuationNode(Node):
    def __init__(self):
        super().__init__("actuation")
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        ego = p("ego_role_name", "ego_vehicle")
        self.cfg = ActuationConfig(
            wheelbase=p("wheelbase", 2.5),
            delta_max=math.radians(p("delta_max_deg", 30.0)),
            v_max=p("v_max", 10.0),
            a_max=p("a_max", 8.0),
            speed_kp=p("speed_kp", 0.0),
            speed_ki=p("speed_ki", 0.0),
            speed_cap=p("speed_cap", 0.0),
            grade_compensation=p("grade_compensation", True),
            grade_gain=p("grade_gain", ActuationConfig.grade_gain),
        )
        self.timeout = p("command_timeout", 0.5)
        self.act = Actuator(self.cfg)
        self.cmd = None                    # (PlannerCommand, receipt time [s])
        self.v = None
        self.pitch = 0.0
        self.t_last = None
        self.out = None
        self.create_subscription(PlannerCommand, p("command_topic", f"/planning/{ego}/command"),
                                 self._on_cmd, 10)
        self.create_subscription(Odometry, p("odom_topic", f"/localization/{ego}/odometry"),
                                 self._on_odom, qos_profile_sensor_data)
        self.pub = self.create_publisher(ControlCommand, p("output_topic", f"/control/{ego}/command"), 10)
        self.status_pub = self.create_publisher(String, f"/actuation/{ego}/status", 10)
        self.create_timer(1.0 / p("control_hz", 20.0), self._control)
        self.create_timer(1.0, self._log)
        self.get_logger().info(
            f"(a, kappa) -> ControlCommand: L={self.cfg.wheelbase} m, delta_max="
            f"{math.degrees(self.cfg.delta_max):.0f} deg, v_max={self.cfg.v_max:.2f} m/s, "
            f"|a|<={self.cfg.a_max}, timeout {self.timeout} s, speed cap "
            f"{'%.2f m/s (accel <= 0 at or above)' % self.cfg.speed_cap if self.cfg.speed_cap > 0 else 'off'}")

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_cmd(self, m):
        self.cmd = (m, self._now())

    def _on_odom(self, m):
        self.v = math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y)
        q = m.pose.pose.orientation
        self.pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))

    def _control(self):
        now = self._now()
        dt = 0.0 if self.t_last is None else now - self.t_last
        self.t_last = now
        fresh = self.cmd is not None and now - self.cmd[1] <= self.timeout
        if not fresh or self.v is None:
            out = self.act.step(None, 0.0, True, 0.0, dt)
        else:
            m = self.cmd[0]
            out = self.act.step(m.accel, m.curvature, m.stop_request, self.v, dt, self.pitch)
        self.out = (out, fresh)
        msg = ControlCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.delta_f, msg.delta_r = float(out.delta_f), float(out.delta_r)
        msg.v_target, msg.accel = float(out.v_target), float(out.accel)
        msg.stop_request = bool(out.stop_request)
        self.pub.publish(msg)

    def _log(self):
        if self.out is None:
            return
        out, fresh = self.out
        st = {"cmd": "ok" if fresh else "none/stale", "v": None if self.v is None else round(self.v, 2),
              "v_ref": round(out.v_target, 2), "accel": round(out.accel, 2),
              "delta_f_deg": round(math.degrees(out.delta_f), 1), "stop": out.stop_request,
              "pitch_deg": round(math.degrees(self.pitch), 1)}
        if self.cmd is not None:
            st["a_in"], st["kappa_in"] = round(self.cmd[0].accel, 2), round(self.cmd[0].curvature, 4)
        self.status_pub.publish(String(data=json.dumps(st)))
        self.get_logger().debug(" ".join(f"{k}={v}" for k, v in st.items()))


def main():
    rclpy.init()
    node = ActuationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
