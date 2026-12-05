#!/usr/bin/env python3
"""Drive a DUPE-Sim robot from a scenario file, scheduled on simulation time.

Sequence: wait (wall clock) until the bridge subscribes to cmd_vel and the robot exists
in Gazebo -> wait a settle period -> unpause the world -> publish the piecewise-constant
commands of the scenario against SIM time -> stop the robot and exit at `duration`.

Starting from a paused world and timing on sim time removes start-up jitter, so the same
scenario and seed give (nearly) the same trajectory.

Scenario YAML:
  name: circle_climb
  duration: 60.0           # s of sim time
  segments:                # each holds from t until the next segment
    - {t: 0.0, v: 0.0, w: 0.0}
    - {t: 2.0, v: 0.5, w: 0.0}

Navigation scenarios have `goals:` instead of `segments:`: the driver then only unpauses
the world and ends the run at `duration`, or 2 s after the planner reports "done" on
/<robot>/nav_status; the planner (dupe_sim_planning) drives the robot.
"""
import subprocess
import time

import rclpy
import yaml
from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_msgs.msg import String


class ScenarioDriver(Node):
    def __init__(self):
        super().__init__("scenario_driver")
        self.robot = self.declare_parameter("robot", "ugv_01").value
        self.world = self.declare_parameter("world", "dupe_terrain").value
        path = self.declare_parameter("scenario", "").value
        self.rate_hz = float(self.declare_parameter("rate_hz", 50.0).value)
        self.settle_s = float(self.declare_parameter("settle_s", 3.0).value)

        with open(path) as f:
            sc = yaml.safe_load(f)
        self.name = sc.get("name", path)
        self.duration = float(sc["duration"])
        self.segments = sorted(sc.get("segments", []), key=lambda s: float(s["t"]))
        self.nav = not self.segments and bool(sc.get("goals"))
        self.nav_done_t = None
        if self.nav:
            self.create_subscription(String, f"/{self.robot}/nav_status", self.on_status, 10)

        self.pub = self.create_publisher(Twist, f"/{self.robot}/cmd_vel", 10)
        self.done = False
        self.t0 = None
        self.ready_since = None
        self.wait_timer = self.create_timer(
            0.5, self.wait_tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.drive_timer = None
        what = (f"{len(sc['goals'])} goals (planner drives)" if self.nav
                else f"{len(self.segments)} segments")
        self.get_logger().info(f"scenario '{self.name}' loaded, {what}, "
                               f"{self.duration:.1f} s; waiting for Gazebo and the bridge")

    def on_status(self, msg):
        if msg.data == "done" and self.nav_done_t is None:
            self.nav_done_t = self.get_clock().now()
            self.get_logger().info("planner reports all goals reached")

    # --- start-up -------------------------------------------------------------------
    def robot_in_gazebo(self):
        try:
            out = subprocess.run(["gz", "topic", "-l"], capture_output=True, text=True,
                                 timeout=5).stdout
        except subprocess.TimeoutExpired:
            return False
        return f"/model/{self.robot}/odometry_ground_truth" in out

    def unpause(self):
        cmd = ["gz", "service", "-s", f"/world/{self.world}/control",
               "--reqtype", "gz.msgs.WorldControl", "--reptype", "gz.msgs.Boolean",
               "--timeout", "5000", "--req", "pause: false"]
        r = subprocess.run(cmd, capture_output=True, text=True)
        return "data: true" in r.stdout

    def wait_tick(self):
        ready = self.pub.get_subscription_count() > 0 and self.robot_in_gazebo()
        if not ready:
            self.ready_since = None
            return
        if self.ready_since is None:
            self.ready_since = time.monotonic()
            self.get_logger().info(f"robot and bridge ready; settling {self.settle_s:.0f} s")
            return
        if time.monotonic() - self.ready_since < self.settle_s:
            return
        self.wait_timer.cancel()
        if not self.unpause():
            self.get_logger().error("could not unpause the world; is its name correct?")
            self.done = True
            return
        self.get_logger().info("world unpaused; scenario running on sim time")
        self.drive_timer = self.create_timer(1.0 / self.rate_hz, self.drive_tick)

    # --- driving --------------------------------------------------------------------
    def command_at(self, t):
        if not self.segments:
            return 0.0, 0.0
        cmd = self.segments[0]
        for seg in self.segments:
            if float(seg["t"]) <= t:
                cmd = seg
            else:
                break
        return float(cmd.get("v", 0.0)), float(cmd.get("w", 0.0))

    def drive_tick(self):
        now = self.get_clock().now()
        if self.t0 is None:
            self.t0 = now
        t = (now - self.t0).nanoseconds * 1e-9
        msg = Twist()
        nav_over = (self.nav_done_t is not None
                    and (now - self.nav_done_t).nanoseconds * 1e-9 >= 2.0)
        if t >= self.duration or nav_over:
            self.pub.publish(msg)  # stop
            self.get_logger().info(f"scenario finished at sim t = {t:.2f} s")
            self.drive_timer.cancel()
            self.done = True
            return
        if self.nav:
            return             # the planner publishes cmd_vel
        msg.linear.x, msg.angular.z = self.command_at(t)
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ScenarioDriver()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
        # give the final stop command time to reach Gazebo
        end = time.monotonic() + 0.5
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
