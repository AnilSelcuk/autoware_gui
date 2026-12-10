#!/usr/bin/env python3
"""Background rclpy node that publishes geometry_msgs/PoseStamped goals to
Autoware's Rough Goal topic ('/rviz/routing/rough_goal', confirmed from
autoware_adapi_adaptors/routing_adaptor.cpp + rviz_adaptors.launch.xml remap).

Runs its own rclpy executor in a daemon thread so it can live alongside a
PyQt event loop without blocking the GUI.
"""
import math
import threading


ROUGH_GOAL_TOPIC = "/rviz/routing/rough_goal"


def yaw_to_quaternion(yaw_rad):
    return {"x": 0.0, "y": 0.0, "z": math.sin(yaw_rad / 2.0), "w": math.cos(yaw_rad / 2.0)}


class RoughGoalPublisher:
    """Lazily imports rclpy so this module can be imported even before the
    ROS2 environment is sourced on sys.path."""

    def __init__(self, node_name="autoware_gui_rough_goal"):
        self._node_name = node_name
        self._node = None
        self._pub = None
        self._thread = None
        self._rclpy = None
        self._ready = threading.Event()
        self._lock = threading.Lock()

    def start(self):
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        self._ready.wait(timeout=10)

    def _run(self):
        import rclpy
        from rclpy.node import Node
        from geometry_msgs.msg import PoseStamped

        self._rclpy = rclpy
        self._PoseStamped = PoseStamped
        rclpy.init(args=None)
        self._node = rclpy.create_node(self._node_name)
        self._pub = self._node.create_publisher(PoseStamped, ROUGH_GOAL_TOPIC, 3)
        self._ready.set()
        rclpy.spin(self._node)

    def publish_goal(self, x, y, z, yaw_rad, frame_id="map"):
        if self._pub is None:
            raise RuntimeError("RoughGoalPublisher not started yet")
        with self._lock:
            msg = self._PoseStamped()
            msg.header.frame_id = frame_id
            msg.header.stamp = self._node.get_clock().now().to_msg()
            msg.pose.position.x = float(x)
            msg.pose.position.y = float(y)
            msg.pose.position.z = float(z)
            q = yaw_to_quaternion(yaw_rad)
            msg.pose.orientation.x = q["x"]
            msg.pose.orientation.y = q["y"]
            msg.pose.orientation.z = q["z"]
            msg.pose.orientation.w = q["w"]
            self._pub.publish(msg)
        return msg

    def shutdown(self):
        # rclpy.shutdown() makes the background spin() call return; destroying
        # the node from this (different) thread before that races with spin(),
        # so shut the context down first and let the spin thread exit on its own.
        if self._rclpy is not None:
            try:
                self._rclpy.shutdown()
            except Exception:
                pass
        if self._thread is not None:
            self._thread.join(timeout=2)


if __name__ == "__main__":
    # Manual smoke test: publish one goal and exit.
    import time
    pub = RoughGoalPublisher()
    pub.start()
    msg = pub.publish_goal(x=8.46, y=19.33, z=0.0, yaw_rad=math.radians(-112.9))
    print("published:", msg)
    time.sleep(1)
    pub.shutdown()
