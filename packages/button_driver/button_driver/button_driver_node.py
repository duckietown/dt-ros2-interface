#!/usr/bin/env python3

import asyncio
from threading import Thread

import rclpy
from duckietown_msgs.msg import ButtonEvent as ROSButtonEvent
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node as ROS2Node

from dt_robot_utils import get_robot_name
from dtps import context
from dtps.ergo_ui import ContextConfig
from dtps_http import RawData
from duckietown_messages.sensors.button_event import ButtonEvent
from duckietown_messages.utils.exceptions import DataDecodingError


class ButtonDriverNode(ROS2Node):
    """Bridges the power button hardware driver (DTPS) to ROS 2.

    sensor/power_button/<button_name>/event -> ~/event (duckietown_msgs/ButtonEvent)

    The event codes are shared by the two sides (0 nothing, 1 single click, 3 held 3 s,
    10 held 10 s), so the value is passed through as is.
    """

    def __init__(self):
        self._robot_name = get_robot_name()
        super().__init__("button_driver_node", namespace=f"/{self._robot_name}")
        # arguments
        self.declare_parameter("button_name", "interaction_plate")
        self._button_name = self.get_parameter("button_name").get_parameter_value().string_value
        # publisher
        self._pub = self.create_publisher(ROSButtonEvent, "~/event", 1)
        self.get_logger().info(f"Initialized for button '{self._button_name}'.")

    async def publish(self, data: RawData):
        try:
            event: ButtonEvent = ButtonEvent.from_rawdata(data)
        except DataDecodingError as e:
            self.get_logger().error(f"Failed to decode an incoming button event: {e.message}")
            return
        self._pub.publish(ROSButtonEvent(event=int(event.type)))

    async def _bridge(self):
        switchboard = (await context("switchboard")).navigate(self._robot_name)
        path = f"sensor/power_button/{self._button_name}/event"
        self.get_logger().info(f"Waiting for the button driver on '{path}'...")
        queue = await (switchboard / "sensor" / "power_button" / self._button_name / "event").until_ready()
        self.get_logger().info(f"Bridging '{path}'.")
        # a patient subscription reconnects when the driver restarts; a plain one goes quiet for good
        await queue.configure(ContextConfig(patient=True)).subscribe(self.publish)

    async def worker(self):
        """Keep the bridge up until ROS shuts down, even when the driver never shows up."""
        bridge = asyncio.ensure_future(self._bridge())
        try:
            while rclpy.ok():
                if bridge.done():
                    # surfaces a failure to reach the driver; a finished bridge just keeps its subscription
                    bridge.result()
                await asyncio.sleep(0.5)
        except Exception as e:
            self.get_logger().error(f"Failed to navigate the button context: {e}")
        finally:
            if not bridge.done():
                bridge.cancel()
                await asyncio.gather(bridge, return_exceptions=True)

    def spin(self):
        executor = SingleThreadedExecutor()
        executor.add_node(self)
        spin_thread = Thread(target=executor.spin, daemon=True)
        spin_thread.start()

        try:
            asyncio.run(self.worker())
        except RuntimeError:
            if rclpy.ok():
                self.get_logger().error("An error occurred while running the event loop")
                raise
        finally:
            shutdown_ok = executor.shutdown(1)
            if not shutdown_ok:
                self.get_logger().warning("ROS2 executor did not shut down within 1 second.")
            spin_thread.join(timeout=1)
            if spin_thread.is_alive():
                self.get_logger().warning("ROS2 executor thread is still running; skipping node destruction.")
            else:
                self.destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ButtonDriverNode()
    try:
        node.spin()
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
