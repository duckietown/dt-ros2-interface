#!/usr/bin/env python3

import asyncio
from asyncio import AbstractEventLoop
from typing import Optional

import rclpy
from duckietown_msgs.msg import DisplayFragment as DisplayFragmentMsg
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from dt_robot_utils import get_robot_name
from dtps import DTPSContext, context
from dtps_http import RawData
from duckietown_messages.actuators.display_fragment import DisplayFragment
from duckietown_messages.actuators.display_fragments import DisplayFragments
from duckietown_messages.geometry_2d.roi import ROI
from duckietown_messages.sensors.image import Image


class DisplayDriverNode(Node):
    """Bridges ROS 2 display fragments to the OLED display hardware driver (DTPS).

    ~/fragments (duckietown_msgs/DisplayFragment) -> actuator/display/<display_name>/fragments

    Each ROS message carries one fragment; the driver takes a list, so every message goes out
    as a one-element DisplayFragments.
    """

    def __init__(self):
        self._robot_name = get_robot_name()
        super().__init__("display_driver_node", namespace=f"/{self._robot_name}")
        # arguments
        self.declare_parameter("display_name", "interaction_plate")
        self._display_name = self.get_parameter("display_name").get_parameter_value().string_value
        # subscriber
        self._sub = self.create_subscription(DisplayFragmentMsg, "~/fragments", self.fragments_cb, 10)
        # dtps publisher
        self._fragments: Optional[DTPSContext] = None
        # event loop
        self._loop: Optional[AbstractEventLoop] = None
        self.get_logger().info(f"Initialized for display '{self._display_name}'.")

    def fragments_cb(self, msg: DisplayFragmentMsg):
        if self._loop is None or self._fragments is None:
            self.get_logger().warning(
                "Display driver not reachable yet, dropping a fragment.", throttle_duration_sec=5.0
            )
            return
        try:
            raw: RawData = self._to_rawdata(msg)
        except ValueError as e:
            # the driver's message types validate their fields (pydantic), e.g. the image
            # encoding must be one it can render; a bad fragment is dropped, not fatal
            self.get_logger().warning(
                f"Dropping a fragment the display driver cannot take: {e}", throttle_duration_sec=5.0
            )
            return
        # schedule the message for publishing on the asyncio loop
        asyncio.run_coroutine_threadsafe(self._publish(raw), self._loop)

    async def _publish(self, raw: RawData):
        # awaited here so that a failed DTPS request is logged instead of vanishing in a future nobody reads
        try:
            await self._fragments.publish(raw)
        except Exception as e:
            self.get_logger().error(
                f"Failed to send a fragment to the display driver: {e}", throttle_duration_sec=5.0
            )

    @staticmethod
    def _to_rawdata(msg: DisplayFragmentMsg) -> RawData:
        return DisplayFragments(
            fragments=[
                DisplayFragment(
                    name=msg.id,
                    region=int(msg.region),
                    page=int(msg.page),
                    content=Image(
                        width=int(msg.data.width),
                        height=int(msg.data.height),
                        encoding=msg.data.encoding,
                        is_bigendian=bool(msg.data.is_bigendian),
                        step=int(msg.data.step),
                        data=bytes(msg.data.data),
                    ),
                    location=ROI(
                        x=int(msg.location.x_offset),
                        y=int(msg.location.y_offset),
                        width=int(msg.location.width),
                        height=int(msg.location.height),
                    ),
                    z=int(msg.z),
                    ttl=int(msg.ttl),
                )
            ]
        ).to_rawdata()

    async def worker(self):
        try:
            switchboard = (await context("switchboard")).navigate(self._robot_name)
            path = f"actuator/display/{self._display_name}/fragments"
            self.get_logger().info(f"Waiting for the display driver on '{path}'...")
            self._fragments = await (switchboard / "actuator" / "display" / self._display_name / "fragments").until_ready()
            self.get_logger().info(f"Bridging '{path}'.")
            await self.join()
        except Exception as e:
            self.get_logger().error(f"Failed to navigate the display context: {e}")

    async def join(self):
        while rclpy.ok():
            await asyncio.sleep(1)

    def spin(self):
        # ROS 2 callbacks and the asyncio loop share one thread, same as the LED driver
        self._loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self._loop)
        worker_task = self._loop.create_task(self.worker())
        executor = SingleThreadedExecutor()
        executor.add_node(self)
        try:
            while rclpy.ok():
                executor.spin_once(timeout_sec=0.01)
                if not worker_task.done():
                    try:
                        self._loop.run_until_complete(asyncio.sleep(0.01))
                    except Exception as e:
                        self.get_logger().error(f"Error in asyncio loop: {e}")
                        break
                else:
                    try:
                        worker_task.result()
                    except Exception as e:
                        self.get_logger().error(f"Worker task failed: {e}")
                    break
        except KeyboardInterrupt:
            self.get_logger().info("Shutting down due to keyboard interrupt")
        finally:
            if not worker_task.done():
                worker_task.cancel()
                try:
                    self._loop.run_until_complete(worker_task)
                except asyncio.CancelledError:
                    pass
            executor.remove_node(self)
            self._loop.close()


def main(args=None):
    rclpy.init(args=args)
    node = DisplayDriverNode()
    node.spin()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
