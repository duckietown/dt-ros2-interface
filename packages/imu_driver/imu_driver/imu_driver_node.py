#!/usr/bin/env python3

import asyncio
from threading import Thread
from typing import Optional

import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Quaternion, Vector3
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node as ROS2Node
from sensor_msgs.msg import Imu as ROSImu
from sensor_msgs.msg import Temperature as ROSTemperature
from std_msgs.msg import Header

from dt_robot_utils import get_robot_name
from dtps import context
from dtps.ergo_ui import ContextConfig
from dtps_http import RawData
from duckietown_messages.sensors.imu import Imu
from duckietown_messages.sensors.temperature import Temperature
from duckietown_messages.utils.exceptions import DataDecodingError


class IMUNode(ROS2Node):
    """Bridges the IMU hardware driver (DTPS) to ROS 2.

    DTPS queue                          ROS 2 topic
    sensor/imu/<imu_name>/all        -> ~/raw          (sensor_msgs/Imu), every reading
                                     -> ~/data         (sensor_msgs/Imu), only readings that carry an orientation
    sensor/imu/<imu_name>/temperature-> ~/temperature  (sensor_msgs/Temperature)

    The two queues are waited for independently: a driver that never exposes a temperature
    (the Duckiedrone's, for one) must not hold the IMU readings back.
    """

    def __init__(self):
        self._robot_name = get_robot_name()
        super().__init__("imu_node", namespace=f"/{self._robot_name}")
        # arguments
        self.declare_parameter("imu_name", "base")
        self._imu_name = self.get_parameter("imu_name").get_parameter_value().string_value
        # publishers
        self._pub_raw = self.create_publisher(ROSImu, "~/raw", 10)
        self._pub_data = self.create_publisher(ROSImu, "~/data", 10)
        self._pub_temperature = self.create_publisher(ROSTemperature, "~/temperature", 10)
        self.get_logger().info(f"Initialized for IMU '{self._imu_name}'.")

    async def _publish_imu(self, data: RawData):
        try:
            imu: Imu = Imu.from_rawdata(data)
        except DataDecodingError as e:
            self.get_logger().error(f"Failed to decode an incoming IMU message: {e.message}")
            return
        msg = ROSImu(header=self._header_from_driver(imu.header))
        if imu.linear_acceleration is not None:
            msg.linear_acceleration = Vector3(
                x=float(imu.linear_acceleration.x),
                y=float(imu.linear_acceleration.y),
                z=float(imu.linear_acceleration.z),
            )
        if imu.angular_velocity is not None:
            msg.angular_velocity = Vector3(
                x=float(imu.angular_velocity.x),
                y=float(imu.angular_velocity.y),
                z=float(imu.angular_velocity.z),
            )
        self._copy_covariance(imu.linear_acceleration_covariance, msg.linear_acceleration_covariance)
        self._copy_covariance(imu.angular_velocity_covariance, msg.angular_velocity_covariance)
        self._pub_raw.publish(msg)
        if imu.orientation is not None:
            msg.orientation = Quaternion(
                w=float(imu.orientation.w),
                x=float(imu.orientation.x),
                y=float(imu.orientation.y),
                z=float(imu.orientation.z),
            )
            self._copy_covariance(imu.orientation_covariance, msg.orientation_covariance)
            self._pub_data.publish(msg)

    async def _publish_temperature(self, data: RawData):
        try:
            temperature: Temperature = Temperature.from_rawdata(data)
        except DataDecodingError as e:
            self.get_logger().error(f"Failed to decode an incoming temperature message: {e.message}")
            return
        if temperature.data is None:
            return
        msg = ROSTemperature(
            header=self._header_from_driver(temperature.header),
            temperature=float(temperature.data),
            variance=0.0,
        )
        self._pub_temperature.publish(msg)

    @staticmethod
    def _copy_covariance(source, destination):
        # sensor_msgs/Imu wants exactly nine values; anything else means "unknown", which
        # the message spells as all zeros, so leave the default in place
        if source is None or len(source) != 9:
            return
        for i, value in enumerate(source):
            destination[i] = float(value)

    @staticmethod
    def _stamp_from_epoch(epoch_seconds: float) -> TimeMsg:
        sec = int(epoch_seconds)
        nanosec = int(round((epoch_seconds - sec) * 1e9))
        # rounding a fraction just under a second carries into the next one, and a
        # nanosec of 1e9 is out of contract even though it fits the field
        if nanosec >= 1_000_000_000:
            sec += 1
            nanosec -= 1_000_000_000
        return TimeMsg(sec=sec, nanosec=nanosec)

    def _header_from_driver(self, header) -> Header:
        """Stamp with the driver's read time when it gives one, our clock otherwise."""
        out = Header()
        timestamp = getattr(header, "timestamp", None)
        if timestamp is not None:
            out.stamp = self._stamp_from_epoch(timestamp)
        else:
            out.stamp = self.get_clock().now().to_msg()
        frame_id = getattr(header, "frame", None)
        if isinstance(frame_id, bytes):
            frame_id = frame_id.decode("utf-8", errors="ignore")
        out.frame_id = "" if frame_id is None else str(frame_id)
        return out

    async def _bridge(self, queue_name: str, callback):
        switchboard = (await context("switchboard")).navigate(self._robot_name)
        path = f"sensor/imu/{self._imu_name}/{queue_name}"
        self.get_logger().info(f"Waiting for the IMU driver on '{path}'...")
        queue = await (switchboard / "sensor" / "imu" / self._imu_name / queue_name).until_ready()
        self.get_logger().info(f"Bridging '{path}'.")
        await queue.configure(ContextConfig(patient=True)).subscribe(callback)
        await self.join()

    async def worker(self):
        try:
            await asyncio.gather(
                self._bridge("all", self._publish_imu),
                self._bridge("temperature", self._publish_temperature),
            )
        except Exception as e:
            self.get_logger().error(f"Failed to navigate the IMU context: {e}")

    async def join(self):
        while rclpy.ok():
            await asyncio.sleep(1)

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
    node = IMUNode()
    try:
        node.spin()
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
