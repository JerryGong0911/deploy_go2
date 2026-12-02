"""RealSense depth node: reads depth with pyrealsense2 and publishes the
preprocessed depth (depth_preprocess.py, sensor_msgs/Image 32FC1) at
publish_rate (10 Hz).

The capture thread pulls every frame at the camera frame rate and runs the
librealsense post-processing filters on it (the temporal filter needs
consecutive frames); the publish timer takes the newest filtered frame and
never publishes the same frame twice. pyrealsense2 releases the GIL while
waiting for frames and filtering, so the thread does not stall the timer.
"""

import array
import dataclasses
import sys
import threading

import numpy as np
import pyrealsense2 as rs
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

from go2_depth_camera.depth_preprocess import DepthPreprocessConfig, preprocess_depth

try:
    from rclpy.executors import ExternalShutdownException
except ImportError:  # Foxy
    class ExternalShutdownException(Exception):
        pass


class RealSenseDepthNode(Node):

    def __init__(self):
        super().__init__('realsense_depth')

        # --- camera ---
        serial_no = self.declare_parameter('serial_no', '').value
        width = self.declare_parameter('width', 424).value
        height = self.declare_parameter('height', 240).value
        fps = self.declare_parameter('fps', 30).value
        spatial = self.declare_parameter('spatial_filter', False).value
        temporal = self.declare_parameter('temporal_filter', False).value
        hole_filling = self.declare_parameter('hole_filling_filter', True).value

        # --- preprocessing: one ROS parameter per DepthPreprocessConfig field ---
        self._cfg = DepthPreprocessConfig(**{
            f.name: self.declare_parameter(f.name, f.default).value
            for f in dataclasses.fields(DepthPreprocessConfig)})
        self._cfg.check_input_size(width, height)  # fail now, not at the first frame

        # --- output ---
        topic = self.declare_parameter('depth_topic', '/camera/depth/processed').value
        self._frame_id = self.declare_parameter(
            'frame_id', 'camera_depth_optical_frame').value
        rate = self.declare_parameter('publish_rate', 10.0).value
        if rate <= 0.0:
            raise ValueError('publish_rate must be > 0')

        config = rs.config()
        if serial_no:
            config.enable_device(serial_no)
        config.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
        self._pipeline = rs.pipeline()
        profile = self._pipeline.start(config)  # waits ~15 s if no camera, then raises
        device = profile.get_device()
        self._depth_scale = device.first_depth_sensor().get_depth_scale()
        self.get_logger().info(
            f'RealSense {device.get_info(rs.camera_info.name)} '
            f'(S/N {device.get_info(rs.camera_info.serial_number)}): '
            f'depth {width}x{height}@{fps}, scale {self._depth_scale:g} m')

        # Recommended librealsense order: spatial -> temporal -> hole filling.
        self._filters = []
        if spatial:
            self._filters.append(rs.spatial_filter())
        if temporal:
            self._filters.append(rs.temporal_filter())
        if hole_filling:
            self._filters.append(rs.hole_filling_filter())

        self._pub = self.create_publisher(Image, topic, 1)
        c = self._cfg
        self.get_logger().info(
            f'Publishing {c.out_width}x{c.out_height} depth ({c.interpolation}, '
            f'clip [{c.near_clip:.2f}, {c.far_clip:.2f}] m'
            f'{", normalized" if c.normalize else ""}) on {topic} at {rate:.1f} Hz')

        self._lock = threading.Lock()
        self._latest = None      # (stamp, raw z16 array), guarded by _lock
        self._latest_seq = 0     # guarded by _lock
        self._published_seq = 0  # publish timer only

        self._timer = self.create_timer(1.0 / rate, self._publish_latest)
        self._running = True
        self._thread = threading.Thread(target=self._capture_loop, daemon=True)
        self._thread.start()

    def _capture_loop(self):
        while self._running:
            try:
                ok, frames = self._pipeline.try_wait_for_frames(1000)
                if not ok:
                    self.get_logger().warn(
                        'No frame from the RealSense for 1 s', throttle_duration_sec=2.0)
                    continue
                stamp = self.get_clock().now()
                depth = frames.get_depth_frame()
                if not depth:
                    continue
                for f in self._filters:
                    depth = f.process(depth)
                raw = np.asanyarray(depth.get_data()).copy()  # release the frame
                with self._lock:
                    self._latest = (stamp, raw)
                    self._latest_seq += 1
            except Exception as e:  # noqa: BLE001 - keep capturing
                if self._running:
                    self.get_logger().error(
                        f'RealSense capture failed: {e}', throttle_duration_sec=2.0)

    def _publish_latest(self):
        with self._lock:
            if self._latest_seq == self._published_seq:
                self.get_logger().warn(
                    'No new depth frame, skipping', throttle_duration_sec=2.0)
                return
            stamp, raw = self._latest
            self._published_seq = self._latest_seq

        try:
            # 0 stays 0 = invalid
            out = preprocess_depth(raw.astype(np.float32) * self._depth_scale, self._cfg)
            msg = Image()
            msg.header.stamp = stamp.to_msg()
            msg.header.frame_id = self._frame_id
            msg.height, msg.width = out.shape
            msg.encoding = '32FC1'
            msg.is_bigendian = sys.byteorder == 'big'
            msg.step = out.shape[1] * out.itemsize
            msg.data = array.array('B', out.tobytes())
            self._pub.publish(msg)
        except Exception as e:  # noqa: BLE001 - keep the timer alive
            self.get_logger().error(
                f'Depth processing failed: {e}', throttle_duration_sec=2.0)

    def destroy_node(self):
        self._running = False
        self._thread.join(timeout=2.0)
        try:
            self._pipeline.stop()
        except RuntimeError:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = RealSenseDepthNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
