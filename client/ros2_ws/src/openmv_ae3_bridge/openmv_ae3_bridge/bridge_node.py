#!/usr/bin/env python3
"""ROS 2 Jazzy bridge for the OpenMV AE3 wrist camera.

Connects to one camera over TCP and republishes every stream as standard
``sensor_msgs`` so ``ros2 bag record`` can capture an RL training set directly.

Run two instances (one per wrist) with different ``camera_id`` parameters; see
``launch/dual_camera.launch.py``.

Timestamps
----------
By default message stamps are reconstructed from the *device* microsecond clock
plus a fixed offset estimated at connect time. This preserves the true relative
timing between an image and the IMU samples around it, which arrival-time
stamping destroys -- and that alignment is exactly what a policy learns from.
Set ``timestamp_mode:=arrival`` to stamp on receipt instead.
"""

from __future__ import annotations

import json
import math
import threading

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, Imu, PointCloud2, PointField
from std_msgs.msg import Header, Int16MultiArray, MultiArrayDimension, String

from . import net
from . import protocol as P


def _quat_from_rpy(roll: float, pitch: float, yaw: float):
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,   # x
        cr * sp * cy + sr * cp * sy,   # y
        cr * cp * sy - sr * sp * cy,   # z
        cr * cp * cy + sr * sp * sy,   # w
    )


class Ae3Bridge(Node):

    def __init__(self):
        super().__init__("openmv_ae3_bridge")

        # -- parameters -----------------------------------------------------
        self.declare_parameter("camera_id", "left")
        self.declare_parameter("host", "")          # "" -> UDP discovery
        self.declare_parameter("port", net.DEFAULT_TCP_PORT)
        self.declare_parameter("discovery_timeout", 10.0)
        self.declare_parameter("frame_prefix", "")  # default: "<camera_id>_"
        self.declare_parameter("timestamp_mode", "device")  # device | arrival

        self.declare_parameter("publish_image", True)
        self.declare_parameter("publish_compressed", True)
        self.declare_parameter("publish_overlay", True)
        self.declare_parameter("publish_depth", True)
        self.declare_parameter("publish_depth_points", True)
        self.declare_parameter("publish_imu", True)
        self.declare_parameter("publish_audio", False)
        self.declare_parameter("publish_tags", False)

        # Applied to the camera as a CONTROL message once connected, so the
        # ROS side is the single place these get configured.
        self.declare_parameter("apply_config_on_connect", True)
        self.declare_parameter("apriltag_families", ["TAG36H11"])
        self.declare_parameter("apriltag_size_m", 0.035)
        self.declare_parameter("apriltag_every_n", 2)
        self.declare_parameter("image_encoding", "")   # ""=leave, raw | jpeg
        self.declare_parameter("jpeg_quality", 50)

        self.declare_parameter("tof_fov_deg", 45.0)
        self.declare_parameter("rgb565_byteswap_override", False)

        # Intrinsics. Zeros mean "uncalibrated" -- run camera_calibration and
        # paste the real values in before using tag poses quantitatively.
        self.declare_parameter("camera_matrix", [0.0] * 9)
        self.declare_parameter("distortion_coeffs", [0.0] * 5)

        self.declare_parameter("qos_reliability", "reliable")  # reliable|best_effort
        self.declare_parameter("qos_depth", 10)

        self.camera_id = self.get_parameter("camera_id").value
        if self.camera_id not in ("left", "right"):
            self.get_logger().warning(
                f"camera_id={self.camera_id!r} is neither 'left' nor 'right'; "
                f"topics will still be namespaced under it."
            )
        prefix = self.get_parameter("frame_prefix").value or f"{self.camera_id}_"
        self.frame_optical = f"{prefix}camera_optical_frame"
        self.frame_tof = f"{prefix}tof_frame"
        self.frame_imu = f"{prefix}imu_frame"

        self.timestamp_mode = self.get_parameter("timestamp_mode").value
        self._clock_offset_ns: int | None = None

        # -- publishers -----------------------------------------------------
        ns = f"~/{self.camera_id}"
        qos = self._qos()
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST)

        self.pub_image = self.create_publisher(Image, f"{ns}/image_raw", qos)
        self.pub_compressed = self.create_publisher(
            CompressedImage, f"{ns}/image_raw/compressed", qos)
        self.pub_caminfo = self.create_publisher(
            CameraInfo, f"{ns}/camera_info", qos)
        self.pub_overlay = self.create_publisher(
            Image, f"{ns}/overlay/image_raw", qos)
        self.pub_depth = self.create_publisher(
            Image, f"{ns}/tof/image_raw", qos)
        self.pub_depth_color = self.create_publisher(
            Image, f"{ns}/tof/image_color", qos)
        self.pub_points = self.create_publisher(
            PointCloud2, f"{ns}/tof/points", qos)
        self.pub_imu = self.create_publisher(Imu, f"{ns}/imu/data", qos)
        self.pub_audio = self.create_publisher(
            Int16MultiArray, f"{ns}/audio", qos)
        self.pub_tags_json = self.create_publisher(
            String, f"{ns}/apriltags/detections", qos)
        self.pub_tags_poses = self.create_publisher(
            PoseArray, f"{ns}/apriltags/poses", qos)
        self.pub_stats = self.create_publisher(String, f"{ns}/stats", qos)
        self.pub_hello = self.create_publisher(String, f"{ns}/device_info", latched)

        # -- link thread ----------------------------------------------------
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._link_loop, daemon=True,
                                        name=f"ae3-{self.camera_id}")
        self._thread.start()

    # -- helpers ------------------------------------------------------------
    def _qos(self) -> QoSProfile:
        want = self.get_parameter("qos_reliability").value
        reliability = (ReliabilityPolicy.BEST_EFFORT
                       if want == "best_effort" else ReliabilityPolicy.RELIABLE)
        return QoSProfile(depth=int(self.get_parameter("qos_depth").value),
                          reliability=reliability,
                          history=HistoryPolicy.KEEP_LAST)

    def _stamp(self, device_us: int) -> Header:
        now = self.get_clock().now()
        if self.timestamp_mode == "device" and self._clock_offset_ns is not None:
            ns = device_us * 1000 + self._clock_offset_ns
            sec, nsec = divmod(ns, 1_000_000_000)
            header = Header()
            header.stamp.sec = int(sec)
            header.stamp.nanosec = int(nsec)
            return header
        header = Header()
        header.stamp = now.to_msg()
        return header

    def _header(self, device_us: int, frame_id: str) -> Header:
        header = self._stamp(device_us)
        header.frame_id = frame_id
        return header

    # -- link ---------------------------------------------------------------
    def _link_loop(self) -> None:
        net.run_forever(
            camera_id=self.camera_id,
            host=self.get_parameter("host").value or None,
            port=int(self.get_parameter("port").value),
            on_message=self._on_message,
            on_connect=self._on_connect,
            should_stop=self._stop.is_set,
            discovery_timeout=float(self.get_parameter("discovery_timeout").value),
        )

    def _on_connect(self, stream: net.MessageStream) -> None:
        self._clock_offset_ns = None
        if not self.get_parameter("apply_config_on_connect").value:
            return
        cmd = {
            "cmd": "set",
            "send_image": bool(self.get_parameter("publish_image").value),
            "send_overlay": bool(self.get_parameter("publish_overlay").value),
            "send_depth": bool(self.get_parameter("publish_depth").value),
            "send_imu": bool(self.get_parameter("publish_imu").value),
            "send_audio": bool(self.get_parameter("publish_audio").value),
            "send_tags": bool(self.get_parameter("publish_tags").value),
            "apriltag_families": list(self.get_parameter("apriltag_families").value),
            "apriltag_size_m": float(self.get_parameter("apriltag_size_m").value),
            "apriltag_every_n": int(self.get_parameter("apriltag_every_n").value),
        }
        encoding = self.get_parameter("image_encoding").value
        if encoding:
            cmd["image_encoding"] = encoding
            cmd["jpeg_quality"] = int(self.get_parameter("jpeg_quality").value)
        try:
            stream.send_control(cmd)
            self.get_logger().info(f"pushed stream config to the camera: {cmd}")
        except OSError as e:
            self.get_logger().warning(f"could not push stream config: {e}")

    def _on_message(self, msg: net.Message, stream: net.MessageStream) -> None:
        mt = msg.msg_type
        try:
            if mt == P.MSG_HELLO:
                self._handle_hello(msg)
            elif mt == P.MSG_IMAGE:
                self._handle_image(msg, self.pub_image, self.frame_optical,
                                   publish_info=True)
            elif mt == P.MSG_OVERLAY:
                if self.get_parameter("publish_overlay").value:
                    self._handle_image(msg, self.pub_overlay, self.frame_optical)
            elif mt == P.MSG_DEPTH_IMAGE:
                self._handle_image(msg, self.pub_depth_color, self.frame_tof)
            elif mt == P.MSG_DEPTH:
                self._handle_depth(msg)
            elif mt == P.MSG_IMU:
                self._handle_imu(msg)
            elif mt == P.MSG_AUDIO:
                self._handle_audio(msg)
            elif mt == P.MSG_TAGS:
                self._handle_tags(msg)
            elif mt == P.MSG_STATS:
                self.pub_stats.publish(String(data=bytes(msg.payload).decode()))
            elif mt == P.MSG_ACK:
                self.get_logger().debug(f"ack: {bytes(msg.payload).decode()}")
        except Exception as e:  # one bad frame must not drop the link
            self.get_logger().error(
                f"failed to handle {msg.name} message: {e}", throttle_duration_sec=5.0)

    def _handle_hello(self, msg: net.Message) -> None:
        info = P.decode_json(msg.payload)
        self.pub_hello.publish(String(data=json.dumps(info)))
        # Anchor the device clock to ROS time. Everything after this is stamped
        # device_us + offset, so relative timing survives network jitter.
        device_us = info.get("device_timestamp_us", msg.header.timestamp_us)
        self._clock_offset_ns = self.get_clock().now().nanoseconds - device_us * 1000
        self.get_logger().info(
            f"camera {info.get('camera_id')} on robot {info.get('robot_id')}: "
            f"{info.get('image', {})}"
        )

    def _handle_image(self, msg: net.Message, publisher, frame_id: str,
                      publish_info: bool = False) -> None:
        if publisher is self.pub_image and not self.get_parameter("publish_image").value:
            return
        img = P.decode_image(msg.payload)
        header = self._header(msg.header.timestamp_us, frame_id)

        if img.pixformat == P.PIX_JPEG:
            # Only the main image stream is ever JPEG; the overlay and depth
            # composites are always RGB565.
            if self.get_parameter("publish_compressed").value:
                out = CompressedImage()
                out.header = header
                out.format = "jpeg"
                out.data = bytes(img.data)
                self.pub_compressed.publish(out)
            if publish_info:
                self.pub_caminfo.publish(
                    self._camera_info(header, img.width, img.height))
            return

        byteswap = bool(self.get_parameter("rgb565_byteswap_override").value) ^ img.byteswapped

        out = Image()
        out.header = header
        out.width = img.width
        out.height = img.height
        out.is_bigendian = 0
        if img.pixformat == P.PIX_RGB565:
            rgb = P.rgb565_to_rgb8(img.data, img.width, img.height, byteswap)
            out.encoding = "rgb8"
            out.step = img.width * 3
            out.data = rgb.tobytes()
        elif img.pixformat == P.PIX_GRAYSCALE:
            out.encoding = "mono8"
            out.step = img.width
            out.data = bytes(img.data)
        elif img.pixformat == P.PIX_BAYER:
            # Pass the CFA through untouched; let image_proc debayer it so no
            # information is lost here.
            out.encoding = "bayer_grbg8"
            out.step = img.width
            out.data = bytes(img.data)
        else:
            self.get_logger().warning(
                f"unhandled pixel format {img.pixformat}", throttle_duration_sec=10.0)
            return
        publisher.publish(out)

        if publish_info:
            self.pub_caminfo.publish(self._camera_info(header, img.width, img.height))

    def _camera_info(self, header: Header, width: int, height: int) -> CameraInfo:
        info = CameraInfo()
        info.header = header
        info.width = width
        info.height = height
        k = list(self.get_parameter("camera_matrix").value)
        d = list(self.get_parameter("distortion_coeffs").value)
        if len(k) == 9 and any(k):
            info.k = k
            info.p = [k[0], 0.0, k[2], 0.0, 0.0, k[4], k[5], 0.0, 0.0, 0.0, 1.0, 0.0]
            info.distortion_model = "plumb_bob"
            info.d = d
        else:
            # Leave K zeroed: an invented focal length would silently corrupt
            # any downstream metric computation.
            info.distortion_model = ""
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        return info

    def _handle_depth(self, msg: net.Message) -> None:
        if not self.get_parameter("publish_depth").value:
            return
        depth = P.decode_depth(msg.payload)
        header = self._header(msg.header.timestamp_us, self.frame_tof)

        metres = np.asarray(depth.depth_mm, dtype=np.float32) / 1000.0
        # 0 mm means "no return", which is NaN in the ROS depth convention --
        # publishing it as 0.0 would read as an obstacle touching the lens.
        metres[metres <= 0.0] = np.nan
        grid = metres.reshape(depth.rows, depth.cols)

        out = Image()
        out.header = header
        out.width = depth.cols
        out.height = depth.rows
        out.encoding = "32FC1"
        out.is_bigendian = 0
        out.step = depth.cols * 4
        out.data = grid.tobytes()
        self.pub_depth.publish(out)

        if self.get_parameter("publish_depth_points").value:
            self.pub_points.publish(self._depth_cloud(header, grid))

    def _depth_cloud(self, header: Header, grid: np.ndarray) -> PointCloud2:
        """Back-project the 8x8 zones through a symmetric pinhole model.

        The VL53L8CX zone centres are evenly spaced in angle across the
        configured FoV; this is a zone-centre approximation, not a calibrated
        projection.
        """
        rows, cols = grid.shape
        fov = math.radians(float(self.get_parameter("tof_fov_deg").value))
        # Angle of each zone centre, +x right, +y down, +z forward (optical).
        ax = (np.arange(cols) - (cols - 1) / 2.0) * (fov / cols)
        ay = (np.arange(rows) - (rows - 1) / 2.0) * (fov / rows)
        tx = np.tan(ax)[None, :]
        ty = np.tan(ay)[:, None]

        z = grid
        pts = np.stack([z * tx, z * ty, z], axis=-1).reshape(-1, 3).astype(np.float32)
        pts = pts[np.isfinite(pts).all(axis=1)]

        cloud = PointCloud2()
        cloud.header = header
        cloud.height = 1
        cloud.width = pts.shape[0]
        cloud.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        cloud.is_bigendian = False
        cloud.point_step = 12
        cloud.row_step = 12 * cloud.width
        cloud.is_dense = True
        cloud.data = pts.tobytes()
        return cloud

    def _handle_imu(self, msg: net.Message) -> None:
        if not self.get_parameter("publish_imu").value:
            return
        data = P.decode_imu(msg.payload, msg.header.flags)
        if not data.si_units:
            ax, ay, az = (v * 9.80665e-3 for v in data.accel)
            gx, gy, gz = (v * math.radians(1.0) * 1e-3 for v in data.gyro)
        else:
            ax, ay, az = data.accel
            gx, gy, gz = data.gyro

        out = Imu()
        out.header = self._header(msg.header.timestamp_us, self.frame_imu)
        out.linear_acceleration.x = float(ax)
        out.linear_acceleration.y = float(ay)
        out.linear_acceleration.z = float(az)
        out.angular_velocity.x = float(gx)
        out.angular_velocity.y = float(gy)
        out.angular_velocity.z = float(gz)
        # The LSM6DSM has no magnetometer, so there is no absolute orientation
        # to report. -1 in element 0 is the ROS convention for "no estimate".
        out.orientation_covariance[0] = -1.0
        self.pub_imu.publish(out)

    def _handle_audio(self, msg: net.Message) -> None:
        if not self.get_parameter("publish_audio").value:
            return
        audio = P.decode_audio(msg.payload)
        samples = np.frombuffer(audio.pcm, dtype="<i2")
        out = Int16MultiArray()
        frames = len(samples) // max(1, audio.channels)
        out.layout.dim = [
            MultiArrayDimension(label="frame", size=frames,
                                stride=len(samples)),
            MultiArrayDimension(label="channel", size=audio.channels,
                                stride=audio.channels),
        ]
        out.data = samples.tolist()
        self.pub_audio.publish(out)

    def _handle_tags(self, msg: net.Message) -> None:
        if not self.get_parameter("publish_tags").value:
            return
        obj = P.decode_json(msg.payload)
        header = self._header(msg.header.timestamp_us, self.frame_optical)
        self.pub_tags_json.publish(String(data=json.dumps(obj)))

        tag_size = float(obj.get("tag_size_m")
                         or self.get_parameter("apriltag_size_m").value)
        poses = PoseArray()
        poses.header = header
        for tag in obj.get("tags", []):
            tx, ty, tz = tag.get("translation_tagwidths", (0.0, 0.0, 0.0))
            roll, pitch, yaw = tag.get("rotation_rpy", (0.0, 0.0, 0.0))
            pose = Pose()
            # The library reports translation in units of tag widths.
            pose.position.x = float(tx) * tag_size
            pose.position.y = float(ty) * tag_size
            pose.position.z = float(tz) * tag_size
            qx, qy, qz, qw = _quat_from_rpy(roll, pitch, yaw)
            pose.orientation.x, pose.orientation.y = qx, qy
            pose.orientation.z, pose.orientation.w = qz, qw
            poses.poses.append(pose)
        self.pub_tags_poses.publish(poses)

    def destroy_node(self):
        self._stop.set()
        return super().destroy_node()


def main(argv=None) -> None:
    rclpy.init(args=argv)
    node = Ae3Bridge()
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
