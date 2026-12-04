"""Publish color frames from an OAK-D Lite over ROS 2."""

import threading

import depthai as dai
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image


class OakImageNode(Node):
    def __init__(self) -> None:
        super().__init__("oak_image_node")
        self.declare_parameter("topic", "/oak/rgb/image_raw")
        self.declare_parameter("depth_topic", "/oak/stereo/depth")
        self.declare_parameter("frame_id", "oak_rgb_camera_optical_frame")
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("fps", 15.0)
        self._frame_id = str(self.get_parameter("frame_id").value)
        self._bridge = CvBridge()
        self._publisher = self.create_publisher(Image, str(self.get_parameter("topic").value), 2)
        self._depth_publisher = self.create_publisher(Image, str(self.get_parameter("depth_topic").value), 2)
        self._stop = threading.Event()
        self._worker = threading.Thread(target=self._capture, daemon=True)
        self._worker.start()

    def _capture(self) -> None:
        try:
            pipeline = dai.Pipeline()
            camera = pipeline.create(dai.node.ColorCamera)
            camera.setPreviewSize(int(self.get_parameter("width").value), int(self.get_parameter("height").value))
            camera.setFps(float(self.get_parameter("fps").value))
            camera.setInterleaved(False)
            camera.setColorOrder(dai.ColorCameraProperties.ColorOrder.BGR)
            output = pipeline.create(dai.node.XLinkOut)
            output.setStreamName("rgb")
            camera.preview.link(output.input)

            left = pipeline.create(dai.node.MonoCamera)
            right = pipeline.create(dai.node.MonoCamera)
            left.setBoardSocket(dai.CameraBoardSocket.LEFT)
            right.setBoardSocket(dai.CameraBoardSocket.RIGHT)
            left.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
            right.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
            stereo = pipeline.create(dai.node.StereoDepth)
            stereo.setDepthAlign(dai.CameraBoardSocket.RGB)
            stereo.setOutputSize(int(self.get_parameter("width").value), int(self.get_parameter("height").value))
            left.out.link(stereo.left)
            right.out.link(stereo.right)
            depth_output = pipeline.create(dai.node.XLinkOut)
            depth_output.setStreamName("depth")
            stereo.depth.link(depth_output.input)

            with dai.Device(pipeline) as device:
                queue = device.getOutputQueue(name="rgb", maxSize=2, blocking=False)
                depth_queue = device.getOutputQueue(name="depth", maxSize=2, blocking=False)
                self.get_logger().info("OAK-D Lite RGB and aligned depth streams started")
                while not self._stop.is_set():
                    frame_msg = queue.tryGet()
                    if frame_msg is not None:
                        image = self._bridge.cv2_to_imgmsg(frame_msg.getCvFrame(), encoding="bgr8")
                        image.header.stamp = self.get_clock().now().to_msg()
                        image.header.frame_id = self._frame_id
                        self._publisher.publish(image)
                    depth_msg = depth_queue.tryGet()
                    if depth_msg is not None:
                        depth = self._bridge.cv2_to_imgmsg(depth_msg.getFrame(), encoding="16UC1")
                        depth.header.stamp = self.get_clock().now().to_msg()
                        depth.header.frame_id = self._frame_id
                        self._depth_publisher.publish(depth)
                    if frame_msg is None and depth_msg is None:
                        self._stop.wait(0.005)
        except Exception as exc:
            if not self._stop.is_set():
                self.get_logger().error(f"OAK-D Lite camera failed: {exc}")

    def destroy_node(self) -> bool:
        self._stop.set()
        if self._worker.is_alive():
            self._worker.join(timeout=3.0)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OakImageNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
