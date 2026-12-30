import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

import cv2
import numpy as np

from cv_bridge import CvBridge

from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped

from message_filters import (
    Subscriber,
    ApproximateTimeSynchronizer
)

from tf2_ros import (
    Buffer,
    TransformListener,
    TransformException
)

from tf2_geometry_msgs import do_transform_point


class ObjectDetector(Node):

    def __init__(self):

        super().__init__('object_detector')

        self.bridge = CvBridge()

        self.camera_info = None

        self.declare_parameter('cube_size', 0.04)

        self.cube_size = (
            self.get_parameter('cube_size')
            .get_parameter_value()
            .double_value
        )

        self.camera_frame = 'camera_optical_frame'

        self.base_frame = 'panda_link0'

        # TF2
        self.tf_buffer = Buffer(node=self)

        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

        # Camera calibration
        self.info_subscriber = self.create_subscription(
            CameraInfo,
            '/camera/camera_info',
            self.camera_info_callback,
            qos_profile_sensor_data
        )

        # RGB subscriber
        self.rgb_subscriber = Subscriber(
            self,
            Image,
            '/camera/image',
            qos_profile=qos_profile_sensor_data
        )

        # Depth subscriber
        self.depth_subscriber = Subscriber(
            self,
            Image,
            '/camera/depth_image',
            qos_profile=qos_profile_sensor_data
        )

        # RGB-D synchronization
        self.synchronizer = ApproximateTimeSynchronizer(
            [
                self.rgb_subscriber,
                self.depth_subscriber
            ],
            queue_size=10,
            slop=0.05
        )

        self.synchronizer.registerCallback(
            self.image_callback
        )

        # Detected object coordinates
        self.object_publisher = self.create_publisher(
            PointStamped,
            '/perception/object_center',
            10
        )

        # Annotated detection image
        self.debug_publisher = self.create_publisher(
            Image,
            '/perception/debug_image',
            10
        )

        # NEW: Binary segmentation mask
        self.mask_publisher = self.create_publisher(
            Image,
            '/perception/segmentation_mask',
            10
        )

        # NEW: Four-panel perception dashboard
        self.dashboard_publisher = self.create_publisher(
            Image,
            '/perception/dashboard',
            5
        )

        self.get_logger().info(
            'RGB-D perception dashboard initialized'
        )


    def camera_info_callback(self, msg):

        self.camera_info = msg


    # Convert depth measurements into a colour map
    def colourize_depth(self, depth):

        near = 0.50
        far = 1.30

        valid = (
            np.isfinite(depth)
            & (depth > 0.05)
            & (depth < 3.0)
        )

        normalized = np.zeros(
            depth.shape,
            dtype=np.uint8
        )

        scaled = (
            (far - depth[valid]) /
            (far - near)
        )

        normalized[valid] = (
            np.clip(scaled, 0.0, 1.0) * 255
        ).astype(np.uint8)

        colourized = cv2.applyColorMap(
            normalized,
            cv2.COLORMAP_TURBO
        )

        # Invalid depth pixels are black
        colourized[~valid] = 0

        return colourized


    # Add a title to each dashboard panel
    def create_panel(
        self,
        image,
        title,
        is_mask=False
    ):

        panel_width = 480

        panel_height = 360

        header_height = 32

        if len(image.shape) == 2:

            image = cv2.cvtColor(
                image,
                cv2.COLOR_GRAY2BGR
            )

        interpolation = (
            cv2.INTER_NEAREST
            if is_mask
            else cv2.INTER_AREA
        )

        resized = cv2.resize(
            image,
            (panel_width, panel_height),
            interpolation=interpolation
        )

        panel = np.zeros(
            (
                panel_height + header_height,
                panel_width,
                3
            ),
            dtype=np.uint8
        )

        panel[header_height:, :] = resized

        panel[:header_height, :] = (
            35, 28, 22
        )

        cv2.putText(
            panel,
            title,
            (12, 22),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (255, 255, 255),
            1,
            cv2.LINE_AA
        )

        return panel


    # Publish ROS image messages
    def publish_image(
        self,
        publisher,
        image,
        header,
        encoding
    ):

        message = self.bridge.cv2_to_imgmsg(
            image,
            encoding=encoding
        )

        message.header = header

        publisher.publish(message)


    # Publish the visual perception outputs
    def publish_views(
        self,
        rgb,
        depth,
        mask,
        debug,
        header,
        status,
        details=''
    ):

        annotated = debug.copy()

        # Draw readable status information
        cv2.rectangle(
            annotated,
            (0, 0),
            (annotated.shape[1] - 1, 65),
            (25, 25, 25),
            -1
        )

        cv2.putText(
            annotated,
            status,
            (12, 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (100, 255, 100),
            2
        )

        if details:

            cv2.putText(
                annotated,
                details,
                (12, 52),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (255, 255, 255),
                1
            )

        # Publish annotated detection
        self.publish_image(
            self.debug_publisher,
            annotated,
            header,
            'bgr8'
        )

        # Publish actual binary segmentation mask
        self.publish_image(
            self.mask_publisher,
            mask,
            header,
            'mono8'
        )

        # Avoid unnecessary dashboard rendering
        # when nobody is viewing it.
        if (
            self.dashboard_publisher
            .get_subscription_count() == 0
        ):

            return

        depth_colour = self.colourize_depth(
            depth
        )

        rgb_panel = self.create_panel(
            rgb,
            'RGB CAMERA'
        )

        mask_panel = self.create_panel(
            mask,
            'HSV SEGMENTATION MASK',
            is_mask=True
        )

        depth_panel = self.create_panel(
            depth_colour,
            'DEPTH: 0.50-1.30 m | Near = warm'
        )

        detection_panel = self.create_panel(
            annotated,
            '3D OBJECT LOCALIZATION'
        )

        top_row = np.hstack(
            [
                rgb_panel,
                mask_panel
            ]
        )

        bottom_row = np.hstack(
            [
                depth_panel,
                detection_panel
            ]
        )

        dashboard = np.vstack(
            [
                top_row,
                bottom_row
            ]
        )

        self.publish_image(
            self.dashboard_publisher,
            dashboard,
            header,
            'bgr8'
        )


    def image_callback(
        self,
        rgb_msg,
        depth_msg
    ):

        if self.camera_info is None:

            self.get_logger().warning(
                'Waiting for camera calibration...',
                throttle_duration_sec=2.0
            )

            return

        # STEP 1: Convert ROS images
        try:

            rgb_image = self.bridge.imgmsg_to_cv2(
                rgb_msg,
                desired_encoding='bgr8'
            )

            depth_image = self.bridge.imgmsg_to_cv2(
                depth_msg,
                desired_encoding='passthrough'
            )

        except Exception as error:

            self.get_logger().error(
                f'Image conversion failed: {error}'
            )

            return

        depth_image = depth_image.astype(
            np.float32
        )

        # Convert depth to metres
        if depth_msg.encoding == '16UC1':

            depth_image *= 0.001

        elif depth_msg.encoding != '32FC1':

            self.get_logger().warning(
                f'Unsupported depth encoding: '
                f'{depth_msg.encoding}',
                throttle_duration_sec=2.0
            )

            return

        if depth_image.shape != rgb_image.shape[:2]:

            self.get_logger().warning(
                'RGB-depth resolution mismatch',
                throttle_duration_sec=2.0
            )

            return

        debug_image = rgb_image.copy()

        # STEP 2: Convert BGR to HSV
        hsv_image = cv2.cvtColor(
            rgb_image,
            cv2.COLOR_BGR2HSV
        )

        # STEP 3: Colour-based segmentation
        lower_green = np.array(
            [35, 80, 50],
            dtype=np.uint8
        )

        upper_green = np.array(
            [85, 255, 255],
            dtype=np.uint8
        )

        mask = cv2.inRange(
            hsv_image,
            lower_green,
            upper_green
        )

        # STEP 4: Morphological processing
        kernel = np.ones(
            (3, 3),
            np.uint8
        )

        mask = cv2.morphologyEx(
            mask,
            cv2.MORPH_OPEN,
            kernel
        )

        mask = cv2.morphologyEx(
            mask,
            cv2.MORPH_CLOSE,
            kernel
        )

        # Publish all visual outputs
        # at any stage of detection.
        def finish(status, details=''):

            self.publish_views(
                rgb_image,
                depth_image,
                mask,
                debug_image,
                rgb_msg.header,
                status,
                details
            )

        # STEP 5: Contour detection
        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )

        if not contours:

            finish('No green object detected')

            return

        largest_contour = max(
            contours,
            key=cv2.contourArea
        )

        area = cv2.contourArea(
            largest_contour
        )

        if area < 50:

            finish('Object too small')

            return

        # Draw the detected bounding box
        x, y, w, h = cv2.boundingRect(
            largest_contour
        )

        cv2.rectangle(
            debug_image,
            (x, y),
            (x + w, y + h),
            (0, 255, 255),
            2
        )

        # Mask containing the selected object
        object_mask = np.zeros_like(mask)

        cv2.drawContours(
            object_mask,
            [largest_contour],
            -1,
            255,
            thickness=cv2.FILLED
        )

        # STEP 6: Extract valid depth
        valid = (
            (object_mask > 0)
            & np.isfinite(depth_image)
            & (depth_image > 0.05)
            & (depth_image < 3.0)
        )

        depth_values = depth_image[valid]

        if depth_values.size < 20:

            finish('Insufficient valid depth')

            return

        # Extract the closest upper face
        reference_depth = np.percentile(
            depth_values,
            25
        )

        top_surface = (
            valid
            & (
                np.abs(
                    depth_image -
                    reference_depth
                ) < 0.003
            )
        )

        rows, columns = np.where(
            top_surface
        )

        if rows.size < 20:

            finish('Unable to estimate top surface')

            return

        # Centre of the upper surface
        u = float(np.mean(columns))

        v = float(np.mean(rows))

        z_camera = float(
            np.median(
                depth_image[top_surface]
            )
        )

        cv2.drawMarker(
            debug_image,
            (
                int(round(u)),
                int(round(v))
            ),
            (0, 0, 255),
            cv2.MARKER_CROSS,
            15,
            2
        )

        # STEP 7: Camera intrinsics
        fx = self.camera_info.k[0]

        fy = self.camera_info.k[4]

        cx = self.camera_info.k[2]

        cy = self.camera_info.k[5]

        if fx <= 0.0 or fy <= 0.0:

            finish('Invalid camera intrinsics')

            return

        # Back-projection into 3D camera frame
        x_camera = (
            (u - cx) * z_camera / fx
        )

        y_camera = (
            (v - cy) * z_camera / fy
        )

        camera_point = PointStamped()

        camera_point.header.stamp = (
            rgb_msg.header.stamp
        )

        camera_point.header.frame_id = (
            self.camera_frame
        )

        camera_point.point.x = x_camera

        camera_point.point.y = y_camera

        camera_point.point.z = z_camera

        # STEP 8: TF2 transformation
        try:

            transform = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.camera_frame,
                Time.from_msg(
                    rgb_msg.header.stamp
                )
            )

            base_point = do_transform_point(
                camera_point,
                transform
            )

        except TransformException as error:

            self.get_logger().warning(
                f'TF unavailable: {error}',
                throttle_duration_sec=2.0
            )

            finish('Waiting for TF2 transformation')

            return

        # Convert upper-face height to centre height
        base_point.point.z -= (
            self.cube_size / 2.0
        )

        base_point.header.stamp = (
            rgb_msg.header.stamp
        )

        # STEP 9: Publish object position
        self.object_publisher.publish(
            base_point
        )

        details = (
            f'X: {base_point.point.x:.3f}  '
            f'Y: {base_point.point.y:.3f}  '
            f'Z: {base_point.point.z:.3f} m'
        )

        finish(
            'Green cube detected',
            details
        )

        self.get_logger().info(
            f'Pixel: ({u:.1f}, {v:.1f}) | '
            f'Depth: {z_camera:.4f} m | '
            f'Base: '
            f'({base_point.point.x:.4f}, '
            f'{base_point.point.y:.4f}, '
            f'{base_point.point.z:.4f})',
            throttle_duration_sec=1.0
        )


def main(args=None):

    rclpy.init(args=args)

    node = ObjectDetector()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()


if __name__ == '__main__':

    main()

