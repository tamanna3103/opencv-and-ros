#!/usr/bin/env python3

import math
import cv2
import cv2.aruco as aruco

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from geometry_msgs.msg import Pose2D

from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data


class Feedback(Node):

    def __init__(self):

        super().__init__("feedback")

        ####################################################
        ## OpenCV Bridge
        ####################################################

        self.bridge = CvBridge()

        ####################################################
        ## Subscriber
        ####################################################

        self.create_subscription(
            Image,
            "/camera",
            self.image_callback,
            qos_profile_sensor_data
        )

        ####################################################
        ## Publisher
        ####################################################

        self.pose_pub = self.create_publisher(
            Pose2D,
            "/bot_pose",
            10
        )

        ####################################################
        ## ArUco Detector
        ####################################################

        self.dictionary = aruco.getPredefinedDictionary(
            aruco.DICT_4X4_100
        )

        self.parameters = aruco.DetectorParameters()

        self.parameters.adaptiveThreshWinSizeMin = 3
        self.parameters.adaptiveThreshWinSizeMax = 83
        self.parameters.adaptiveThreshWinSizeStep = 4
        self.parameters.minMarkerPerimeterRate = 0.003
        self.parameters.maxMarkerPerimeterRate = 4.0
        self.parameters.polygonalApproxAccuracyRate = 0.05
        self.parameters.minCornerDistanceRate = 0.01
        self.parameters.minDistanceToBorder = 1
        self.parameters.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
        self.parameters.cornerRefinementWinSize = 5
        self.parameters.cornerRefinementMaxIterations = 50
        self.parameters.cornerRefinementMinAccuracy = 0.01

        self.detector = aruco.ArucoDetector(
            self.dictionary,
            self.parameters
        )

        ####################################################
        ## Robot Marker ID
        ####################################################

        self.robot_id = 1

        ####################################################
        ## Data Containers
        ####################################################

        # Robot Pose

        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_theta = 0.0

        # Corner Marker Centres

        self.corner_markers = {}

        self.frame_count = 0

        ####################################################

        cv2.namedWindow(
            "feedback",
            cv2.WINDOW_NORMAL
        )

        self.get_logger().info(
            "Feedback Node Started"
        )

    ########################################################

    def image_callback(self, msg):

        ####################################################
        ## TODO 1
        ##
        ## Convert ROS Image to OpenCV Image.
        ##
        ####################################################

        try:

            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding="bgr8"
            )

        except Exception as e:

            self.get_logger().error(
                f"Image conversion failed: {e}"
            )

            return

        ####################################################
        ## TODO 2
        ##
        ## Detect all ArUco markers.
        ##
        ####################################################

        gray = cv2.cvtColor(
            frame,
            cv2.COLOR_BGR2GRAY
        )

        gray = cv2.equalizeHist(
            gray
        )

        corners, ids, rejected = self.detector.detectMarkers(
            gray
        )

        self.frame_count += 1

        ####################################################
        ## TODO 3
        ##
        ## Draw detected markers.
        ##
        ####################################################

        if ids is not None:

            aruco.drawDetectedMarkers(
                frame,
                corners,
                ids
            )

            if self.frame_count % 30 == 0:

                self.get_logger().info(
                    f"Detected IDs: {ids.flatten().tolist()}"
                )

            ####################################################
            ## TODO 4
            ##
            ## Loop through all detected markers.
            ##
            ####################################################

            for marker_corners, marker_id in zip(
                corners,
                ids.flatten()
            ):

                marker_id = int(marker_id)

                marker_corners = marker_corners.reshape(
                    4,
                    2
                )

                ####################################################
                ## TODO 5
                ##
                ## Compute the centre of every marker.
                ##
                ####################################################

                center_x = (
                    marker_corners[0][0]
                    + marker_corners[1][0]
                    + marker_corners[2][0]
                    + marker_corners[3][0]
                ) / 4.0

                center_y = (
                    marker_corners[0][1]
                    + marker_corners[1][1]
                    + marker_corners[2][1]
                    + marker_corners[3][1]
                ) / 4.0

                cx = int(center_x)
                cy = int(center_y)

                ####################################################
                ## TODO 6
                ##
                ## Compute the orientation (theta)
                ## of every detected marker.
                ##
                ####################################################

                theta = math.atan2(
                    marker_corners[1][1] - marker_corners[0][1],
                    marker_corners[1][0] - marker_corners[0][0]
                )

                ####################################################
                ## TODO 7
                ##
                ## Store the centre coordinates of
                ## corner markers (IDs 0,1,2,3)
                ## inside self.corner_markers.
                ##
                ####################################################

                if marker_id in [4, 8, 10, 12]:

                    self.corner_markers[marker_id] = (
                        center_x,
                        center_y
                    )

                ####################################################
                ## TODO 8
                ##
                ## If the detected marker is the
                ## robot marker, update
                ##
                ## self.robot_x
                ## self.robot_y
                ## self.robot_theta
                ##
                ####################################################

                if marker_id == self.robot_id:

                    self.robot_x = center_x
                    self.robot_y = center_y
                    self.robot_theta = theta

                    ####################################################
                    ## TODO 9
                    ##
                    ## Publish the robot pose on
                    ## /bot_pose using Pose2D.
                    ##
                    ####################################################

                    pose = Pose2D()

                    pose.x = float(self.robot_x)
                    pose.y = float(self.robot_y)
                    pose.theta = float(self.robot_theta)

                    self.pose_pub.publish(pose)

                    end_x = int(
                        cx + 50 * math.cos(self.robot_theta)
                    )

                    end_y = int(
                        cy + 50 * math.sin(self.robot_theta)
                    )

                    cv2.arrowedLine(
                        frame,
                        (cx, cy),
                        (end_x, end_y),
                        (0, 255, 0),
                        3
                    )

                    cv2.circle(
                        frame,
                        (cx, cy),
                        6,
                        (0, 0, 255),
                        -1
                    )

                cv2.circle(
                    frame,
                    (cx, cy),
                    4,
                    (255, 0, 0),
                    -1
                )

                cv2.putText(
                    frame,
                    f"ID {marker_id}",
                    (cx + 10, cy - 10),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (255, 0, 0),
                    2
                )

        else:

            if self.frame_count % 30 == 0:

                self.get_logger().info(
                    "Detected IDs: none"
                )

            cv2.putText(
                frame,
                "No marker detected",
                (20, 35),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 0, 255),
                2
            )

        ####################################################
        ## TODO 10
        ##
        ## Display the image with
        ## detected markers.
        ##
        ####################################################

        y_text = 25

        for marker_id in sorted(self.corner_markers):

            x, y = self.corner_markers[marker_id]

            cv2.putText(
                frame,
                f"Corner {marker_id}: ({int(x)}, {int(y)})",
                (10, y_text),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (0, 0, 255),
                2
            )

            y_text += 25

        if self.frame_count % 30 == 0 and len(self.corner_markers) > 0:

            self.get_logger().info(
                "----- Corner Coordinates -----"
            )

            for marker_id in sorted(self.corner_markers):

                x, y = self.corner_markers[marker_id]

                self.get_logger().info(
                    f"Marker {marker_id}: x={x:.2f}, y={y:.2f}"
                )

        cv2.imshow(
            "feedback",
            frame
        )

        cv2.waitKey(1)


############################################################


def main(args=None):

    rclpy.init(args=args)

    node = Feedback()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    cv2.destroyAllWindows()

    node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()