import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
import cv2
from videeps_pkg.srv import SetTargetObject
import numpy as np
import threading
import math
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool 
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import Point
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
import tf2_ros
from tf2_geometry_msgs import do_transform_pose_stamped
from ultralytics import YOLO

class ImageSubscriber(Node):
    def __init__(self):
        super().__init__('image_subscriber')
        
        # Create a subscriber with a queue size of 1 to only keep the last frame
        self.subscription = self.create_subscription(
            Image,
            'camera/image',
            self.image_callback,
            1  # Queue size of 1
        )
        
        self.depth_sub = self.create_subscription(
            Image,
            '/camera/depth_image',
            self.depth_callback,
            1
        )
        
        self.point_publisher = self.create_publisher(
            Point,
            "/centroid",
            10
        )
        
        self.picked_object = self.create_subscription(
            Bool,
            "/arm_controller/is_moving",
            self.picked_object_callback,
            10
        )
        
        self.found_object_pb = self.create_publisher(
            Bool,
            "/arm_controller/found_object",
            10
        )
        
        self.picked_object_sub = self.create_subscription(
            Bool,
            "/arm_controller/picked_object",
            self.picked_callback,
            10
        )

        self.picking_object = False 
        
        self.goal_in_progress = False

        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.last_goal_time = self.get_clock().now()
        self.goal_interval_sec = 2.0  # minimum interval between goals
        self.current_goal_handle = None 

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.detection_pub = self.create_publisher(Bool, "/object_detected", 10)
        self.object_found = False
        self.should_stop = False
        self.should_stop_turning = False

        # Persistence: don't lose track after a few missed frames at close range
        self.frames_without_detection = 0
        self.max_missed_frames = 10  # tolerate up to 10 missed frames
        self.last_known_cx = None
        self.last_known_offset_ratio = 0.0

        self.scan_data = None
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)

        self.publisher = self.create_publisher(Twist, 'cmd_vel', 10)

        self.step_distance = 0.3
        self.error_count = 0
        self.z = float("inf")

        self.send_stop_signal = False
        
        self.latest_depth_frame = None
        
        self.stopping_distance_1 = 0.8
        self.stopping_distance_2 = 0.25
        
        # Initialize CvBridge
        self.bridge = CvBridge()

        self.Area = 320*240

        # =====================================================================
        # TASK 1: Load YOLOv8 object detection model
        # =====================================================================
        self.model = YOLO('yolov8n.pt')  # YOLOv8 nano — fast, good for real-time robotics
        self.classNames = [
            "person", "bicycle", "car", "motorbike", "aeroplane", "bus", "train", "truck",
            "boat", "traffic light", "fire hydrant", "stop sign", "parking meter", "bench",
            "bird", "cat", "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra",
            "giraffe", "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee",
            "skis", "snowboard", "sports ball", "kite", "baseball bat", "baseball glove",
            "skateboard", "surfboard", "tennis racket", "bottle", "wine glass", "cup",
            "fork", "knife", "spoon", "bowl", "banana", "apple", "sandwich", "orange",
            "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "sofa",
            "pottedplant", "bed", "diningtable", "toilet", "tvmonitor", "laptop", "mouse",
            "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink",
            "refrigerator", "book", "clock", "vase", "scissors", "teddy bear",
            "hair drier", "toothbrush"
        ]

        self.img_pub = self.create_publisher(Image, "/detection", 1)

        # Variable to store the latest frame
        self.latest_frame = None
        self.frame_lock = threading.Lock()  # Lock to ensure thread safety
        
        # Flag to control the display loop
        self.running = True

        # Start a separate thread for spinning (to ensure image_callback keeps receiving new frames)
        self.spin_thread = threading.Thread(target=self.spin_thread_func)
        self.spin_thread.start()
        
        # To receive the object to follow
        self.target_object = "fire hydrant"
        self.srv = self.create_service(SetTargetObject, 'set_target_object', self.set_target_callback)
        self.get_logger().info("Searching for object")
    
    def picked_callback(self, msg):
        if (msg.data == True):
            self.target_object = "person"
            self.stopping_distance_1 = 0.7
            self.stopping_distance_2 = 0.3
            self.picking_object = False     
    
    def depth_callback(self, depth_msg):
        """Callback to receive latest depth image."""
        self.latest_depth_frame = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
        
    def set_target_callback(self, request, response):
        self.target_object = request.object_name
        response.success = True
        response.message = f"Now following: {self.target_object}"
        self.get_logger().info(response.message)
        return response

    def spin_thread_func(self):
        """Separate thread function for rclpy spinning."""
        while rclpy.ok() and self.running:
            rclpy.spin_once(self, timeout_sec=0.05)

    def send_incremental_goal(self, angle_rad: float, step_distance: float = 0.3):
        """
        Send a Nav2 goal that moves the robot forward by `step_distance` meters
        in the direction of `angle_rad` relative to the robot's current position.
        
        The goal is transformed from base_link frame to map frame before sending.
        """

        if self.goal_in_progress:
            return

        if not self.nav_client.wait_for_server(timeout_sec=4.0):
            self.get_logger().error("Nav2 action server not available.")
            return

        dx = math.cos(angle_rad) * self.step_distance
        dy = math.sin(angle_rad) * self.step_distance

        pose = PoseStamped()
        pose.header.frame_id = "base_link"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = dx
        pose.pose.position.y = dy
        pose.pose.orientation.w = 1.0

        transform = self.tf_buffer.lookup_transform(
            "map", pose.header.frame_id, rclpy.time.Time())

        pose_map = do_transform_pose_stamped(pose, transform)

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = pose_map

        self.goal_in_progress = True
        self.get_logger().info(
            f"Sending nav goal to ({pose_map.pose.position.x:.2f}, {pose_map.pose.position.y:.2f})"
        )

        send_future = self.nav_client.send_goal_async(goal_msg)

        def goal_response_callback(future):
            goal_handle = future.result()
            self.current_goal_handle = goal_handle
            if not goal_handle.accepted:
                self.get_logger().warn("Goal rejected.")
                self.goal_in_progress = False
                return

            result_future = goal_handle.get_result_async()

            def result_callback(result_future):
                result = result_future.result()
                code = result.status
                if code == 4:  # ABORTED
                    self.get_logger().error("Goal aborted.")
                    self.error_count += 1
                    self.step_distance = 0.3 + self.error_count * 0.1
                    
                elif code == 3:  # SUCCEEDED
                    self.get_logger().info("Goal succeeded.")
                    self.error_count = 0
                    self.step_distance = 0.3
                else:
                    self.error_count = 0
                    self.step_distance = 0.3
                    self.get_logger().warn(f"Goal ended with status: {code}")
                    
                self.goal_in_progress = False  # Ready for next goal

            result_future.add_done_callback(result_callback)

        send_future.add_done_callback(goal_response_callback)


    def picked_object_callback(self, msg):
        self.picking_object = msg.data
    
    def image_callback(self, msg):
        """Callback function to receive and store the latest frame."""
        # Convert ROS Image message to OpenCV format and store it
        with self.frame_lock:
            self.latest_frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")

    def scan_callback(self, msg):
        self.scan_data = msg

    def display_image(self):
        """Main loop to process and display the latest frame."""

        while rclpy.ok():
            # Check if there is a new frame available
            if self.latest_frame is not None:

                # Process the current image
                self.identify_image(self.latest_frame.copy())
                self.latest_frame = None  # Clear the frame after displaying

            # Check for quit key
            if cv2.waitKey(1) & 0xFF == ord('q'):
                self.running = False
                break

        # Close OpenCV window after quitting
        cv2.destroyAllWindows()
        self.running = False

    def identify_image(self, img):
        """
        Main detection + navigation method. Called once per camera frame.
        """

        # ----- 1. Run YOLOv8 inference -----
        results = self.model(img, stream=True, verbose=False, device='cpu')

        target_found_this_frame = False
        best_box = None
        best_conf = 0.0

        for result in results:
            # Debug: log ALL detections to see what YOLO finds
            if len(result.boxes) > 0:
                for box in result.boxes:
                    cls_id = int(box.cls[0])
                    conf = float(box.conf[0])
                    name = self.classNames[cls_id] if cls_id < len(self.classNames) else f"id:{cls_id}"
                    self.get_logger().info(f"Detected: {name} ({conf:.2f})")

                    # Draw ALL detections in blue for debugging
                    bx1, by1, bx2, by2 = box.xyxy[0].cpu().numpy().astype(int)
                    cv2.rectangle(img, (bx1, by1), (bx2, by2), (255, 0, 0), 1)
                    cv2.putText(img, f"{name} {conf:.2f}", (bx1, by1 - 5),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 0, 0), 1)

                    # Match target with lower threshold for Gazebo models
                    if cls_id < len(self.classNames) and self.classNames[cls_id] == self.target_object and conf > 0.2:
                        if conf > best_conf:
                            best_conf = conf
                            best_box = box
            else:
                self.get_logger().info("No detections in this frame")

        # ----- 2. Process the best detection (if any) -----
        if best_box is not None:
            target_found_this_frame = True
            self.frames_without_detection = 0  # reset miss counter

            # Bounding box coordinates
            x1, y1, x2, y2 = best_box.xyxy[0].cpu().numpy()
            x1, y1, x2, y2 = int(x1), int(y1), int(x2), int(y2)

            # Centroid in pixel space
            cx = (x1 + x2) / 2.0
            cy = (y1 + y2) / 2.0

            # Draw bounding box and label on the image
            cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 2)
            label = f"{self.target_object} {best_conf:.2f}"
            cv2.putText(img, label, (x1, y1 - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

            # ----- 3. Publish centroid for the arm node -----
            centroid_msg = Point()
            centroid_msg.x = float(cx)
            centroid_msg.y = float(cy)
            centroid_msg.z = 0.0
            self.point_publisher.publish(centroid_msg)

            # ----- 4. Read depth at centroid -----
            if self.latest_depth_frame is not None:
                # Clamp pixel coords to depth image bounds
                depth_h, depth_w = self.latest_depth_frame.shape[:2]
                px = min(max(int(cx), 0), depth_w - 1)
                py = min(max(int(cy), 0), depth_h - 1)
                depth_val = self.latest_depth_frame[py, px]

                # Ignore invalid depth readings (nan, inf, zero)
                if np.isfinite(depth_val) and depth_val > 0.0:
                    self.z = float(depth_val)

            # ----- 5. Signal exploration to stop (first detection) -----
            if not self.object_found:
                self.detection_pub.publish(Bool(data=True))
                self.object_found = True
                self.get_logger().info(
                    f"Target '{self.target_object}' detected at depth {self.z:.2f}m"
                )

            # ----- 6. Navigate towards the object -----
            if not self.picking_object:
                # Image-space horizontal offset → steering angle
                img_w = img.shape[1]
                offset_ratio = (cx - img_w / 2.0) / (img_w / 2.0)  # -1..+1
                angle = -offset_ratio * 0.5  # max ±0.5 rad steering

                # Store for persistence when detection is temporarily lost
                self.last_known_cx = cx
                self.last_known_offset_ratio = offset_ratio

                if self.z > self.stopping_distance_1:
                    # --- Far away: use Nav2 incremental goals ---
                    now = self.get_clock().now()
                    elapsed = (now - self.last_goal_time).nanoseconds / 1e9
                    if elapsed > self.goal_interval_sec and not self.goal_in_progress:
                        self.send_incremental_goal(angle)
                        self.last_goal_time = now

                elif self.z > self.stopping_distance_2:
                    # --- Close: slow direct drive ---
                    # Cancel any active Nav2 goal first
                    if self.goal_in_progress and self.current_goal_handle is not None:
                        self.current_goal_handle.cancel_goal_async()
                        self.goal_in_progress = False

                    twist = Twist()
                    twist.linear.x = 0.08  # slow crawl forward
                    twist.angular.z = -offset_ratio * 0.3  # gentle steering
                    self.publisher.publish(twist)

                else:
                    # --- Very close: stop and signal the arm ---
                    twist = Twist()
                    twist.linear.x = 0.0
                    twist.angular.z = 0.0
                    self.publisher.publish(twist)

                    # Cancel any active Nav2 goal
                    if self.goal_in_progress and self.current_goal_handle is not None:
                        self.current_goal_handle.cancel_goal_async()
                        self.goal_in_progress = False

                    if not self.should_stop:
                        self.get_logger().info(
                            f"Object within pickup range ({self.z:.2f}m) — signalling arm"
                        )
                        self.found_object_pb.publish(Bool(data=True))
                        self.should_stop = True

        else:
            # ----- 7. Target NOT found in this frame -----
            if self.object_found:
                self.frames_without_detection += 1

                # If we were close and just lost it, keep approaching
                if self.z < self.stopping_distance_1 and self.frames_without_detection <= self.max_missed_frames:
                    self.get_logger().info(
                        f"Target lost but close (depth={self.z:.2f}m), "
                        f"continuing approach ({self.frames_without_detection}/{self.max_missed_frames})"
                    )

                    if self.z > self.stopping_distance_2:
                        # Keep crawling forward using last known steering
                        twist = Twist()
                        twist.linear.x = 0.08
                        twist.angular.z = -self.last_known_offset_ratio * 0.3
                        self.publisher.publish(twist)
                    else:
                        # Close enough — stop and signal arm
                        twist = Twist()
                        twist.linear.x = 0.0
                        twist.angular.z = 0.0
                        self.publisher.publish(twist)

                        if self.goal_in_progress and self.current_goal_handle is not None:
                            self.current_goal_handle.cancel_goal_async()
                            self.goal_in_progress = False

                        if not self.should_stop:
                            self.get_logger().info(
                                f"Object within pickup range ({self.z:.2f}m) — signalling arm"
                            )
                            self.found_object_pb.publish(Bool(data=True))
                            self.should_stop = True

                else:
                    # Truly lost — exceeded miss tolerance or was far away
                    self.get_logger().info(f"Lost target '{self.target_object}' (missed {self.frames_without_detection} frames)")
                    self.detection_pub.publish(Bool(data=False))
                    self.object_found = False
                    self.should_stop = False
                    self.z = float("inf")
                    self.frames_without_detection = 0

        # ----- 8. Publish annotated image for RViz -----
        try:
            detection_img_msg = self.bridge.cv2_to_imgmsg(img, encoding="bgr8")
            self.img_pub.publish(detection_img_msg)
        except Exception as e:
            self.get_logger().warn(f"Failed to publish detection image: {e}")

    def stop(self):
        """Stop the node and the spin thread."""
        self.running = False
        self.spin_thread.join()

def main(args=None):

    print("OpenCV version: %s" % cv2.__version__)

    rclpy.init(args=args)
    node = ImageSubscriber()
    
    try:
        node.display_image()  # Run the display loop
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()