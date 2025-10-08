#!/usr/bin/env python3
import rospy
import cv2
import numpy as np
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped
from cv_bridge import CvBridge


class RedObjectDetector:
    def __init__(self):
        rospy.init_node('red_object_detector', anonymous=True)

        # Wait for simulated time to start
        if rospy.get_param("/use_sim_time", False):
            rospy.loginfo("Waiting for /clock from Gazebo...")
            while rospy.Time.now().to_sec() == 0 and not rospy.is_shutdown():
                rospy.sleep(0.1)

        # CV Bridge
        self.bridge = CvBridge()
        
        # Latest depth image
        self.latest_depth = None
        
        # Camera intrinsics
        self.fx = None
        self.fy = None
        self.cx = None
        self.cy = None
        
        # Subscribers
        self.image_sub = rospy.Subscriber("/camera/image_raw", Image, self.image_callback)
        self.depth_sub = rospy.Subscriber("/camera/depth/image_raw", Image, self.depth_callback)
        self.info_sub = rospy.Subscriber("/camera/camera_info", CameraInfo, self.camera_info_callback)
        
        # Publisher for 3D object pose
        self.obj_pub = rospy.Publisher("/detected_object_pose", PoseStamped, queue_size=1)
        
        # Add publisher registration wait time
        rospy.sleep(1.0)  # Wait for publisher to register
        
        rospy.loginfo("Red object detector node started.")
        rospy.spin()

    def camera_info_callback(self, msg):
        self.fx = msg.K[0]
        self.fy = msg.K[4]
        self.cx = msg.K[2]
        self.cy = msg.K[5]
        rospy.loginfo("Camera intrinsics set: fx=%f, fy=%f, cx=%f, cy=%f", self.fx, self.fy, self.cx, self.cy)
        self.info_sub.unregister()  # only need once

    def depth_callback(self, msg):
        try:
            self.latest_depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
            
            # ADD DEBUGGING: Print depth image info periodically
            rospy.loginfo_throttle(5, "Depth image - encoding: %s, shape: %s, dtype: %s", 
                                  msg.encoding, str(self.latest_depth.shape), str(self.latest_depth.dtype))
            
            # Print depth value range for debugging
            if self.latest_depth.size > 0:
                valid_depths = self.latest_depth[self.latest_depth > 0]
                if len(valid_depths) > 0:
                    rospy.loginfo_throttle(5, "Depth range: min=%.3f, max=%.3f", 
                                          np.min(valid_depths), np.max(valid_depths))
                    
        except Exception as e:
            rospy.logerr("Depth CV Bridge error: %s", str(e))

    def image_callback(self, msg):
        try:
            # Convert ROS Image message to OpenCV image
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            rospy.logerr("CV Bridge error: %s", str(e))
            return

        # Convert BGR to HSV
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # Define red color range
        lower_red1 = np.array([0, 120, 70])
        upper_red1 = np.array([10, 255, 255])
        lower_red2 = np.array([170, 120, 70])
        upper_red2 = np.array([180, 255, 255])

        # Threshold the HSV image to get only red colors
        mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
        mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
        mask = mask1 | mask2

        # Morphological operations
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        # Find contours
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area > 500:  # filter small blobs
                x, y, w, h = cv2.boundingRect(cnt)
                cv2.rectangle(frame, (x, y), (x+w, y+h), (0, 255, 0), 2)
                cv2.putText(frame, "Red Object", (x, y-10), cv2.FONT_HERSHEY_SIMPLEX, 
                            0.6, (0, 255, 0), 2)

                # Only compute 3D position if depth is available
                if self.latest_depth is not None and self.fx is not None:
                    u = x + w//2
                    v = y + h//2
                    
                    # FIXED: Add bounds checking and ensure scalar value
                    if (v < 0 or v >= self.latest_depth.shape[0] or 
                        u < 0 or u >= self.latest_depth.shape[1]):
                        rospy.logwarn("Pixel coordinates out of bounds: (%d, %d)", u, v)
                        continue

                    # FIXED: Ensure we get a scalar value from the depth image
                    try:
                        # Handle multi-channel depth images
                        if len(self.latest_depth.shape) == 3:
                            z_value = float(self.latest_depth[v, u, 0])
                        else:
                            z_value = float(self.latest_depth[v, u])
                            
                        # ENHANCED: Handle depth scaling (convert mm to m if needed)
                        if z_value > 50.0:  # If depth > 50m, likely in mm, convert to meters
                            z_value = z_value / 1000.0
                            rospy.loginfo_throttle(2, "Converted depth from mm to m: %.3f", z_value)
                            
                    except (IndexError, ValueError) as e:
                        rospy.logwarn("Invalid depth access at pixel (%d, %d): %s", u, v, str(e))
                        continue

                    # ENHANCED: More strict depth validation with reasonable limits
                    if (np.isnan(z_value) or z_value <= 0.0 or 
                        z_value > 10.0 or z_value < 0.1):  # Filter unreasonable depths (0.1m to 10m)
                        rospy.logwarn("Invalid depth value: %f at pixel (%d, %d) - skipping", z_value, u, v)
                        continue

                    # Convert to camera frame coordinates using the scalar value
                    X = (u - self.cx) * z_value / self.fx
                    Y = (v - self.cy) * z_value / self.fy
                    Z = z_value

                    # ENHANCED: Sanity check on computed 3D coordinates
                    if abs(X) > 5.0 or abs(Y) > 5.0:  # Reasonable X,Y limits
                        rospy.logwarn("Computed coordinates seem unreasonable: X=%.3f, Y=%.3f, Z=%.3f", X, Y, Z)
                        continue

                    pose = PoseStamped()
                    pose.header.stamp = rospy.Time.now()
                    pose.header.frame_id = "camera_link"  # update if your frame is different
                    pose.pose.position.x = X
                    pose.pose.position.y = Y
                    pose.pose.position.z = Z
                    pose.pose.orientation.w = 1.0

                    # Publish
                    self.obj_pub.publish(pose)
                    rospy.loginfo(f"Published object at X:{X:.3f} Y:{Y:.3f} Z:{Z:.3f}")

        # Show the result
        cv2.imshow("Red Object Detection", frame)
        cv2.waitKey(1)


if __name__ == "__main__":
    try:
        RedObjectDetector()
    except rospy.ROSInterruptException:
        pass
    cv2.destroyAllWindows()
