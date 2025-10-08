#!/usr/bin/env python3

import sys
import copy
import rospy
import moveit_commander
import moveit_msgs.msg
import geometry_msgs.msg
from math import pi
from std_msgs.msg import String
from moveit_commander.conversions import pose_to_list

class UR5PickAndPlace(object):
    def __init__(self):
        # Initialize MoveIt
        moveit_commander.roscpp_initialize(sys.argv)
        rospy.init_node('ur5_pick_and_place', anonymous=True)
        
        # Robot setup
        self.robot = moveit_commander.RobotCommander()
        self.scene = moveit_commander.PlanningSceneInterface()
        
        # Initialize planning groups
        self.arm_group = moveit_commander.MoveGroupCommander("arm")
        self.gripper_group = moveit_commander.MoveGroupCommander("gripper")
        
        # Set planning parameters
        self.arm_group.set_planning_time(10)
        self.arm_group.set_num_planning_attempts(5)
        self.arm_group.set_goal_position_tolerance(0.01)
        self.arm_group.set_goal_orientation_tolerance(0.01)
        
        # Subscribe to object detection topic
        self.object_sub = rospy.Subscriber('/detected_object_pose', 
                                         geometry_msgs.msg.PoseStamped, 
                                         self.object_detection_callback)
        
        # Object detection variables
        self.detected_object = None
        self.new_object_detected = False
        
        # Get planning frame info
        planning_frame = self.arm_group.get_planning_frame()
        eef_link = self.arm_group.get_end_effector_link()
        
        rospy.loginfo("============ Planning frame: %s", planning_frame)
        rospy.loginfo("============ End effector link: %s", eef_link)
        rospy.loginfo("============ Available Planning Groups: %s", self.robot.get_group_names())
        rospy.loginfo("UR5 Pick and Place initialized")

    def object_detection_callback(self, msg):
        """Callback for detected object poses"""
        self.detected_object = msg
        self.new_object_detected = True
        

    def go_to_named_pose(self, pose_name):
        """Move arm to a named pose"""
        rospy.loginfo("Moving arm to %s pose...", pose_name)
        self.arm_group.set_named_target(pose_name)
        success = self.arm_group.go(wait=True)
        self.arm_group.stop()
        self.arm_group.clear_pose_targets()
        
        if success:
            rospy.loginfo("Successfully moved to %s pose", pose_name)
        else:
            rospy.logwarn("Failed to move to %s pose", pose_name)
        
        return success

    def go_to_home(self):
        """Move robot to home position"""
        return self.go_to_named_pose("home")

    def go_to_pick_pose(self):
        """Move robot to pick ready position (pre-grasp)"""
        return self.go_to_named_pose("pick")

    def set_gripper_pose(self, pose_name):
        """Set gripper to named pose (open or close)"""
        rospy.loginfo("Setting gripper to %s pose...", pose_name)
        self.gripper_group.set_named_target(pose_name)
        success = self.gripper_group.go(wait=True)
        self.gripper_group.stop()
        
        if success:
            rospy.loginfo("Gripper successfully set to %s", pose_name)
        else:
            rospy.logwarn("Failed to set gripper to %s", pose_name)
        
        return success

    def open_gripper(self):
        """Open gripper"""
        return self.set_gripper_pose("open")

    def close_gripper(self):
        """Close gripper"""
        return self.set_gripper_pose("close")

    def move_to_object_pose(self, object_pose):
        """Move directly to object position for grasping"""
        rospy.loginfo("Moving directly to object position...")
        
        try:
            # Create target pose at object location
            target_pose = geometry_msgs.msg.PoseStamped()
            target_pose.header.frame_id = self.arm_group.get_planning_frame()
            target_pose.header.stamp = rospy.Time.now()
            
            # Use detected object coordinates directly
            target_pose.pose.position.x = object_pose.pose.position.x
            target_pose.pose.position.y = object_pose.pose.position.y
            target_pose.pose.position.z = object_pose.pose.position.z
            
            # Keep same orientation as current pose
            current_pose = self.arm_group.get_current_pose().pose
            target_pose.pose.orientation = current_pose.orientation
            
            rospy.loginfo("Moving to object at: x=%.3f, y=%.3f, z=%.3f", 
                         target_pose.pose.position.x,
                         target_pose.pose.position.y,
                         target_pose.pose.position.z)
            
            # Execute movement
            self.arm_group.set_pose_target(target_pose.pose)
            success = self.arm_group.go(wait=True)
            self.arm_group.stop()
            self.arm_group.clear_pose_targets()
            
            if success:
                rospy.loginfo("Successfully moved to object position")
            else:
                rospy.logwarn("Failed to move to object position")
            
            return success
            
        except Exception as e:
            rospy.logerr("Error moving to object: %s", str(e))
            return False

    def pick_object(self, object_pose):
        """Simple pick: pick pose is already pre-grasp, just go to object and grab"""
        rospy.loginfo("Starting SIMPLE pick sequence...")
        
        try:
            # Step 1: Open gripper
            rospy.loginfo("Step 1: Opening gripper...")
            if not self.open_gripper():
                rospy.logerr("Failed to open gripper")
                return False
            rospy.sleep(1)
            
            # Step 2: Move directly to object position (from current pick pose)
            rospy.loginfo("Step 2: Moving directly to object...")
            if not self.move_to_object_pose(object_pose):
                rospy.logerr("Failed to reach object")
                return False
            rospy.sleep(1)
            
            # Step 3: Close gripper to grasp object
            rospy.loginfo("Step 3: Closing gripper to grasp object...")
            if not self.close_gripper():
                rospy.logerr("Failed to close gripper")
                return False
            rospy.sleep(2)  # Wait for gripper to secure object
            
            rospy.loginfo("SIMPLE pick sequence completed successfully!")
            return True
            
        except Exception as e:
            rospy.logerr("Error during pick sequence: %s", str(e))
            return False

    def place_object(self):
        """Keep object picked up and move to home pose"""
        rospy.loginfo("Moving to home with object...")
        
        if self.go_to_home():
            rospy.loginfo("Successfully moved to home with object!")
        else:
            rospy.logwarn("Failed to move to home with object")
        
        rospy.loginfo("Object transport completed!")

    def run_pick_and_place_cycle(self):
        """Main pick and place cycle"""
        rospy.loginfo("Starting SIMPLE pick and place cycle...")
        
        try:
            # Step 1: Go to home position
            rospy.loginfo("Moving to home position...")
            if not self.go_to_home():
                rospy.logerr("Failed to reach home position")
                return False
            rospy.sleep(1)
            
            # Step 2: Move to pick pose (this IS the pre-grasp position)
            rospy.loginfo("Moving to pick pose (pre-grasp position)...")
            if not self.go_to_pick_pose():
                rospy.logerr("Failed to reach pick position")
                return False
            rospy.sleep(2)
            
            # Step 3: Wait for object detection
            rospy.loginfo("Waiting for object detection...")
            detection_timeout = 10  # seconds
            start_time = rospy.get_time()
            
            while not self.new_object_detected and not rospy.is_shutdown():
                if rospy.get_time() - start_time > detection_timeout:
                    rospy.logwarn("Object detection timeout")
                    return False
                rospy.sleep(0.1)
            
            # Step 4: Pick the detected object
            if self.detected_object:
                rospy.loginfo("Object detected! Going directly to object...")
                
                if self.pick_object(self.detected_object):
                    # Step 5: Move to home with object
                    self.place_object()
                    
                    # Reset detection flag
                    self.new_object_detected = False
                    self.detected_object = None
                    
                    rospy.loginfo("Pick and place cycle completed successfully!")
                    return True
                else:
                    rospy.logerr("Pick sequence failed")
                    self.go_to_home()  # Return to safe position
                    return False
            else:
                rospy.logwarn("No object detected")
                return False
                
        except Exception as e:
            rospy.logerr("Error in pick and place cycle: %s", str(e))
            # Emergency return to home
            try:
                self.go_to_home()
            except:
                pass
            return False

def main():
    try:
        rospy.loginfo("Initializing UR5 SIMPLE Pick and Place system...")
        ur5_pick_place = UR5PickAndPlace()
        
        rospy.loginfo("SIMPLE system ready! Press Ctrl+C to stop.")
        
        # Run continuous pick and place cycles
        cycle_count = 0
        while not rospy.is_shutdown():
            cycle_count += 1
            rospy.loginfo("=== Starting SIMPLE Pick and Place Cycle #%d ===", cycle_count)
            
            success = ur5_pick_place.run_pick_and_place_cycle()
            
            if success:
                rospy.loginfo("=== Cycle #%d completed successfully ===", cycle_count)
            else:
                rospy.logwarn("=== Cycle #%d failed ===", cycle_count)
            
            # Wait before next cycle
            rospy.loginfo("Waiting 5 seconds before next cycle...")
            rospy.sleep(5)
            
    except rospy.ROSInterruptException:
        rospy.loginfo("SIMPLE Pick and place system stopped by user")
    except KeyboardInterrupt:
        rospy.loginfo("SIMPLE Pick and place system stopped")
    finally:
        rospy.loginfo("Shutting down UR5 SIMPLE Pick and Place system...")

if __name__ == '__main__':
    main()
