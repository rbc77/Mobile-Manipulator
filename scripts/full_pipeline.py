#!/usr/bin/env python3

import rospy
import actionlib
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from geometry_msgs.msg import Pose, PoseStamped
from moveit_commander import MoveGroupCommander, roscpp_initialize, roscpp_shutdown
from std_msgs.msg import String
import math

landmarks = {}

def landmark_callback(msg):
    # placeholder (not used in this script)
    pass

def move_base_client(pose):
    """Send goal to AMR navigation stack"""
    client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
    rospy.loginfo("Waiting for move_base action server...")
    client.wait_for_server()

    goal = MoveBaseGoal()
    goal.target_pose.header.frame_id = "map"
    goal.target_pose.header.stamp = rospy.Time.now()
    goal.target_pose.pose = pose
    rospy.loginfo("Sending AMR to goal: x=%.3f y=%.3f", pose.position.x, pose.position.y)
    client.send_goal(goal)
    client.wait_for_result()
    return client.get_result()

def move_arm(pose_name, arm_group, gripper_group=None, gripper_action=None):
    """Move UR5 using predefined pose names"""
    rospy.loginfo("Moving arm to '%s'...", pose_name)
    arm_group.set_named_target(pose_name)
    arm_group.go(wait=True)
    arm_group.stop()
    arm_group.clear_pose_targets()

    if gripper_group and gripper_action:
        rospy.loginfo("Gripper action: %s", gripper_action)
        gripper_group.set_named_target(gripper_action)
        gripper_group.go(wait=True)
        gripper_group.stop()
        gripper_group.clear_pose_targets()

def list_to_pose(l):
    """
    Convert [x, y, theta] -> geometry_msgs/Pose (z = 0.0).
    Theta is yaw in radians. Orientation set using quaternion (around Z).
    """
    if not (isinstance(l, (list, tuple)) and len(l) >= 3):
        raise ValueError("Expected list/tuple of length 3: [x, y, theta]")
    x = float(l[0])
    y = float(l[1])
    theta = float(l[2])
    p = Pose()
    p.position.x = x
    p.position.y = y
    p.position.z = 0.0
    # quaternion for yaw only
    p.orientation.z = math.sin(theta / 2.0)
    p.orientation.w = math.cos(theta / 2.0)
    p.orientation.x = 0.0
    p.orientation.y = 0.0
    return p

def main():
    roscpp_initialize([])
    rospy.init_node('amr_pick_place', anonymous=True)

    # Initialize MoveIt groups (names assumed to be "arm" and "gripper" as in your code)
    arm_group = MoveGroupCommander("arm")
    gripper_group = MoveGroupCommander("gripper")

    arm_group.set_max_velocity_scaling_factor(1.0)         # 50% of max speed
    arm_group.set_max_acceleration_scaling_factor(1.0)     # 50% of max accel

    gripper_group.set_max_velocity_scaling_factor(1.0)     # 70% of max speed
    gripper_group.set_max_acceleration_scaling_factor(1.0) 

    # Landmarks as [x, y, theta]
    landmarks = {
        "one": [13.947, 1.070, 1.597],
        "two": [5.451, -3.923, 0.0065],
    }

    for name, vals in landmarks.items():
        x, y, theta = vals[0], vals[1], vals[2]
        rospy.loginfo("%s: x=%.3f, y=%.3f, theta=%.3f rad", name, x, y, theta)

    # 1. Get landmark poses from local dict
    rack1_pose_list = landmarks["one"]
    rack2_pose_list = landmarks["two"]

    # Convert list -> Pose
    rack1 = list_to_pose(rack1_pose_list)
    rack2 = list_to_pose(rack2_pose_list)

    # 2. Send AMR to rack1
    move_base_client(rack1)

    # 3. Pick object (use MoveIt named pose 'pick', then close gripper in 'home' step)
    move_arm("pick", arm_group)
    move_arm("close", gripper_group)
    move_arm("home", arm_group)

    # 4. Send AMR to rack2
    move_base_client(rack2)

    # 5. Place object
    move_arm("pick", arm_group)
    move_arm("open", gripper_group)
    move_arm("home", arm_group)

    roscpp_shutdown()

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
