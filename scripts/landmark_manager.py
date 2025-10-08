#!/usr/bin/env python3
"""
Landmark Manager Node (ROS1 / move_base)

Commands:
  add <name> <x> <y> <theta>   : Add landmark at explicit coords
  add <name>                    : Add landmark at current /odom
  save <name> [x y theta]       : Same as 'add' (quality-of-life alias)
  remove <name>                 : Remove a landmark
  list                          : List all landmarks
  clear                         : Clear all landmarks
  export [file]                 : Save landmarks to CSV (default: landmarks.csv or loaded file)
  load <file>                   : Load landmarks from CSV
  go <name>                     : Navigate to landmark
  goto <name>                   : Navigate to landmark (alias)
  navigate to <name>            : Navigate to landmark (alias)
  stop                          : Cancel current goal
  help                          : Show help
  exit                          : Quit
"""

import csv
import sys
from typing import Dict, Optional

import rospy
import actionlib
from geometry_msgs.msg import Pose, PoseStamped, Quaternion
from nav_msgs.msg import Odometry
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from tf.transformations import quaternion_from_euler, euler_from_quaternion


class MoveBaseClient:
    def __init__(self):
        self.client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        rospy.loginfo("Waiting for move_base action server...")
        self.client.wait_for_server()
        rospy.loginfo("Connected to move_base.")

    def go_to(self, pose: Pose):
        goal = MoveBaseGoal()
        goal.target_pose = PoseStamped()
        goal.target_pose.header.frame_id = "map"
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose = pose
        self.client.send_goal(goal)
        rospy.loginfo(f"Goal sent: x={pose.position.x:.3f}, y={pose.position.y:.3f}")

    def stop(self):
        self.client.cancel_goal()
        rospy.loginfo("Goal canceled.")


class Landmark:
    def __init__(self, x: float = 0.0, y: float = 0.0, theta: float = 0.0):
        self.x = x
        self.y = y
        self.theta = theta  # yaw (rad)

    def __repr__(self):
        return f"Landmark(x={self.x:.3f}, y={self.y:.3f}, theta={self.theta:.3f})"

    def to_pose(self) -> Pose:
        pose = Pose()
        pose.position.x = self.x
        pose.position.y = self.y
        qx, qy, qz, qw = quaternion_from_euler(0.0, 0.0, self.theta)
        pose.orientation = Quaternion(x=qx, y=qy, z=qz, w=qw)
        return pose

    @staticmethod
    def from_pose(pose: Pose) -> "Landmark":
        ox, oy, oz, ow = pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w
        _, _, yaw = euler_from_quaternion([ox, oy, oz, ow])
        return Landmark(pose.position.x, pose.position.y, yaw)


class LandmarkManager:
    def __init__(self, filename: Optional[str] = None):
        self.filename = filename
        self.landmarks: Dict[str, Landmark] = {}
        if filename:
            self.load_landmarks(filename)
        self.move_base_client = MoveBaseClient()

    def add_landmark(self, name: str, coords: Optional[list] = None):
        if coords is None:
            odom_msg = rospy.wait_for_message("/odom", Odometry)
            lm = Landmark.from_pose(odom_msg.pose.pose)
        else:
            lm = Landmark(coords[0], coords[1], coords[2])
        self.landmarks[name] = lm
        rospy.loginfo(f"Added landmark '{name}': {lm}")

    def remove_landmark(self, name: str):
        if name in self.landmarks:
            del self.landmarks[name]
            rospy.loginfo(f"Removed landmark '{name}'.")
        else:
            rospy.logwarn(f"Landmark '{name}' not found.")

    def clear_landmarks(self):
        self.landmarks.clear()
        rospy.loginfo("All landmarks cleared.")

    def save_landmarks(self, file: Optional[str] = None):
        path = file or self.filename or "landmarks.csv"
        with open(path, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=["name", "x", "y", "theta"])
            writer.writeheader()
            for name, lm in self.landmarks.items():
                writer.writerow({"name": name, "x": lm.x, "y": lm.y, "theta": lm.theta})
        rospy.loginfo(f"Landmarks saved to {path}")

    def load_landmarks(self, file: str):
        self.filename = file
        count = 0
        with open(file, "r") as f:
            reader = csv.DictReader(f)
            for row in reader:
                self.landmarks[row["name"]] = Landmark(
                    float(row["x"]), float(row["y"]), float(row["theta"])
                )
                count += 1
        rospy.loginfo(f"Loaded {count} landmarks from {file}")

    def go_to_landmark(self, name: str):
        if name not in self.landmarks:
            rospy.logwarn(f"Landmark '{name}' not found.")
            return
        self.move_base_client.go_to(self.landmarks[name].to_pose())

    def stop(self):
        self.move_base_client.stop()

    def __str__(self):
        if not self.landmarks:
            return "(no landmarks)"
        return "\n".join([f"{n}: {lm}" for n, lm in self.landmarks.items()])


HELP_TEXT = __doc__.strip() if __doc__ else ""


def command_loop(manager: LandmarkManager):
    print(HELP_TEXT)
    while not rospy.is_shutdown():
        try:
            cmd = input(">>> ").strip()
        except (EOFError, KeyboardInterrupt):
            break
        if not cmd:
            continue

        args = cmd.split()
        head = args[0].lower()

        # help / exit
        if head == "help":
            print(HELP_TEXT)
            continue
        if head == "exit":
            break

        # aliases for navigation
        if head in ("go", "goto", "navigate"):
            # support "navigate to <name>"
            if len(args) >= 3 and args[1].lower() == "to":
                name = args[2]
            elif len(args) == 2:
                name = args[1]
            else:
                print("Usage: go <name>   or   navigate to <name>")
                continue
            manager.go_to_landmark(name)
            continue

        # stop
        if head == "stop":
            manager.stop()
            continue

        # list / clear / remove
        if head == "list":
            print(manager)
            continue
        if head == "clear":
            manager.clear_landmarks()
            continue
        if head == "remove" and len(args) == 2:
            manager.remove_landmark(args[1])
            continue

        # add (explicit or current)
        if head == "add":
            if len(args) == 2:
                manager.add_landmark(args[1])
            elif len(args) == 5:
                try:
                    x, y, th = float(args[2]), float(args[3]), float(args[4])
                except ValueError:
                    print("add <name> <x> <y> <theta>  (numbers required)")
                    continue
                manager.add_landmark(args[1], [x, y, th])
            else:
                print("Usage: add <name>  OR  add <name> <x> <y> <theta>")
            continue

        # save == alias for add (so 'save 1' captures current pose)
        if head == "save":
            if len(args) == 2:
                manager.add_landmark(args[1])
            elif len(args) == 5:
                try:
                    x, y, th = float(args[2]), float(args[3]), float(args[4])
                except ValueError:
                    print("save <name> <x> <y> <theta>  (numbers required)")
                    continue
                manager.add_landmark(args[1], [x, y, th])
            else:
                print("Usage: save <name>  OR  save <name> <x> <y> <theta>")
            continue

        # export / load files
        if head == "export":
            path = args[1] if len(args) == 2 else None
            manager.save_landmarks(path)
            continue
        if head == "load" and len(args) == 2:
            manager.load_landmarks(args[1])
            continue

        print("Invalid command. Type 'help'.")


def main():
    rospy.init_node("landmark_manager")
    filename = sys.argv[1] if len(sys.argv) > 1 else None
    manager = LandmarkManager(filename)
    command_loop(manager)


if __name__ == "__main__":
    main()
