#!/usr/bin/env python

from __future__ import print_function

import rospy
import sys
import copy
import math
import moveit_commander

import moveit_msgs.msg
from moveit_msgs.msg import Constraints, JointConstraint, PositionConstraint, OrientationConstraint, BoundingVolume
from sensor_msgs.msg import JointState
from moveit_msgs.msg import RobotState, CollisionObject
import geometry_msgs.msg
from geometry_msgs.msg import Quaternion, Pose
from std_msgs.msg import String
from moveit_commander.conversions import pose_to_list

from ur10e_rg2_moveit.srv import MoverService, MoverServiceRequest, MoverServiceResponse

joint_names = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']

if sys.version_info >= (3, 0):
    def planCompat(plan):
        return plan[1]
else:
    def planCompat(plan):
        return plan

"""
    Callback function to log the received collision object message.
    Given the start angles of the robot, plan a trajectory that ends at the destination pose.
"""
def collision_callback(msg):
    rospy.loginfo("Received a new collision object message:")
    rospy.loginfo("ID: %s", msg.id)
    if len(msg.mesh_poses) > 0:
        pose = msg.mesh_poses[0]
        rospy.loginfo("Pose: position - x=%f, y=%f, z=%f", pose.position.x, pose.position.y, pose.position.z)
        rospy.loginfo("Pose: orientation - x=%f, y=%f, z=%f, w=%f", pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)

def plan_trajectory(move_group, destination_pose, start_joint_angles, planning_time_per_try=30.0, max_total_time=180.0):
    """
    Plans a trajectory with retries for up to max_total_time.
    Logs attempts and results for better tracking and debugging.
    """
    start_time = rospy.Time.now()

    attempt = 0
    while (rospy.Time.now() - start_time).to_sec() < max_total_time:
        attempt += 1
        rospy.loginfo(f"Starting planning attempt {attempt}...")
        try:
            current_joint_state = JointState()
            current_joint_state.name = joint_names
            current_joint_state.position = start_joint_angles

            moveit_robot_state = RobotState()
            moveit_robot_state.joint_state = current_joint_state
            move_group.set_start_state(moveit_robot_state)

            move_group.set_planner_id("RRTstar")
            move_group.set_planning_time(planning_time_per_try)

            move_group.set_pose_target(destination_pose)
            plan = move_group.plan()

            # Check if plan was successful
            if plan and plan[1].joint_trajectory.points:
                rospy.loginfo(f"Planning attempt {attempt} succeeded.")
                return planCompat(plan)
            else:
                rospy.logwarn(f"Planning attempt {attempt} failed: No valid trajectory points found.")
                continue

        except Exception as e:
            rospy.logwarn(f"Planning attempt {attempt} failed with exception: {e}")

    # ⛔ HẾT 3 PHÚT → FAIL
    rospy.logerr(f"Trajectory planning failed after {attempt} attempts, exceeding {max_total_time} seconds retry limit.")
    raise Exception(f"Trajectory planning failed: exceeded {max_total_time} seconds retry limit")

def plan_pick_and_place(req):
    response = MoverServiceResponse()

    group_name = "arm"
    move_group = moveit_commander.MoveGroupCommander(group_name)

    current_robot_joint_configuration = req.joints_input.joints

    # Pre grasp - position gripper directly above target object
    rospy.loginfo("Planning pre-grasp pose...")
    pre_grasp_pose = plan_trajectory(move_group, req.pick_pose, current_robot_joint_configuration)
    
    if not pre_grasp_pose.joint_trajectory.points:
        return response

    previous_ending_joint_angles = pre_grasp_pose.joint_trajectory.points[-1].positions

    # Grasp - lower gripper so that fingers are on either side of object
    rospy.loginfo("Planning grasp pose...")
    pick_pose = copy.deepcopy(req.pick_pose)
    pick_pose.position.z -= 0.05  # Static value coming from Unity, TODO: pass along with request
    grasp_pose = plan_trajectory(move_group, pick_pose, previous_ending_joint_angles)
    
    if not grasp_pose.joint_trajectory.points:
        return response

    previous_ending_joint_angles = grasp_pose.joint_trajectory.points[-1].positions

    # Pick Up - raise gripper back to the pre grasp position
    rospy.loginfo("Planning pick-up pose...")
    pick_up_pose = plan_trajectory(move_group, req.pick_pose, previous_ending_joint_angles)
    
    if not pick_up_pose.joint_trajectory.points:
        return response

    previous_ending_joint_angles = pick_up_pose.joint_trajectory.points[-1].positions

    # Place - move gripper to desired placement position
    rospy.loginfo("Planning place pose...")
    place_pose = plan_trajectory(move_group, req.place_pose, previous_ending_joint_angles)

    if not place_pose.joint_trajectory.points:
        return response

    # If trajectory planning worked for all pick and place stages, add plan to response
    response.trajectories.append(pre_grasp_pose)
    response.trajectories.append(grasp_pose)
    response.trajectories.append(pick_up_pose)
    response.trajectories.append(place_pose)

    move_group.clear_pose_targets()

    return response

def moveit_server():
    """
    Initialize the moveit server and set up the collision object subscriber.
    """
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node('ur10e_rg2_moveit_server')

    # Set up the service for trajectory planning
    s = rospy.Service('ur10e_rg2_moveit', MoverService, plan_pick_and_place)
    print("Ready to plan")

    # Set up the subscriber for collision objects
    rospy.Subscriber("/collision_object", CollisionObject, collision_callback)

    rospy.spin()

if __name__ == "__main__":
    moveit_server()

