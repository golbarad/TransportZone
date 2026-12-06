#!/usr/bin/env python3
"""Проверяет остановку и продолжение движения в отдельном тестовом мире Gazebo."""

import unittest

import rospy
import rostest
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import DeleteModel, GetModelState, SetModelState, SpawnModel
from geometry_msgs.msg import Pose


class PlatformGuardTest(unittest.TestCase):
    def test_insert_and_remove_obstacle(self):
        rospy.wait_for_service("/platform/set_safe_state", timeout=30)
        move = rospy.ServiceProxy("/platform/set_safe_state", SetModelState)
        spawn = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
        remove = rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)
        get_state = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState)
        command = ModelState(model_name="mobile_platform", reference_frame="world")
        command.pose.orientation.w = 1
        command.pose.position.x = 0.1
        self.assertTrue(move(command).success)

        obstacle = """<sdf version="1.6"><model name="wall"><static>true</static>
          <link name="body"><collision name="box"><geometry><box>
          <size>0.1 1 1</size></box></geometry></collision></link></model></sdf>"""
        pose = Pose()
        pose.orientation.w = 1
        pose.position.x = 1
        pose.position.z = 0.5
        self.assertTrue(spawn("wall", obstacle, "", pose, "world").success)
        command.pose.position.x = 2  # Конечная поза свободна, препятствие стоит между точками.
        result = move(command)
        self.assertFalse(result.success)
        self.assertIn("wall", result.status_message)
        self.assertAlmostEqual(get_state("mobile_platform", "world").pose.position.x, 0.1)

        self.assertTrue(remove("wall").success)
        self.assertTrue(move(command).success)
        self.assertAlmostEqual(get_state("mobile_platform", "world").pose.position.x, 2)


if __name__ == "__main__":
    rospy.init_node("check_platform_guard")
    rostest.rosrun("polygon", "platform_guard", PlatformGuardTest)
