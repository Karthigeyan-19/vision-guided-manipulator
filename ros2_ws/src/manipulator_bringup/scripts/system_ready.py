#!/usr/bin/env python3

import math
import time
import sys

import rclpy

from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data

from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PointStamped, Pose
from shape_msgs.msg import SolidPrimitive

from controller_manager_msgs.srv import ListControllers

from moveit_msgs.action import (
    MoveGroup,
    ExecuteTrajectory
)

from moveit_msgs.msg import (
    CollisionObject,
    PlanningSceneComponents
)

from moveit_msgs.srv import (
    ApplyPlanningScene,
    GetPlanningScene
)


class SystemReady(Node):

    def __init__(self):

        super().__init__('system_ready')

        self.last_clock_ns = 0

        self.clock_wall_time = 0.0

        self.joint_wall_time = 0.0

        self.vision_wall_time = 0.0

        # Required simulated arm joints
        self.required_joints = {
            f'panda_joint{i}'
            for i in range(1, 8)
        }

        # Required ros2_control controllers
        self.required_controllers = {
            'joint_state_broadcaster',
            'panda_arm_controller',
            'panda_hand_controller'
        }

        # Simulation clock
        self.clock_subscriber = self.create_subscription(
            Clock,
            '/clock',
            self.clock_callback,
            qos_profile_sensor_data
        )

        # Robot joint states
        self.joint_subscriber = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_callback,
            qos_profile_sensor_data
        )

        # Perception output
        self.vision_subscriber = self.create_subscription(
            PointStamped,
            '/perception/object_center',
            self.vision_callback,
            qos_profile_sensor_data
        )

        # Controller manager
        self.controller_client = self.create_client(
            ListControllers,
            '/controller_manager/list_controllers'
        )

        # MoveIt planning services
        self.apply_scene_client = self.create_client(
            ApplyPlanningScene,
            '/apply_planning_scene'
        )

        self.get_scene_client = self.create_client(
            GetPlanningScene,
            '/get_planning_scene'
        )

        # MoveIt actions
        self.move_action = ActionClient(
            self,
            MoveGroup,
            '/move_action'
        )

        self.execute_action = ActionClient(
            self,
            ExecuteTrajectory,
            '/execute_trajectory'
        )


    def clock_callback(self, msg):

        stamp = (
            msg.clock.sec * 1_000_000_000
            + msg.clock.nanosec
        )

        if stamp > self.last_clock_ns:

            self.clock_wall_time = (
                time.monotonic()
            )

        self.last_clock_ns = stamp


    def joint_callback(self, msg):

        if self.required_joints.issubset(
            set(msg.name)
        ):

            self.joint_wall_time = (
                time.monotonic()
            )


    def vision_callback(self, msg):

        if msg.header.frame_id != 'panda_link0':

            return

        if all(
            math.isfinite(value)
            for value in [
                msg.point.x,
                msg.point.y,
                msg.point.z
            ]
        ):

            self.vision_wall_time = (
                time.monotonic()
            )


    def clock_ready(self):

        return (
            self.last_clock_ns > 0
            and time.monotonic() -
                self.clock_wall_time < 3.0
        )


    def joints_ready(self):

        return (
            self.joint_wall_time > 0.0
            and time.monotonic() -
                self.joint_wall_time < 3.0
        )


    def vision_ready(self):

        return (
            self.vision_wall_time > 0.0
            and time.monotonic() -
                self.vision_wall_time < 3.0
        )


    def call_service(self, client, request):

        if not client.service_is_ready():

            return None

        future = client.call_async(request)

        rclpy.spin_until_future_complete(
            self,
            future,
            timeout_sec=3.0
        )

        if not future.done():

            future.cancel()

            return None

        try:

            return future.result()

        except Exception:

            return None


    def controllers_ready(self):

        response = self.call_service(
            self.controller_client,
            ListControllers.Request()
        )

        if response is None:

            return False

        active = {
            controller.name
            for controller in response.controller
            if controller.state == 'active'
        }

        return self.required_controllers.issubset(
            active
        )


    def moveit_ready(self):

        return (
            self.move_action.server_is_ready()
            and self.execute_action.server_is_ready()
            and self.apply_scene_client.service_is_ready()
            and self.get_scene_client.service_is_ready()
        )


    # Automatically register the workbench
    def register_workbench(self):

        workbench = CollisionObject()

        workbench.header.frame_id = 'panda_link0'

        workbench.id = 'workbench'

        workbench.pose.orientation.w = 1.0

        primitive = SolidPrimitive()

        primitive.type = SolidPrimitive.BOX

        primitive.dimensions = [
            0.48,
            0.60,
            0.25
        ]

        pose = Pose()

        pose.position.x = 0.56

        pose.position.y = 0.0

        pose.position.z = 0.125

        pose.orientation.w = 1.0

        workbench.primitives.append(
            primitive
        )

        workbench.primitive_poses.append(
            pose
        )

        workbench.operation = (
            CollisionObject.ADD
        )

        request = ApplyPlanningScene.Request()

        request.scene.is_diff = True

        request.scene.robot_state.is_diff = True

        request.scene.world.collision_objects.append(
            workbench
        )

        response = self.call_service(
            self.apply_scene_client,
            request
        )

        if response is None or not response.success:

            return False

        # Verify that registration succeeded
        check = GetPlanningScene.Request()

        check.components.components = (
            PlanningSceneComponents.WORLD_OBJECT_NAMES
        )

        result = self.call_service(
            self.get_scene_client,
            check
        )

        if result is None:

            return False

        objects = {
            obj.id
            for obj in
            result.scene.world.collision_objects
        }

        return 'workbench' in objects


    def wait_until(
        self,
        label,
        condition,
        deadline
    ):

        self.get_logger().info(
            f'Waiting for {label}...'
        )

        while (
            rclpy.ok()
            and time.monotonic() < deadline
        ):

            if condition():

                self.get_logger().info(
                    f'{label}: READY'
                )

                return

            rclpy.spin_once(
                self,
                timeout_sec=0.25
            )

        raise RuntimeError(
            f'Startup timeout: {label}'
        )


    def verify_system(self):

        deadline = time.monotonic() + 120.0

        checks = [

            (
                'Simulation clock',
                self.clock_ready
            ),

            (
                'Robot controllers',
                self.controllers_ready
            ),

            (
                'Joint states',
                self.joints_ready
            ),

            (
                'MoveIt services and actions',
                self.moveit_ready
            ),

            (
                'Workbench collision object',
                self.register_workbench
            ),

            (
                'RGB-D perception',
                self.vision_ready
            )

        ]

        for label, condition in checks:

            self.wait_until(
                label,
                condition,
                deadline
            )

        # Recheck live data before declaring readiness
        if not (
            self.clock_ready()
            and self.joints_ready()
            and self.vision_ready()
        ):

            raise RuntimeError(
                'Live data interrupted during startup'
            )

        self.get_logger().info(
            '===================================='
        )

        self.get_logger().info(
            'VISION-GUIDED MANIPULATOR READY'
        )

        self.get_logger().info(
            '===================================='
        )


def main():

    rclpy.init()

    node = SystemReady()

    exit_code = 1

    try:

        node.verify_system()

        exit_code = 0

    except KeyboardInterrupt:

        pass

    except Exception as error:

        node.get_logger().error(
            str(error)
        )

    finally:

        node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()

    return exit_code


if __name__ == '__main__':

    sys.exit(main())
