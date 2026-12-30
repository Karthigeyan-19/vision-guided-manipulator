#include <memory>
#include <thread>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>

using MoveGroup =
    moveit::planning_interface::MoveGroupInterface;

// =============================================
// FUNCTION 1: Plan and execute a motion
// =============================================

bool plan_and_execute(
    MoveGroup &group,
    const rclcpp::Logger &logger,
    const std::string &task)
{
    group.setStartStateToCurrentState();

    MoveGroup::Plan plan;

    auto success = group.plan(plan);

    if (success != moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_ERROR(logger, "%s: Planning failed", task.c_str());
        return false;
    }

    RCLCPP_INFO(logger, "%s: Planning successful", task.c_str());

    auto execution = group.execute(plan);

    if (execution != moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_ERROR(logger, "%s: Execution failed", task.c_str());
        return false;
    }

    RCLCPP_INFO(logger, "%s: Completed", task.c_str());

    return true;
}

// =============================================
// FUNCTION 2: Move arm to a Cartesian pose
// =============================================

bool move_to_pose(
    MoveGroup &arm,
    const rclcpp::Logger &logger,
    double x,
    double y,
    double z)
{
    geometry_msgs::msg::Pose target;

    // Position
    target.position.x = x;
    target.position.y = y;
    target.position.z = z;

    // Downward hand orientation
    target.orientation.x = 1.0;
    target.orientation.y = 0.0;
    target.orientation.z = 0.0;
    target.orientation.w = 0.0;

    arm.setPoseReferenceFrame("panda_link0");

    if (!arm.setPoseTarget(target, "panda_hand"))
    {
        RCLCPP_ERROR(logger, "Invalid target pose");
        return false;
    }

    bool success = plan_and_execute(
        arm, logger, "Arm movement"
    );

    arm.clearPoseTargets();

    return success;
}

// =============================================
// FUNCTION 3: Control the gripper
// =============================================

bool control_gripper(
    MoveGroup &hand,
    const rclcpp::Logger &logger,
    bool open)
{
    std::string target = open ? "open" : "close";

    if (!hand.setNamedTarget(target))
    {
        RCLCPP_ERROR(logger, "Invalid gripper state");
        return false;
    }

    return plan_and_execute(
        hand, logger, "Gripper " + target
    );
}

// =============================================
// MAIN PROGRAM
// =============================================

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<rclcpp::Node>(
        "arm_control",
        rclcpp::NodeOptions()
            .automatically_declare_parameters_from_overrides(true)
    );

    auto logger = node->get_logger();

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);

    std::thread spinner([&executor]() {
        executor.spin();
    });

    int result = 0;

    try
    {
        // Separate arm and gripper planning groups
        MoveGroup arm(node, "panda_arm");
        MoveGroup hand(node, "hand");

        arm.setPlanningTime(5.0);
        arm.setMaxVelocityScalingFactor(0.1);
        arm.setMaxAccelerationScalingFactor(0.1);

        arm.setGoalPositionTolerance(0.005);
        arm.setGoalOrientationTolerance(0.02);

        hand.setPlanningTime(5.0);
        hand.setMaxVelocityScalingFactor(0.2);

        RCLCPP_INFO(logger, "Starting manipulation sequence");

        // Execute operations in sequence.
        // Stop if any stage fails.
        bool success =
            control_gripper(hand, logger, true) &&
            move_to_pose(arm, logger, 0.330, -0.046, 0.761) &&
            control_gripper(hand, logger, false) &&
            control_gripper(hand, logger, true);

        if (success)
        {
            RCLCPP_INFO(logger, "Entire sequence completed!");
        }
        else
        {
            RCLCPP_ERROR(logger, "Sequence stopped due to failure");
            result = 1;
        }
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(logger, "%s", e.what());
        result = 1;
    }

    executor.cancel();
    spinner.join();

    rclcpp::shutdown();

    return result;
}
