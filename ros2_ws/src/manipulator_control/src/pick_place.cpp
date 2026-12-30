#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>

#include <thread>
#include <chrono>
#include <string>
#include <vector>
#include <stdexcept>
#include <cmath>
#include <mutex>
#include <condition_variable>
#include <optional>
#include <memory>
#include <cstdint>

using MoveGroup =
    moveit::planning_interface::MoveGroupInterface;

using Point = geometry_msgs::msg::Point;

using namespace std::chrono_literals;


// Read configurable ROS parameters
template<typename T>
T parameter(
    const rclcpp::Node::SharedPtr& node,
    const std::string& name,
    const T& default_value)
{
    if (node->has_parameter(name))
    {
        return node->get_parameter(name).get_value<T>();
    }

    return node->declare_parameter<T>(
        name, default_value);
}


// Calculate distance between two 3D points
double point_distance(
    const Point& a,
    const Point& b)
{
    return std::hypot(
        a.x - b.x,
        a.y - b.y,
        a.z - b.z);
}


// Validate detected object workspace
bool valid_object_position(const Point& point)
{
    if (!std::isfinite(point.x) ||
        !std::isfinite(point.y) ||
        !std::isfinite(point.z))
    {
        return false;
    }

    return
        point.x >= 0.39 &&
        point.x <= 0.70 &&
        point.y >= -0.24 &&
        point.y <= 0.24 &&
        point.z >= 0.25 &&
        point.z <= 0.29;
}


// Store multiple perception measurements
struct DetectionCollector
{
    std::mutex mutex;

    std::condition_variable condition;

    std::vector<Point> samples;

    std::optional<Point> result;

    std::int64_t last_stamp = -1;
};


// Obtain a stable object position from vision
std::optional<Point> get_vision_target(
    const rclcpp::Node::SharedPtr& node)
{
    auto collector =
        std::make_shared<DetectionCollector>();

    auto subscription =
        node->create_subscription<
            geometry_msgs::msg::PointStamped>(

        "/perception/object_center",

        rclcpp::SensorDataQoS(),

        [collector, node](
            geometry_msgs::msg::PointStamped::ConstSharedPtr msg)
        {
            std::lock_guard<std::mutex> lock(
                collector->mutex);

            if (collector->result.has_value())
            {
                return;
            }

            // Check the reference frame
            if (msg->header.frame_id != "panda_link0")
            {
                collector->samples.clear();
                return;
            }

            // Check measurement freshness
            const auto stamp =
                rclcpp::Time(msg->header.stamp);

            const auto stamp_ns =
                stamp.nanoseconds();

            const double age =

                static_cast<double>(
                    node->now().nanoseconds() - stamp_ns
                ) * 1e-9;

            if (stamp_ns <= 0 ||
                age > 1.0 ||
                age < -0.1)
            {
                collector->samples.clear();
                return;
            }

            // Reject duplicate or out-of-order messages
            if (stamp_ns <= collector->last_stamp)
            {
                return;
            }

            // Reset if detection stream was interrupted
            if (collector->last_stamp >= 0 &&
                stamp_ns - collector->last_stamp >
                500000000)
            {
                collector->samples.clear();
            }

            collector->last_stamp = stamp_ns;

            const Point& point = msg->point;

            // Check allowed workspace
            if (!valid_object_position(point))
            {
                collector->samples.clear();
                return;
            }

            // Check stability between measurements
            if (!collector->samples.empty())
            {
                double distance = point_distance(
                    point,
                    collector->samples.front()
                );

                if (distance > 0.005)
                {
                    collector->samples.clear();
                }
            }

            collector->samples.push_back(point);

            // Require five consistent measurements
            if (collector->samples.size() >= 5)
            {
                Point average;

                for (const auto& sample :
                     collector->samples)
                {
                    average.x += sample.x;
                    average.y += sample.y;
                    average.z += sample.z;
                }

                double count =
                    static_cast<double>(
                        collector->samples.size());

                average.x /= count;
                average.y /= count;
                average.z /= count;

                collector->result = average;

                collector->condition.notify_one();
            }
        }
    );

    RCLCPP_INFO(
        node->get_logger(),
        "Waiting for stable object detection..."
    );

    std::unique_lock<std::mutex> lock(
        collector->mutex);

    bool received =
        collector->condition.wait_for(

        lock,
        20s,

        [&collector]()
        {
            return collector->result.has_value();
        }
    );

    if (!received)
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "No stable and valid vision target received."
        );

        return std::nullopt;
    }

    return collector->result;
}


// Create downward-facing hand pose
geometry_msgs::msg::Pose create_pose(
    double x,
    double y,
    double z)
{
    geometry_msgs::msg::Pose pose;

    pose.position.x = x;
    pose.position.y = y;
    pose.position.z = z;

    pose.orientation.x = 1.0;
    pose.orientation.y = 0.0;
    pose.orientation.z = 0.0;
    pose.orientation.w = 0.0;

    return pose;
}


// Plan and execute normal movement
bool plan_and_execute(
    MoveGroup& group,
    const rclcpp::Logger& logger,
    const std::string& task)
{
    RCLCPP_INFO(
        logger, "%s: Planning...", task.c_str());

    group.setStartStateToCurrentState();

    MoveGroup::Plan plan;

    auto planning_result = group.plan(plan);

    if (planning_result !=
        moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_ERROR(
            logger, "%s: Planning failed", task.c_str());

        return false;
    }

    auto execution_result = group.execute(plan);

    if (execution_result !=
        moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_ERROR(
            logger, "%s: Execution failed", task.c_str());

        return false;
    }

    RCLCPP_INFO(
        logger, "%s: Completed", task.c_str());

    std::this_thread::sleep_for(500ms);

    return true;
}


// Move to a specified hand pose
bool move_to_pose(
    MoveGroup& arm,
    const rclcpp::Logger& logger,
    double x,
    double y,
    double z,
    const std::string& task)
{
    auto target = create_pose(x, y, z);

    if (!arm.setPoseTarget(target, "panda_hand"))
    {
        RCLCPP_ERROR(logger, "Invalid pose target");

        return false;
    }

    bool success =
        plan_and_execute(arm, logger, task);

    arm.clearPoseTargets();

    return success;
}


// Execute straight Cartesian movement
bool move_cartesian(
    MoveGroup& arm,
    const rclcpp::Logger& logger,
    double x,
    double y,
    double z,
    const std::string& task)
{
    arm.clearPoseTargets();

    arm.setStartStateToCurrentState();

    std::vector<geometry_msgs::msg::Pose> waypoints;

    waypoints.push_back(create_pose(x, y, z));

    moveit_msgs::msg::RobotTrajectory trajectory;

    double fraction = arm.computeCartesianPath(

        waypoints,
        0.005,
        0.0,
        trajectory,
        true
    );

    RCLCPP_INFO(
        logger,
        "%s: Cartesian path %.2f%%",
        task.c_str(),
        fraction * 100.0
    );

    if (!std::isfinite(fraction) ||
        fraction < 0.999999 ||
        trajectory.joint_trajectory.points.empty())
    {
        RCLCPP_ERROR(
            logger,
            "%s: Incomplete Cartesian path",
            task.c_str()
        );

        return false;
    }

    auto result = arm.execute(trajectory);

    if (result !=
        moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_ERROR(
            logger, "%s: Execution failed", task.c_str());

        return false;
    }

    RCLCPP_INFO(
        logger, "%s: Completed", task.c_str());

    std::this_thread::sleep_for(500ms);

    return true;
}


// Open gripper
bool open_gripper(
    MoveGroup& hand,
    const rclcpp::Logger& logger)
{
    if (!hand.setNamedTarget("open"))
    {
        return false;
    }

    return plan_and_execute(
        hand, logger, "Open gripper");
}


// Grasp object
bool grasp_cube(
    MoveGroup& hand,
    const rclcpp::Logger& logger,
    double finger_position)
{
    if (!hand.setJointValueTarget(
            "panda_finger_joint1",
            finger_position))
    {
        RCLCPP_ERROR(logger, "Invalid gripper target");

        return false;
    }

    return plan_and_execute(
        hand, logger, "Grasp cube");
}


// Main program
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    auto node = rclcpp::Node::make_shared(

        "pick_place",

        rclcpp::NodeOptions()
            .automatically_declare_parameters_from_overrides(true)
    );

    auto logger = node->get_logger();

    rclcpp::executors::SingleThreadedExecutor executor;

    executor.add_node(node);

    std::thread spinner([&executor]()
    {
        executor.spin();
    });

    int exit_code = 1;

    try
    {
        MoveGroup arm(node, "panda_arm");

        MoveGroup hand(node, "hand");

        arm.setPoseReferenceFrame("panda_link0");

        if (!arm.setEndEffectorLink("panda_hand"))
        {
            throw std::runtime_error(
                "Invalid end-effector link");
        }

        arm.setPlanningTime(5.0);

        arm.setNumPlanningAttempts(10);

        arm.setMaxVelocityScalingFactor(0.10);

        arm.setMaxAccelerationScalingFactor(0.10);

        arm.setGoalPositionTolerance(0.002);

        arm.setGoalOrientationTolerance(0.02);

        hand.setPlanningTime(5.0);

        hand.setMaxVelocityScalingFactor(0.20);


        // Select operating mode
        const bool vision_guided =
            parameter(node, "vision_guided", false);

        const bool lift_only =
            parameter(node, "lift_only", false);


        // Default predefined target
        double pick_x =
            parameter(node, "pick_x", 0.50);

        double pick_y =
            parameter(node, "pick_y", -0.15);

        double grasp_z =
            parameter(node, "grasp_z", 0.375);


        // Fixed placement target
        const double place_x =
            parameter(node, "place_x", 0.50);

        const double place_y =
            parameter(node, "place_y", 0.15);

        const double place_grasp_z =
            parameter(node, "place_grasp_z", 0.375);

        const double lift_z =
            parameter(node, "lift_z", 0.50);

        const double finger_position =
            parameter(node, "finger_position", 0.018);

        const double hand_offset =
            parameter(node, "hand_offset", 0.105);


        // Acquire visual target automatically
        if (vision_guided)
        {
            RCLCPP_INFO(
                logger, "VISION-GUIDED MODE");

            auto target = get_vision_target(node);

            if (!target.has_value())
            {
                throw std::runtime_error(
                    "No valid object position. Aborting.");
            }

            pick_x = target->x;

            pick_y = target->y;

            grasp_z = target->z + hand_offset;

            RCLCPP_INFO(
                logger,
                "Detected cube centre: "
                "X=%.4f Y=%.4f Z=%.4f",
                target->x,
                target->y,
                target->z
            );
        }
        else
        {
            RCLCPP_INFO(
                logger, "PREDEFINED MODE");
        }


        // Reject invalid lift height
        if (lift_z < grasp_z + 0.05 ||
            lift_z < place_grasp_z + 0.05)
        {
            throw std::runtime_error(
                "Insufficient lift clearance");
        }

        // Reject overlapping pick and place locations
        if (vision_guided && !lift_only &&
            std::hypot(
                pick_x - place_x,
                pick_y - place_y
            ) < 0.07)
        {
            throw std::runtime_error(
                "Object is already near the placement target");
        }


        RCLCPP_INFO(
            logger,
            "Grasp target: X=%.4f Y=%.4f Z=%.4f",
            pick_x,
            pick_y,
            grasp_z
        );

        RCLCPP_INFO(
            logger,
            "Starting pick-and-place sequence");


        // PHASE 1: Pick and lift
        bool success =

            open_gripper(hand, logger)

            && move_to_pose(
                arm, logger,
                pick_x, pick_y, lift_z,
                "Approach cube")

            && move_cartesian(
                arm, logger,
                pick_x, pick_y, grasp_z,
                "Descend towards cube")

            && grasp_cube(
                hand, logger,
                finger_position)

            && move_cartesian(
                arm, logger,
                pick_x, pick_y, lift_z,
                "Lift cube");


        if (success)
        {
            RCLCPP_INFO(
                logger,
                "Lift movement completed.");

            std::this_thread::sleep_for(3s);
        }


        // PHASE 2: Transfer and place
        if (success && !lift_only)
        {
            success =

                move_cartesian(
                    arm, logger,
                    place_x, place_y, lift_z,
                    "Transfer cube")

                && move_cartesian(
                    arm, logger,
                    place_x, place_y, place_grasp_z,
                    "Lower cube")

                && open_gripper(hand, logger)

                && move_cartesian(
                    arm, logger,
                    place_x, place_y, lift_z,
                    "Retreat");
        }


        if (success)
        {
            RCLCPP_INFO(
                logger,
                "All requested robot movements completed!"
            );

            exit_code = 0;
        }
        else
        {
            RCLCPP_ERROR(
                logger,
                "Sequence aborted after movement failure."
            );
        }
    }

    catch (const std::exception& error)
    {
        RCLCPP_ERROR(logger, "%s", error.what());
    }

    executor.cancel();

    spinner.join();

    rclcpp::shutdown();

    return exit_code;
}
