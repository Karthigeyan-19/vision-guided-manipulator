#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <geometry_msgs/msg/pose.hpp>

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<rclcpp::Node>("scene_control");
    auto logger = node->get_logger();

    // Declare configurable parameters
    std::string operation =
        node->declare_parameter<std::string>("operation", "add");

    std::string object_id =
        node->declare_parameter<std::string>(
            "object_id", "collision_box"
        );

    double x = node->declare_parameter<double>("x", 0.330);
    double y = node->declare_parameter<double>("y", -0.046);
    double z = node->declare_parameter<double>("z", 0.761);

    double size_x =
        node->declare_parameter<double>("size_x", 0.12);

    double size_y =
        node->declare_parameter<double>("size_y", 0.12);

    double size_z =
        node->declare_parameter<double>("size_z", 0.12);

    moveit::planning_interface::PlanningSceneInterface scene;

    moveit_msgs::msg::CollisionObject object;

    object.header.frame_id = "panda_link0";
    object.id = object_id;

    if (operation == "add")
    {
        if (size_x <= 0 || size_y <= 0 || size_z <= 0)
        {
            RCLCPP_ERROR(logger, "Invalid box dimensions");
            rclcpp::shutdown();
            return 1;
        }

        // Define obstacle geometry
        shape_msgs::msg::SolidPrimitive box;

        box.type = shape_msgs::msg::SolidPrimitive::BOX;
        box.dimensions = {size_x, size_y, size_z};

        // Define obstacle position
        geometry_msgs::msg::Pose pose;

        pose.position.x = x;
        pose.position.y = y;
        pose.position.z = z;
        pose.orientation.w = 1.0;

        object.pose.orientation.w = 1.0;

        object.primitives.push_back(box);
        object.primitive_poses.push_back(pose);

        object.operation =
            moveit_msgs::msg::CollisionObject::ADD;

        RCLCPP_INFO(
            logger,
            "Adding %s at [%.3f, %.3f, %.3f]",
            object_id.c_str(), x, y, z
        );
    }
    else if (operation == "remove")
    {
        object.operation =
            moveit_msgs::msg::CollisionObject::REMOVE;

        RCLCPP_INFO(
            logger,
            "Removing %s",
            object_id.c_str()
        );
    }
    else
    {
        RCLCPP_ERROR(logger, "Unknown operation");

        rclcpp::shutdown();
        return 1;
    }

    bool success = scene.applyCollisionObject(object);

    if (success)
    {
        RCLCPP_INFO(
            logger,
            "Planning scene updated successfully"
        );
    }
    else
    {
        RCLCPP_ERROR(
            logger,
            "Planning scene update failed"
        );
    }

    rclcpp::shutdown();

    return success ? 0 : 1;
}
