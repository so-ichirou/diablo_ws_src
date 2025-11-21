#include "../include/navigation_controller.hpp"

NavigationController::NavigationController() : Node("navigation_controller"), has_goal_(false)
{
    // Create subscriber for /goal_pose topic
    goal_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/goal_pose", 10,
        std::bind(&NavigationController::goalPoseCallback, this, std::placeholders::_1)
    );

    RCLCPP_INFO(this->get_logger(), "Navigation Controller started. Waiting for goal_pose...");
}

void NavigationController::goalPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
    RCLCPP_INFO(this->get_logger(), "Received goal pose from rviz2:");
    RCLCPP_INFO(this->get_logger(), "  Position: x=%.2f, y=%.2f, z=%.2f",
                msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
    RCLCPP_INFO(this->get_logger(), "  Orientation: x=%.2f, y=%.2f, z=%.2f, w=%.2f",
                msg->pose.orientation.x, msg->pose.orientation.y, 
                msg->pose.orientation.z, msg->pose.orientation.w);
    RCLCPP_INFO(this->get_logger(), "  Frame: %s", msg->header.frame_id.c_str());
    
    // Store the goal
    current_goal_ = *msg;
    has_goal_ = true;
    
    RCLCPP_INFO(this->get_logger(), "Goal stored successfully!");
}


int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<NavigationController>());
    rclcpp::shutdown();
    return 0;
}
