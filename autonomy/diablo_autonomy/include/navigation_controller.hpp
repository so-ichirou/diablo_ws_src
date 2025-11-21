#ifndef DIABLO_AUTONOMY__NAVIGATION_CONTROLLER_HPP_
#define DIABLO_AUTONOMY__NAVIGATION_CONTROLLER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>

class NavigationController : public rclcpp::Node
{
public:
    NavigationController();
    ~NavigationController() = default;

private:
    // Subscribers
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_sub_;
    
    // Callback
    void goalPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    
    // Member variables
    geometry_msgs::msg::PoseStamped current_goal_;
    bool has_goal_;
};

#endif  // DIABLO_AUTONOMY__NAVIGATION_CONTROLLER_HPP_
