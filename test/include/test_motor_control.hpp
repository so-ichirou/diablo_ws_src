#ifndef TEST_MOTOR_CONTROL_HPP_
#define TEST_MOTOR_CONTROL_HPP_

#include <rclcpp/rclcpp.hpp>
#include <motion_msgs/msg/leg_motors.hpp>
#include <motion_msgs/msg/motion_ctrl.hpp>
#include <motion_msgs/msg/robot_status.hpp>
#include <chrono>
#include <cmath>

enum class DiabloPose {
    UNKNOWN = 0,           // 不明
    INITIALIZING = 1,      // 初期化中
    CRAWLING = 2,          // しゃがみ状態 (這う)
    STANDING = 3,          // 立ち状態
    TRANSITIONING = 4      // 遷移中 (立ち⇔しゃがみ)
};


enum class SequenceState {
    WAITING,        // 初期化待機中
    STANDING_UP,    // 立ち上がり中
    MOVING,         // 前進中
    ROTATING,       // 回転中
    CROUCHING,      // しゃがみ込み中
    DONE            // 完了
};

class TestMotorControl : public rclcpp::Node
{
public:
    TestMotorControl();

private:
    void sendStandUpCommand(double height = 0.6);
    void sendCrouchCommand(double height = 0.2);
    void sendMoveCommand(double forward, double rotation);
    void sendStopCommand();
    
    void mainLoop();
    void onWheelData(const motion_msgs::msg::LegMotors::SharedPtr msg);
    void onPoseData(const motion_msgs::msg::RobotStatus::SharedPtr msg);

    void runSequence();

    DiabloPose getCurrentPose() const { return current_pose_; }
    bool isPose(DiabloPose expected) const { return current_pose_ == expected; }
    double getElapsedTime();
    std::string poseToString(DiabloPose pose) const;

    rclcpp::Publisher<motion_msgs::msg::MotionCtrl>::SharedPtr cmd_pub_;
    rclcpp::Subscription<motion_msgs::msg::LegMotors>::SharedPtr wheel_sub_;
    rclcpp::Subscription<motion_msgs::msg::RobotStatus>::SharedPtr pose_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    double forward_speed_;   // 前進速度 [m/s]
    double rotation_speed_;  // 回転速度 [rad/s]

    double odom_x_, odom_y_, odom_yaw_;       // 現在位置・姿勢
    double rotation_start_yaw_;               // 回転開始時のヨー角
    double total_rotation_angle_;             // 累積回転角 [rad]

    double prev_left_wheel_pos_, prev_right_wheel_pos_;  // 前回値 [rad]
    bool wheel_data_ready_;                              // データ受信済みフラグ
    const double WHEEL_RADIUS = 0.083;   // ホイール半径 [m]
    const double WHEEL_BASE = 0.32;      // ホイールベース [m]

    DiabloPose current_pose_;    // 現在の姿勢
    bool pose_data_ready_;       // 姿勢データ受信済みフラグ

    SequenceState sequence_state_;       // 現在のシーケンス状態
    rclcpp::Time state_start_time_;      // 状態開始時刻
    int rotation_count_;                 // 完了した回転数
    const int TARGET_ROTATIONS = 10;     // 目標回転数

    const double POSE_CHANGE_TIMEOUT = 10.0;  // 姿勢変更のタイムアウト
    const double FORWARD_DURATION = 3.0;       // 前進時間
};

#endif  // TEST_MOTOR_CONTROL_HPP_