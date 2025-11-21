#include "test_motor_control.hpp"

TestMotorControl::TestMotorControl() 
    : Node("test_motor_control"),
      forward_speed_(0.0),
      rotation_speed_(0.0),
      odom_x_(0.0), odom_y_(0.0), odom_yaw_(0.0),
      rotation_start_yaw_(0.0),
      total_rotation_angle_(0.0),
      prev_left_wheel_pos_(0.0),
      prev_right_wheel_pos_(0.0),
      wheel_data_ready_(false),
      current_pose_(DiabloPose::UNKNOWN),
      pose_data_ready_(false),
      sequence_state_(SequenceState::WAITING),
      rotation_count_(0)
{
    cmd_pub_ = this->create_publisher<motion_msgs::msg::MotionCtrl>(
        "/diablo/MotionCmd", 10);
    
    // Subscribers
    wheel_sub_ = this->create_subscription<motion_msgs::msg::LegMotors>(
        "/diablo/sensor/Motors", 10,
        std::bind(&TestMotorControl::onWheelData, this, std::placeholders::_1));
    
    pose_sub_ = this->create_subscription<motion_msgs::msg::RobotStatus>(
        "/diablo/sensor/Body_state", 10,
        std::bind(&TestMotorControl::onPoseData, this, std::placeholders::_1));
    
    // === Timer (100ms = 10Hz) ===
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&TestMotorControl::mainLoop, this));

    state_start_time_ = this->get_clock()->now();

    RCLCPP_INFO(this->get_logger(), "");
    RCLCPP_INFO(this->get_logger(), "╔════════════════════════════════════════╗");
    RCLCPP_INFO(this->get_logger(), "║  Diablo テストシーケンスノード        ║");
    RCLCPP_INFO(this->get_logger(), "╚════════════════════════════════════════╝");
    RCLCPP_INFO(this->get_logger(), "");
    RCLCPP_INFO(this->get_logger(), "📋 シーケンス:");
    RCLCPP_INFO(this->get_logger(), "  1️⃣  立ち上がり");
    RCLCPP_INFO(this->get_logger(), "  2️⃣  前進 (3秒)");
    RCLCPP_INFO(this->get_logger(), "  3️⃣  その場回転 (10回転)");
    RCLCPP_INFO(this->get_logger(), "  4️⃣  しゃがみ込み");
    RCLCPP_INFO(this->get_logger(), "  5️⃣  完了");
    RCLCPP_INFO(this->get_logger(), "");
    RCLCPP_INFO(this->get_logger(), "⏳ センサーデータ待機中...");
}

void TestMotorControl::onWheelData(const motion_msgs::msg::LegMotors::SharedPtr msg)
{
    // 初回データ: 基準値を設定
    if (!wheel_data_ready_) {
        prev_left_wheel_pos_ = msg->left_wheel_pos;
        prev_right_wheel_pos_ = msg->right_wheel_pos;
        wheel_data_ready_ = true;
        RCLCPP_INFO(this->get_logger(), "✅ ホイールエンコーダ初期化完了");
        return;
    }
    
    // ホイール移動量 [rad]
    double left_delta = msg->left_wheel_pos - prev_left_wheel_pos_;
    double right_delta = msg->right_wheel_pos - prev_right_wheel_pos_;
    
    prev_left_wheel_pos_ = msg->left_wheel_pos;
    prev_right_wheel_pos_ = msg->right_wheel_pos;
    
    // オドメトリ計算
    double linear_dist = (left_delta + right_delta) / 2.0 * WHEEL_RADIUS;
    double angular_dist = (right_delta - left_delta) / WHEEL_BASE * WHEEL_RADIUS;
    
    // 位置更新
    odom_x_ += linear_dist * cos(odom_yaw_);
    odom_y_ += linear_dist * sin(odom_yaw_);
    odom_yaw_ += angular_dist;
    
    // ヨー角を [-π, π] に正規化
    while (odom_yaw_ > M_PI) odom_yaw_ -= 2.0 * M_PI;
    while (odom_yaw_ < -M_PI) odom_yaw_ += 2.0 * M_PI;
    
    // 累積回転量を計算
    double yaw_diff = odom_yaw_ - rotation_start_yaw_;
    while (yaw_diff > M_PI) yaw_diff -= 2.0 * M_PI;
    while (yaw_diff < -M_PI) yaw_diff += 2.0 * M_PI;
    total_rotation_angle_ = std::abs(yaw_diff);
}

void TestMotorControl::onPoseData(const motion_msgs::msg::RobotStatus::SharedPtr msg)
{
    DiabloPose new_pose = DiabloPose::UNKNOWN;
    
    switch (msg->robot_mode_msg) {
        case 2:
            new_pose = DiabloPose::CRAWLING;
            break;
        case 3:
            new_pose = DiabloPose::STANDING;
            break;
        case 4:
        case 5:
            new_pose = DiabloPose::TRANSITIONING;
            break;
        default:
            new_pose = DiabloPose::UNKNOWN;
            break;
    }
    
    // 姿勢変化をログ出力
    if (new_pose != current_pose_) {
        RCLCPP_INFO(this->get_logger(), "🤖 姿勢変化: %s → %s",
                   poseToString(current_pose_).c_str(),
                   poseToString(new_pose).c_str());
        current_pose_ = new_pose;
    }
    
    pose_data_ready_ = true;
}

void TestMotorControl::sendStandUpCommand(double height)
{
    auto mode_msg = motion_msgs::msg::MotionCtrl();
    mode_msg.mode_mark = true;
    mode_msg.mode.stand_mode = true;
    cmd_pub_->publish(mode_msg);
    
    rclcpp::sleep_for(std::chrono::milliseconds(50));

    auto height_msg = motion_msgs::msg::MotionCtrl();
    height_msg.mode_mark = false;
    height_msg.value.up = height;
    height_msg.value.forward = 0.0;
    height_msg.value.left = 0.0;
    height_msg.value.roll = 0.0;
    height_msg.value.pitch = 0.0;
    height_msg.value.leg_split = 0.0;
    cmd_pub_->publish(height_msg);
    
    RCLCPP_INFO(this->get_logger(), "📤 立ち上がりコマンド送信 (高さ: %.2f m)", height);
}

void TestMotorControl::sendCrouchCommand(double height)
{
    auto mode_msg = motion_msgs::msg::MotionCtrl();
    mode_msg.mode_mark = true;
    mode_msg.mode.stand_mode = false;
    cmd_pub_->publish(mode_msg);
    
    rclcpp::sleep_for(std::chrono::milliseconds(50));
    
    auto height_msg = motion_msgs::msg::MotionCtrl();
    height_msg.mode_mark = false;
    height_msg.value.up = height;
    height_msg.value.forward = 0.0;
    height_msg.value.left = 0.0;
    height_msg.value.roll = 0.0;
    height_msg.value.pitch = 0.0;
    height_msg.value.leg_split = 0.0;
    cmd_pub_->publish(height_msg);
    
    RCLCPP_INFO(this->get_logger(), "📤 しゃがみコマンド送信 (高さ: %.2f m)", height);
}

void TestMotorControl::sendMoveCommand(double forward, double rotation)
{
    auto msg = motion_msgs::msg::MotionCtrl();
    msg.mode_mark = false;
    msg.value.forward = forward;
    msg.value.left = rotation;  // 回転制御
    msg.value.up = 0.0;
    msg.value.roll = 0.0;
    msg.value.pitch = 0.0;
    msg.value.leg_split = 0.0;
    
    cmd_pub_->publish(msg);
    forward_speed_ = forward;
    rotation_speed_ = rotation;
}

void TestMotorControl::sendStopCommand()
{
    sendMoveCommand(0.0, 0.0);
    
    // 確実に停止
    for (int i = 0; i < 3; ++i) {
        auto msg = motion_msgs::msg::MotionCtrl();
        msg.mode_mark = false;
        msg.value.forward = 0.0;
        msg.value.left = 0.0;
        msg.value.up = 0.0;
        msg.value.roll = 0.0;
        msg.value.pitch = 0.0;
        msg.value.leg_split = 0.0;
        cmd_pub_->publish(msg);
        rclcpp::sleep_for(std::chrono::milliseconds(50));
    }
}

void TestMotorControl::runSequence()
{
    double elapsed = getElapsedTime();
    
    switch (sequence_state_) {
        case SequenceState::WAITING:
            if (wheel_data_ready_ && pose_data_ready_ && elapsed > 2.0) {
                sequence_state_ = SequenceState::STANDING_UP;
                state_start_time_ = this->get_clock()->now();
                
                RCLCPP_INFO(this->get_logger(), "");
                RCLCPP_INFO(this->get_logger(), "╔════════════════════════════════════════╗");
                RCLCPP_INFO(this->get_logger(), "║  1️⃣  立ち上がり開始                  ║");
                RCLCPP_INFO(this->get_logger(), "╚════════════════════════════════════════╝");
                
                sendStandUpCommand(0.6);
            }
            break;
        case SequenceState::STANDING_UP:
            if (isPose(DiabloPose::STANDING) && elapsed > 1.0) {
                sequence_state_ = SequenceState::MOVING;
                state_start_time_ = this->get_clock()->now();
                
                RCLCPP_INFO(this->get_logger(), "");
                RCLCPP_INFO(this->get_logger(), "╔════════════════════════════════════════╗");
                RCLCPP_INFO(this->get_logger(), "║  ✅ 立ち上がり完了!                   ║");
                RCLCPP_INFO(this->get_logger(), "║  2️⃣  前進開始 (3秒間)                ║");
                RCLCPP_INFO(this->get_logger(), "╚════════════════════════════════════════╝");
            }
            else if (elapsed > POSE_CHANGE_TIMEOUT) {
                RCLCPP_WARN(this->get_logger(), "⚠️  立ち上がりタイムアウト (現在: %s)",
                           poseToString(current_pose_).c_str());
                sequence_state_ = SequenceState::MOVING;
                state_start_time_ = this->get_clock()->now();
            }
            break;
        case SequenceState::MOVING:
            sendMoveCommand(0.5, 0.0);  // 前進速度 0.5 m/s
            
            if (elapsed > FORWARD_DURATION) {
                sendStopCommand();
                
                sequence_state_ = SequenceState::ROTATING;
                state_start_time_ = this->get_clock()->now();
                rotation_start_yaw_ = odom_yaw_;
                total_rotation_angle_ = 0.0;
                rotation_count_ = 0;
                
                double distance = sqrt(odom_x_ * odom_x_ + odom_y_ * odom_y_);
                RCLCPP_INFO(this->get_logger(), "");
                RCLCPP_INFO(this->get_logger(), "╔════════════════════════════════════════╗");
                RCLCPP_INFO(this->get_logger(), "║  ✅ 前進完了! (%.2f m)               ║", distance);
                RCLCPP_INFO(this->get_logger(), "║  3️⃣  回転開始 (10回転)               ║");
                RCLCPP_INFO(this->get_logger(), "╚════════════════════════════════════════╝");
            }
            break;
        case SequenceState::ROTATING:
            sendMoveCommand(0.0, 0.5);  // 回転速度 0.5 rad/s
            
            // 回転カウント
            if (total_rotation_angle_ >= (rotation_count_ + 1) * 2.0 * M_PI) {
                rotation_count_++;
                RCLCPP_INFO(this->get_logger(), "🔄 回転完了: %d / %d", 
                           rotation_count_, TARGET_ROTATIONS);
            }
            
            // 目標回転数達成
            if (rotation_count_ >= TARGET_ROTATIONS) {
                sendStopCommand();
                
                sequence_state_ = SequenceState::CROUCHING;
                state_start_time_ = this->get_clock()->now();
                
                RCLCPP_INFO(this->get_logger(), "");
                RCLCPP_INFO(this->get_logger(), "╔════════════════════════════════════════╗");
                RCLCPP_INFO(this->get_logger(), "║  ✅ 10回転完了!                       ║");
                RCLCPP_INFO(this->get_logger(), "║  4️⃣  しゃがみ込み開始                ║");
                RCLCPP_INFO(this->get_logger(), "╚════════════════════════════════════════╝");
                
                sendCrouchCommand(0.2);
            }
            // タイムアウト (60秒)
            else if (elapsed > 60.0) {
                RCLCPP_WARN(this->get_logger(), "⚠️  回転タイムアウト (%d回転完了)",
                           rotation_count_);
                sendStopCommand();
                sequence_state_ = SequenceState::CROUCHING;
                state_start_time_ = this->get_clock()->now();
                sendCrouchCommand(0.2);
            }
            break;
        case SequenceState::CROUCHING:
            // Crawling 状態になったら完了
            if (isPose(DiabloPose::CRAWLING) && elapsed > 1.0) {
                sequence_state_ = SequenceState::DONE;
                
                RCLCPP_INFO(this->get_logger(), "");
                RCLCPP_INFO(this->get_logger(), "╔════════════════════════════════════════╗");
                RCLCPP_INFO(this->get_logger(), "║  ✅ しゃがみ込み完了!                 ║");
                RCLCPP_INFO(this->get_logger(), "║  🎉 シーケンス完了!                  ║");
                RCLCPP_INFO(this->get_logger(), "╚════════════════════════════════════════╝");
                RCLCPP_INFO(this->get_logger(), "");
                RCLCPP_INFO(this->get_logger(), "📊 最終結果:");
                RCLCPP_INFO(this->get_logger(), "  位置: (%.3f, %.3f) m", odom_x_, odom_y_);
                RCLCPP_INFO(this->get_logger(), "  姿勢: %.1f°", odom_yaw_ * 180.0 / M_PI);
                RCLCPP_INFO(this->get_logger(), "  総移動距離: %.3f m",
                           sqrt(odom_x_ * odom_x_ + odom_y_ * odom_y_));
                RCLCPP_INFO(this->get_logger(), "  回転回数: %d 回転", rotation_count_);
            }
            // タイムアウト
            else if (elapsed > POSE_CHANGE_TIMEOUT) {
                RCLCPP_WARN(this->get_logger(), "⚠️  しゃがみ込みタイムアウト (現在: %s)",
                           poseToString(current_pose_).c_str());
                sequence_state_ = SequenceState::DONE;
            }
            break;
        case SequenceState::DONE:
            // 何もしない (完了状態を維持)
            break;
    }
}

void TestMotorControl::mainLoop()
{
    runSequence();
    
    // 移動中はコマンドを継続送信
    if (sequence_state_ == SequenceState::MOVING || 
        sequence_state_ == SequenceState::ROTATING) {
        sendMoveCommand(forward_speed_, rotation_speed_);
    }
}

double TestMotorControl::getElapsedTime()
{
    return (this->get_clock()->now() - state_start_time_).seconds();
}

std::string TestMotorControl::poseToString(DiabloPose pose) const
{
    switch (pose) {
        case DiabloPose::UNKNOWN: return "不明";
        case DiabloPose::INITIALIZING: return "初期化中";
        case DiabloPose::CRAWLING: return "しゃがみ";
        case DiabloPose::STANDING: return "立ち";
        case DiabloPose::TRANSITIONING: return "遷移中";
        default: return "???";
    }
}

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    
    auto node = std::make_shared<TestMotorControl>();
    rclcpp::spin(node);
    
    rclcpp::shutdown();
    return 0;
}