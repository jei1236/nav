#include "diff_drive_navigation/pid_controller.h"

PIDController::PIDController() : nh_("~") {
    // 默认PID参数
    kp_linear_ = 0.5;
    ki_linear_ = 0.0;
    kd_linear_ = 0.1;
    
    kp_angular_ = 1.0;
    ki_angular_ = 0.0;
    kd_angular_ = 0.2;
    
    // 默认速度限制
    max_linear_ = 0.5;   // 最大线速度 m/s
    min_linear_ = -0.2;  // 最小线速度 m/s（允许轻微后退）
    max_angular_ = 1.0;  // 最大角速度 rad/s
    min_angular_ = -1.0; // 最小角速度 rad/s
    
    // 初始化误差变量
    reset();
    
    // 从参数服务器加载参数
    nh_.getParam("kp_linear", kp_linear_);
    nh_.getParam("ki_linear", ki_linear_);
    nh_.getParam("kd_linear", kd_linear_);
    
    nh_.getParam("kp_angular", kp_angular_);
    nh_.getParam("ki_angular", ki_angular_);
    nh_.getParam("kd_angular", kd_angular_);
    
    nh_.getParam("max_linear", max_linear_);
    nh_.getParam("min_linear", min_linear_);
    nh_.getParam("max_angular", max_angular_);
    nh_.getParam("min_angular", min_angular_);
    
    ROS_INFO("PID Controller initialized with parameters:");
    ROS_INFO("Linear: kp=%.2f, ki=%.2f, kd=%.2f", kp_linear_, ki_linear_, kd_linear_);
    ROS_INFO("Angular: kp=%.2f, ki=%.2f, kd=%.2f", kp_angular_, ki_angular_, kd_angular_);
}

void PIDController::setPIDParameters(double kp_linear, double ki_linear, double kd_linear,
                                    double kp_angular, double ki_angular, double kd_angular) {
    kp_linear_ = kp_linear;
    ki_linear_ = ki_linear;
    kd_linear_ = kd_linear;
    
    kp_angular_ = kp_angular;
    ki_angular_ = ki_angular;
    kd_angular_ = kd_angular;
}

void PIDController::setVelocityLimits(double max_linear, double min_linear,
                                     double max_angular, double min_angular) {
    max_linear_ = max_linear;
    min_linear_ = min_linear;
    max_angular_ = max_angular;
    min_angular_ = min_angular;
}

void PIDController::reset() {
    prev_linear_error_ = 0.0;
    integral_linear_error_ = 0.0;
    prev_angular_error_ = 0.0;
    integral_angular_error_ = 0.0;
    last_time_ = ros::Time::now();
}

double PIDController::calculateDistance(double x1, double y1, double x2, double y2) {
    double dx = x2 - x1;
    double dy = y2 - y1;
    return sqrt(dx*dx + dy*dy);
}

double PIDController::calculateTargetAngle(double x1, double y1, double x2, double y2) {
    return atan2(y2 - y1, x2 - x1);
}

double PIDController::calculateAngleError(double current_yaw, double target_yaw) {
    double error = target_yaw - current_yaw;
    
    // 确保误差在[-π, π]范围内
    while (error > M_PI) error -= 2 * M_PI;
    while (error < -M_PI) error += 2 * M_PI;
    
    return error;
}

double PIDController::clamp(double value, double min_val, double max_val) {
    return std::max(min_val, std::min(value, max_val));
}

geometry_msgs::Twist PIDController::computeVelocity(
    const nav_msgs::Odometry& current_pose,
    const geometry_msgs::PoseStamped& target_pose,
    double distance_threshold,
    double angle_threshold) {
    
    geometry_msgs::Twist cmd_vel;
    
    // 获取当前时间和时间差
    ros::Time current_time = ros::Time::now();
    double dt = (current_time - last_time_).toSec();
    last_time_ = current_time;
    
    if (dt <= 0.0) {
        return cmd_vel; // 时间差无效，返回零速度
    }
    
    // 当前位置和姿态
    double current_x = current_pose.pose.pose.position.x;
    double current_y = current_pose.pose.pose.position.y;
    double current_yaw = tf::getYaw(current_pose.pose.pose.orientation);
    
    // 目标位置
    double target_x = target_pose.pose.position.x;
    double target_y = target_pose.pose.position.y;
    
    // 计算距离误差
    double distance_error = calculateDistance(current_x, current_y, target_x, target_y);
    
    // 如果到达目标点附近，停止运动
    if (distance_error < distance_threshold) {
        cmd_vel.linear.x = 0.0;
        cmd_vel.angular.z = 0.0;
        return cmd_vel;
    }
    
    // 计算角度误差
    double target_yaw = calculateTargetAngle(current_x, current_y, target_x, target_y);
    double angle_error = calculateAngleError(current_yaw, target_yaw);
    
    // 计算PID控制量 - 角速度
    integral_angular_error_ += angle_error * dt;
    double derivative_angular_error = (angle_error - prev_angular_error_) / dt;
    double angular_velocity = kp_angular_ * angle_error + 
                             ki_angular_ * integral_angular_error_ + 
                             kd_angular_ * derivative_angular_error;
    
    // 保存当前误差用于下次计算
    prev_angular_error_ = angle_error;
    
    // 仅当角度误差足够小时才允许前进
    double linear_velocity = 0.0;
    if (fabs(angle_error) < angle_threshold) {
        // 计算PID控制量 - 线速度
        integral_linear_error_ += distance_error * dt;
        double derivative_linear_error = (distance_error - prev_linear_error_) / dt;
        linear_velocity = kp_linear_ * distance_error + 
                         ki_linear_ * integral_linear_error_ + 
                         kd_linear_ * derivative_linear_error;
        
        // 保存当前误差用于下次计算
        prev_linear_error_ = distance_error;
    }
    
    // 限制速度在安全范围内
    cmd_vel.linear.x = clamp(linear_velocity, min_linear_, max_linear_);
    cmd_vel.angular.z = clamp(angular_velocity, min_angular_, max_angular_);
    
    return cmd_vel;
}
