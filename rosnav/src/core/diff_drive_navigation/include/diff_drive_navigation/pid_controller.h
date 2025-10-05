#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <tf/transform_datatypes.h>

class PIDController {
public:
    PIDController();
    
    // 设置PID参数
    void setPIDParameters(double kp_linear, double ki_linear, double kd_linear,
                          double kp_angular, double ki_angular, double kd_angular);
    
    // 设置速度限制
    void setVelocityLimits(double max_linear, double min_linear,
                           double max_angular, double min_angular);

    // 计算控制量
    geometry_msgs::Twist computeVelocity(
        const nav_msgs::Odometry& current_pose,
        const geometry_msgs::PoseStamped& target_pose,
        double distance_threshold=0.01,
        double angle_threshold=0.2);
    
    // 重置PID控制器
    void reset();

private:
    ros::NodeHandle nh_;
    
    // PID参数 - 线性速度
    double kp_linear_;
    double ki_linear_;
    double kd_linear_;
    
    // PID参数 - 角速度
    double kp_angular_;
    double ki_angular_;
    double kd_angular_;
    
    // 速度限制
    double max_linear_;
    double min_linear_;
    double max_angular_;
    double min_angular_;


    // PID状态变量
    double prev_linear_error_;
    double integral_linear_error_;
    double prev_angular_error_;
    double integral_angular_error_;
    ros::Time last_time_;
    
    // 计算两点之间的距离
    double calculateDistance(double x1, double y1, double x2, double y2);
    
    // 计算目标角度
    double calculateTargetAngle(double x1, double y1, double x2, double y2);
    
    // 计算角度误差（考虑角度周期性）
    double calculateAngleError(double current_yaw, double target_yaw);
    
    // 限制值在范围内
    double clamp(double value, double min_val, double max_val);
};

#endif // PID_CONTROLLER_H
