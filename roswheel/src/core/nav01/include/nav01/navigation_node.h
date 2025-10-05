#ifndef NAVIGATION_NODE_H
#define NAVIGATION_NODE_H

#include <ros/ros.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/LaserScan.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <vector>
#include <string>
#include "nav01/a_star_planner.h"
#include "nav01/pid_controller.h"

class NavigationNode {
private:
    ros::NodeHandle nh;
    ros::NodeHandle private_nh;
    
    // 订阅器
    ros::Subscriber odom_sub;
    ros::Subscriber scan_sub;
    
    // 发布器
    ros::Publisher cmd_vel_pub;
    ros::Publisher path_pub;
    
    // TF变换
    tf2_ros::Buffer tf_buffer;
    tf2_ros::TransformListener tf_listener;
    
    // 机器人状态
    double x, y, yaw;  // 位置和姿态
    bool odom_received;
    
    // 激光雷达数据
    sensor_msgs::LaserScan latest_scan;
    bool scan_received;
    
    // 目标点
    double goal_x, goal_y;
    bool goal_set;
    
    // 路径规划和控制组件
    AStarPlanner* astar_planner;
    PIDController* linear_pid;   // 线性速度PID
    PIDController* angular_pid;  // 角速度PID
    
    // 规划的路径
    std::vector<std::pair<double, double>> current_path;
    int current_waypoint;
    
    // 地图参数
    int grid_width;
    int grid_height;
    double grid_resolution;
    
    // 导航参数
    double waypoint_tolerance;  // 到达路标点的容差
    double goal_tolerance;      // 到达目标点的容差
    double max_linear_speed;    // 最大线速度
    double max_angular_speed;   // 最大角速度
    
    // 从里程计更新机器人位置
    void odom_callback(const nav_msgs::Odometry::ConstPtr& msg);
    
    // 处理激光雷达数据用于避障
    void scan_callback(const sensor_msgs::LaserScan::ConstPtr& msg);
    
    // 创建障碍物网格
    void create_obstacle_grid();
    
    // 发布规划的路径
    void publish_path();
    
    // 计算到目标点的距离
    double distance_to_goal(double x1, double y1, double x2, double y2);
    
    // 计算到目标点的角度
    double angle_to_goal(double x1, double y1, double yaw1, double x2, double y2);

public:
    NavigationNode();
    ~NavigationNode();
    
    // 主循环
    void run();
    
    // 设置目标点
    void set_goal(double x, double y);
};

#endif // NAVIGATION_NODE_H
