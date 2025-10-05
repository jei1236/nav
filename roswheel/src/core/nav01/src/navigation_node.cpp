#include "nav01/navigation_node.h"
#include <tf2/convert.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <cmath>
#include <iostream>

NavigationNode::NavigationNode() : tf_listener(tf_buffer), odom_received(false), 
                                   scan_received(false), goal_set(false),
                                   current_waypoint(0), tf_buffer(ros::Duration(10.0)) {
    // 读取参数
    private_nh.param("grid_width", grid_width, 100);
    private_nh.param("grid_height", grid_height, 100);
    private_nh.param("grid_resolution", grid_resolution, 0.1);  // 10cm per cell
    private_nh.param("waypoint_tolerance", waypoint_tolerance, 0.2);  // 20cm
    private_nh.param("goal_tolerance", goal_tolerance, 0.1);      // 10cm
    private_nh.param("max_linear_speed", max_linear_speed, 0.5);  // 0.5 m/s
    private_nh.param("max_angular_speed", max_angular_speed, 1.0);  // 1.0 rad/s
    
    // PID参数
    double linear_kp, linear_ki, linear_kd;
    double angular_kp, angular_ki, angular_kd;
    private_nh.param("linear_kp", linear_kp, 1.0);
    private_nh.param("linear_ki", linear_ki, 0.0);
    private_nh.param("linear_kd", linear_kd, 0.1);
    private_nh.param("angular_kp", angular_kp, 2.0);
    private_nh.param("angular_ki", angular_ki, 0.0);
    private_nh.param("angular_kd", angular_kd, 0.2);
    
    // 初始化规划器和控制器
    astar_planner = new AStarPlanner(grid_width, grid_height, grid_resolution);
    linear_pid = new PIDController(linear_kp, linear_ki, linear_kd, 0, max_linear_speed);
    angular_pid = new PIDController(angular_kp, angular_ki, angular_kd, -max_angular_speed, max_angular_speed);
    
    // 设置订阅器和发布器
    odom_sub = nh.subscribe("/odom", 10, &NavigationNode::odom_callback, this);
    scan_sub = nh.subscribe("/scan", 10, &NavigationNode::scan_callback, this);
    cmd_vel_pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
    path_pub = nh.advertise<nav_msgs::Path>("/planned_path", 10);
    
    ROS_INFO("Navigation node initialized");
}

NavigationNode::~NavigationNode() {
    delete astar_planner;
    delete linear_pid;
    delete angular_pid;
}

void NavigationNode::odom_callback(const nav_msgs::Odometry::ConstPtr& msg) {
    // 获取位置
    x = msg->pose.pose.position.x;
    y = msg->pose.pose.position.y;
    
    // 从四元数获取偏航角
    tf2::Quaternion quat;
    tf2::fromMsg(msg->pose.pose.orientation, quat);
    tf2::Matrix3x3 m(quat);
    double roll, pitch;
    m.getRPY(roll, pitch, yaw);
    
    odom_received = true;
}

void NavigationNode::scan_callback(const sensor_msgs::LaserScan::ConstPtr& msg) {
    latest_scan = *msg;
    scan_received = true;
    
    // 更新障碍物网格
    create_obstacle_grid();
}

void NavigationNode::create_obstacle_grid() {
    if (!odom_received) return;
    
    std::vector<std::vector<bool>> grid(grid_height, std::vector<bool>(grid_width, false));
    
    // 将激光雷达数据转换为障碍物
    int num_ranges = latest_scan.ranges.size();
    for (int i = 0; i < num_ranges; ++i) {
        float range = latest_scan.ranges[i];
        
        // 过滤无效数据
        if (range < latest_scan.range_min || range > latest_scan.range_max)
            continue;
        
        // 计算障碍物在世界坐标系中的位置
        double angle = latest_scan.angle_min + i * latest_scan.angle_increment;
        double ox = x + range * cos(yaw + angle);
        double oy = y + range * sin(yaw + angle);
        
        // 转换为网格坐标
        auto [grid_x, grid_y] = astar_planner->world_to_grid(ox, oy);
        
        // 标记障碍物及其周围网格
        for (int dx = -1; dx <= 1; ++dx) {
            for (int dy = -1; dy <= 1; ++dy) {
                int nx = grid_x + dx;
                int ny = grid_y + dy;
                if (nx >= 0 && nx < grid_width && ny >= 0 && ny < grid_height) {
                    grid[ny][nx] = true;
                }
            }
        }
    }
    
    // 设置规划器的障碍物网格
    astar_planner->set_obstacle_grid(grid);
}

void NavigationNode::publish_path() {
    nav_msgs::Path path_msg;
    path_msg.header.frame_id = "odom";
    path_msg.header.stamp = ros::Time::now();
    
    for (auto& waypoint : current_path) {
        geometry_msgs::PoseStamped pose;
        pose.header = path_msg.header;
        pose.pose.position.x = waypoint.first;
        pose.pose.position.y = waypoint.second;
        pose.pose.position.z = 0.0;
        pose.pose.orientation.w = 1.0;  // 无旋转
        path_msg.poses.push_back(pose);
    }
    
    path_pub.publish(path_msg);
}

double NavigationNode::distance_to_goal(double x1, double y1, double x2, double y2) {
    double dx = x2 - x1;
    double dy = y2 - y1;
    return sqrt(dx*dx + dy*dy);
}

double NavigationNode::angle_to_goal(double x1, double y1, double yaw1, double x2, double y2) {
    double dx = x2 - x1;
    double dy = y2 - y1;
    double target_yaw = atan2(dy, dx);
    
    // 计算角度差，确保在[-π, π]范围内
    double angle_diff = target_yaw - yaw1;
    if (angle_diff > M_PI) {
        angle_diff -= 2 * M_PI;
    } else if (angle_diff < -M_PI) {
        angle_diff += 2 * M_PI;
    }
    
    return angle_diff;
}

void NavigationNode::set_goal(double x, double y) {
    goal_x = x;
    goal_y = y;
    goal_set = true;
    
    // 重新规划路径
    if (odom_received) {
        current_path = astar_planner->plan(this->x, this->y, goal_x, goal_y);
        current_waypoint = 0;
        publish_path();
        
        if (current_path.empty()) {
            ROS_WARN("Failed to plan path to goal");
        } else {
            ROS_INFO("Planned path with %zu waypoints", current_path.size());
        }
    }
}

void NavigationNode::run() {
    ros::Rate rate(10);  // 10Hz控制循环
    
    while (ros::ok()) {
        // 等待传感器数据
        if (!odom_received) {
            ROS_WARN_THROTTLE(1, "Waiting for odometry data...");
            ros::spinOnce();
            rate.sleep();
            continue;
        }
        
        if (!scan_received) {
            ROS_WARN_THROTTLE(1, "Waiting for laser scan data...");
            ros::spinOnce();
            rate.sleep();
            continue;
        }
        
        // 如果没有设置目标点，停止机器人
        if (!goal_set || current_path.empty()) {
            geometry_msgs::Twist cmd;
            cmd.linear.x = 0;
            cmd.angular.z = 0;
            cmd_vel_pub.publish(cmd);
            ros::spinOnce();
            rate.sleep();
            continue;
        }
        
        // 检查是否到达最终目标
        double dist_to_goal = distance_to_goal(x, y, goal_x, goal_y);
        if (dist_to_goal < goal_tolerance) {
            ROS_INFO("Reached goal!");
            geometry_msgs::Twist cmd;
            cmd.linear.x = 0;
            cmd.angular.z = 0;
            cmd_vel_pub.publish(cmd);
            goal_set = false;
            current_path.clear();
            ros::spinOnce();
            rate.sleep();
            continue;
        }
        
        // 检查是否到达当前路标点
        if (current_waypoint >= current_path.size()) {
            current_waypoint = current_path.size() - 1;
        }
        
        auto& current_goal = current_path[current_waypoint];
        double dist_to_waypoint = distance_to_goal(x, y, current_goal.first, current_goal.second);
        
        if (dist_to_waypoint < waypoint_tolerance) {
            current_waypoint++;
            // 重置PID控制器，防止积分项累积
            linear_pid->reset();
            angular_pid->reset();
            ROS_INFO("Reached waypoint %d/%zu", current_waypoint, current_path.size());
        }
        
        // 计算控制指令
        double current_time = ros::Time::now().toSec();
        double angle_error = angle_to_goal(x, y, yaw, current_goal.first, current_goal.second);
        double angular_vel = angular_pid->compute(0, angle_error, current_time);
        
        // 线速度与角度误差成反比，角度偏差大时减速
        double linear_vel = linear_pid->compute(dist_to_waypoint, 0, current_time);
        linear_vel *= std::max(0.0, 1.0 - std::abs(angle_error) / (M_PI/2));
        
        // 发布速度指令
        geometry_msgs::Twist cmd;
        cmd.linear.x = linear_vel;
        cmd.angular.z = angular_vel;
        cmd_vel_pub.publish(cmd);
        
        // 定期重新规划路径以应对动态障碍物
        static int counter = 0;
        if (counter++ % 50 == 0) {  // 每5秒重新规划一次
            current_path = astar_planner->plan(x, y, goal_x, goal_y);
            current_waypoint = 0;
            publish_path();
            counter = 0;
        }
        
        ros::spinOnce();
        rate.sleep();
    }
}
