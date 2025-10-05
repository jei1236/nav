#include <ros/ros.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <tf/transform_listener.h>
#include <nav_msgs/Path.h>  // 新增：包含Path消息的头文件
#include "diff_drive_navigation/astar_planner.h"
#include "diff_drive_navigation/pid_controller.h"
#include<vector>
#include<string>

class NavigationNode {
public:
    NavigationNode() : nh_("~"), current_waypoint_idx_(0), has_map_(false), goal_received_(false) {
        // 订阅地图、里程计和目标点话题
        map_sub_ = nh_.subscribe("/map", 1, &NavigationNode::mapCallback, this);
        odom_sub_ = nh_.subscribe("/odom", 1, &NavigationNode::odomCallback, this);
        goal_sub_ = nh_.subscribe("/move_base_simple/goal", 1, &NavigationNode::goalCallback, this);
        
        // 发布速度指令和规划的路径
        cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 1);
        path_pub_ = nh_.advertise<nav_msgs::Path>("/planned_path", 1);
        
        // 初始化A*规划器和PID控制器
        planner_ = std::make_unique<AStarPlanner>();
        pid_controller_ = std::make_unique<PIDController>();
        
        // 设置导航参数
        nh_.param("waypoint_threshold", waypoint_threshold_, 0.2);
        nh_.param("angle_threshold", angle_threshold_,0.2);
        nh_.param("rate", rate_, 10.0);
        ROS_INFO("Threshold:  angle_threshold=%.2f", angle_threshold_);
        ROS_INFO("Navigation node initialized");
    }
    
    void mapCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
        planner_->setMap(msg);
        has_map_ = true;
        ROS_INFO("Map received, ready for path planning");
    }
    
    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
        current_odom_ = *msg;
        
        // 如果有目标且已规划路径，则执行导航
        if (goal_received_ && has_map_ && !path_.empty()) {
            navigateToWaypoint();
        }
    }
    
    void goalCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
        if (!has_map_) {
            ROS_WARN("No map received yet, cannot set goal");
            return;
        }
        
        // 获取当前位置作为起点
        geometry_msgs::PoseStamped start;
        start.header.frame_id = "odom";
        start.header.stamp = ros::Time::now();
        start.pose = current_odom_.pose.pose;
        
        // 规划路径
        path_ = planner_->planPath(start, *msg);
        
        if (!path_.empty()) {
            goal_received_ = true;
            current_waypoint_idx_ = 0;
            
            // 发布规划的路径
            publishPath();
            
            ROS_INFO("New goal received, starting navigation with %d waypoints", (int)path_.size());
        } else {
            ROS_WARN("Failed to plan path to the goal");
        }
    }
    
    void navigateToWaypoint() {
        // 检查是否到达当前路标点
        double distance = calculateDistance(
            current_odom_.pose.pose.position.x,
            current_odom_.pose.pose.position.y,
            path_[current_waypoint_idx_].pose.position.x,
            path_[current_waypoint_idx_].pose.position.y
        );
        
        // 如果到达当前路标点，切换到下一个
        if (distance < waypoint_threshold_) {
            current_waypoint_idx_++;
            
            // 如果到达最后一个路标点，导航完成
            if (current_waypoint_idx_ >= path_.size()) {
                ROS_INFO("Goal reached!");
                geometry_msgs::Twist stop_msg;
                cmd_vel_pub_.publish(stop_msg);
                goal_received_ = false;
                path_.clear();
                return;
            }
            
            ROS_INFO("Reached waypoint %d/%d", current_waypoint_idx_, (int)path_.size()-1);
        }
        
        // 使用PID控制器计算速度指令
        geometry_msgs::Twist cmd_vel = pid_controller_->computeVelocity(
            current_odom_, 
            path_[current_waypoint_idx_],
            waypoint_threshold_ * 0.5,  // 到达路标点的阈值
            angle_threshold_
        );
        
        // 发布速度指令
        cmd_vel_pub_.publish(cmd_vel);
    }
    
    void publishPath() {
        nav_msgs::Path path_msg;
        path_msg.header.frame_id = path_.front().header.frame_id;
        path_msg.header.stamp = ros::Time::now();
        path_msg.poses = path_;
        path_pub_.publish(path_msg);
    }
    
    double calculateDistance(double x1, double y1, double x2, double y2) {
        double dx = x2 - x1;
        double dy = y2 - y1;
        return sqrt(dx*dx + dy*dy);
    }
    
    void spin() {
        ros::Rate rate(rate_);
        while (nh_.ok()) {
            ros::spinOnce();
            rate.sleep();
        }
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber map_sub_;
    ros::Subscriber odom_sub_;
    ros::Subscriber goal_sub_;
    ros::Publisher cmd_vel_pub_;
    ros::Publisher path_pub_;
    
    std::unique_ptr<AStarPlanner> planner_;
    std::unique_ptr<PIDController> pid_controller_;
    
    nav_msgs::Odometry current_odom_;
    std::vector<geometry_msgs::PoseStamped> path_;
    int current_waypoint_idx_;
    double waypoint_threshold_;
         //设置阀值
    double angle_threshold_;
    double rate_;
    bool has_map_;
    bool goal_received_;
};

int main(int argc, char**argv) {
    ros::init(argc, argv, "diff_drive_navigation");
    
    NavigationNode node;
    node.spin();
    
    return 0;
}
