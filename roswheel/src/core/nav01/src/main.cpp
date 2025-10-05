#include <ros/ros.h>
#include "nav01/navigation_node.h"

int main(int argc, char**argv) {
    ros::init(argc, argv, "nav01");
    
    // 创建导航节点
    NavigationNode navigator;
    
    // 设置目标点（可以从参数服务器或命令行参数读取）
    double goal_x, goal_y;
    ros::NodeHandle private_nh("~");
    if (private_nh.getParam("goal_x", goal_x) && private_nh.getParam("goal_y", goal_y)) {
        navigator.set_goal(goal_x, goal_y);
    } else {
        ROS_WARN("No goal specified. Use ~goal_x and ~goal_y parameters to set a goal.");
        ROS_WARN("Example: rosrun your_package navigation_node _goal_x:=2.0 _goal_y:=1.5");
    }
    
    // 运行导航主循环
    navigator.run();
    
    return 0;
}
