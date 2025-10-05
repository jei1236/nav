#include <ros/ros.h>
#include <geometry_msgs/Twist.h>

class SimpleVelocityController {
private:
    ros::NodeHandle nh_;
    ros::NodeHandle private_nh_;
    ros::Publisher cmd_vel_pub_;
    ros::Timer timer_;
    
    // 速度参数
    double linear_vel_;   // 线速度 (m/s)
    double angular_vel_;  // 角速度 (rad/s)
    double publish_rate_; // 发布频率 (Hz)

public:
    SimpleVelocityController() : private_nh_("~") {
        // 初始化发布者
        cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
        
        // 从参数服务器获取速度参数，默认值为0
        private_nh_.param("linear_vel", linear_vel_, 0.0);
        private_nh_.param("angular_vel", angular_vel_, 0.0);
        private_nh_.param("publish_rate", publish_rate_, 10.0);
        
        // 创建定时器，按照指定频率发布速度指令
        timer_ = nh_.createTimer(ros::Duration(1.0 / publish_rate_), 
                                &SimpleVelocityController::publishVelocity, this);
        
        ROS_INFO("Simple velocity controller initialized.");
        ROS_INFO("Linear velocity: %.2f m/s, Angular velocity: %.2f rad/s",
                 linear_vel_, angular_vel_);
    }
    
    // 发布速度指令
    void publishVelocity(const ros::TimerEvent& event) {
        geometry_msgs::Twist cmd_vel;
        
        // 设置线速度 (只在x方向，差速机器人通常如此)
        cmd_vel.linear.x = linear_vel_;
        cmd_vel.linear.y = 0.0;
        cmd_vel.linear.z = 0.0;
        
        // 设置角速度 (只在z方向，差速机器人通常如此)
        cmd_vel.angular.x = 0.0;
        cmd_vel.angular.y = 0.0;
        cmd_vel.angular.z = angular_vel_;
        
        // 发布速度指令
        cmd_vel_pub_.publish(cmd_vel);
    }
    
    void run() {
        ros::spin();
    }
};

int main(int argc, char**argv) {
    // 初始化ROS节点
    ros::init(argc, argv, "simple_velocity_controller");
    
    // 创建控制器实例并运行
    SimpleVelocityController controller;
    controller.run();
    
    return 0;
}
    