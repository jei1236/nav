#include "nav01/pid_controller.h"
#include <ros/ros.h>

PIDController::PIDController(double kp_, double ki_, double kd_, 
                           double min_out, double max_out)
    : kp(kp_), ki(ki_), kd(kd_), 
      min_output(min_out), max_output(max_out),
      integral(0.0), prev_error(0.0), prev_time(0.0) {}

void PIDController::reset() {
    integral = 0.0;
    prev_error = 0.0;
    prev_time = 0.0;
}

double PIDController::compute(double setpoint, double process_var, double current_time) {
    // 计算误差
    double error = setpoint - process_var;
    
    // 计算时间差
    double dt = (prev_time == 0.0) ? 0.001 : (current_time - prev_time);
    
    // 积分项
    integral += error * dt;
    
    // 防止积分饱和
    double output = kp * error + ki * integral;
    if (output > max_output) {
        integral -= error * dt;  // 积分抗饱和
        output = max_output;
    } else if (output < min_output) {
        integral -= error * dt;
        output = min_output;
    }
    
    // 微分项（带滤波以减少噪声）
    double derivative = (dt > 0.0001) ? (error - prev_error) / dt : 0.0;
    output += kd * derivative;
    
    // 限制输出范围
    if (output > max_output) {
        output = max_output;
    } else if (output < min_output) {
        output = min_output;
    }
    
    // 保存当前状态用于下次计算
    prev_error = error;
    prev_time = current_time;
    
    return output;
}
