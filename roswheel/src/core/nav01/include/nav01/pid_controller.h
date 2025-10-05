#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

class PIDController {
private:
    // PID参数
    double kp;  // 比例增益
    double ki;  // 积分增益
    double kd;  // 微分增益
    
    // 控制变量限制
    double min_output;
    double max_output;
    
    // 内部状态
    double integral;
    double prev_error;
    double prev_time;

public:
    PIDController(double kp_, double ki_, double kd_, 
                 double min_out, double max_out);
    
    // 重置PID控制器
    void reset();
    
    // 计算PID输出
    double compute(double setpoint, double process_var, double current_time);
};

#endif // PID_CONTROLLER_H
