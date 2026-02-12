#pragma once

#include "Algorithm/alg_pid.hpp"
#include "Algorithm/alg_fsm.hpp"
#include "BSP/Variable.hpp"
#include "BSP/VariableConfig.hpp"

namespace TASK::GIMBAL
{

enum Gimbal_Status
{
    DISABLE,
    NORMAL,
    VISION,
    AUTO,
};

class Gimbal : public Class_FSM
{

  public:
    // 构造函数声明
    Gimbal();
    void upDate();
    void setNowStatus(Gimbal_Status state);
    
    // 状态观测函数
    bool Dir_YawLargeMotor();      // 大Yaw电机状态
    bool Dir_YawSmallMotor();      // 小Yaw电机状态
    bool Dir_PitchMotor();         // Pitch电机状态
    bool Dir_YawLargePID();        // 大Yaw PID状态
    bool Dir_YawSmallPID();        // 小Yaw PID状态
    bool Dir_PitchPID();           // Pitch PID状态
    bool Dir_ControlLoop();        // 控制循环状态

  private:
    // 状态管理
    void UpState();
    
    // 反馈更新
    void updateFeedback();
    
    // 三轴控制
    void yawLargeControl();
    void yawSmallControl();
    void pitchControl();
    
    // CAN通信
    void sendCan();
    
    // 辅助函数
    void applyLimits();
    void resetControllers();

    // 大Yaw轴控制对象
    PID pid_yaw_large_pos;      // 大Yaw位置环
    PID pid_yaw_large_vel;      // 大Yaw速度环
    Kpid_t kpid_yaw_large_pos;  // 大Yaw位置环参数
    Kpid_t kpid_yaw_large_vel;  // 大Yaw速度环参数

    // 小Yaw轴控制对象
    PID pid_yaw_small_pos;      // 小Yaw位置环
    PID pid_yaw_small_vel;      // 小Yaw速度环
    Kpid_t kpid_yaw_small_pos;  // 小Yaw位置环参数
    Kpid_t kpid_yaw_small_vel;  // 小Yaw速度环参数

    // Pitch轴控制对象
    PID pid_pitch_pos;          // Pitch位置环
    PID pid_pitch_vel;          // Pitch速度环
    Kpid_t kpid_pitch_pos;      // Pitch位置环参数
    Kpid_t kpid_pitch_vel;      // Pitch速度环参数

    // 状态变量
    uint32_t task_tick;
    uint32_t last_update_time;
};

extern Gimbal gimbal;

} // namespace TASK::GIMBAL

// 将RTOS任务引至.c文件
#ifdef __cplusplus
extern "C"
{
#endif
    void GimbalTask(void *argument);

#ifdef __cplusplus
}
#endif