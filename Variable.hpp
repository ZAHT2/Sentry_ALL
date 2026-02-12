#pragma once

#include "Motor/DM/DmMotor.hpp"

namespace BSP::Motor::DM
{
    // 大Yaw轴电机 (DM6006, 减速比6:1)
    extern J6006<1> Motor6006_Yaw;
    
    // 小Yaw轴电机 (DM4310)
    extern J4310<1> Motor4310_SmallYaw;
    
    // Pitch轴电机 (DM4310)
    extern J4310<1> Motor4310_Pitch;
}

namespace TASK::GIMBAL
{
    // 大Yaw轴控制变量
    struct YawLargeControl
    {
        float target_angle;      // 目标角度 (rad)
        float target_velocity;   // 目标速度 (rad/s)
        float current_angle;     // 当前角度 (rad)
        float current_velocity;  // 当前角速度 (rad/s)
        float pid_pos_output;    // 位置环输出 (作为速度环目标)
        float pid_vel_output;    // 速度环输出 (力矩)
    };
    
    // 小Yaw轴控制变量
    struct YawSmallControl
    {
        float target_angle;
        float target_velocity;
        float current_angle;
        float current_velocity;
        float pid_pos_output;
        float pid_vel_output;
    };
    
    // Pitch轴控制变量
    struct PitchControl
    {
        float target_angle;
        float target_velocity;
        float current_angle;
        float current_velocity;
        float pid_pos_output;
        float pid_vel_output;
    };
    
    // 控制变量实例声明
    extern YawLargeControl yaw_large;
    extern YawSmallControl yaw_small;
    extern PitchControl pitch;
}
