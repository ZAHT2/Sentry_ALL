#include "Variable.hpp"

namespace BSP::Motor::DM
{
    // 大Yaw轴电机初始化 (DM6006)
    // 初始ID: 0x00, 接收ID: 1, 发送ID: 1
    J6006<1> Motor6006_Yaw(0x00, {1}, {1});
    
    // 小Yaw轴电机初始化 (DM4310)
    // 初始ID: 0x00, 接收ID: 2, 发送ID: 2
    J4310<1> Motor4310_SmallYaw(0x00, {2}, {2});
    
    // Pitch轴电机初始化 (DM4310)
    // 初始ID: 0x00, 接收ID: 3, 发送ID: 3
    J4310<1> Motor4310_Pitch(0x00, {3}, {3});
}

namespace TASK::GIMBAL
{
    // 大Yaw轴控制变量初始化
    YawLargeControl yaw_large = {
        .target_angle = 0.0f,
        .target_velocity = 0.0f,
        .current_angle = 0.0f,
        .current_velocity = 0.0f,
        .pid_pos_output = 0.0f,
        .pid_vel_output = 0.0f
    };
    
    // 小Yaw轴控制变量初始化
    YawSmallControl yaw_small = {
        .target_angle = 0.0f,
        .target_velocity = 0.0f,
        .current_angle = 0.0f,
        .current_velocity = 0.0f,
        .pid_pos_output = 0.0f,
        .pid_vel_output = 0.0f
    };
    
    // Pitch轴控制变量初始化
    PitchControl pitch = {
        .target_angle = 0.0f,
        .target_velocity = 0.0f,
        .current_angle = 0.0f,
        .current_velocity = 0.0f,
        .pid_pos_output = 0.0f,
        .pid_vel_output = 0.0f
    };
}
