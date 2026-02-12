#include "../APP_Task/EventTask.hpp"
#include "../Remote/Dbus.hpp"
#include "../BSP/VariableConfig.hpp"
#include "cmsis_os2.h"

void EventTask(void *argument)
{
    osDelay(500);

    for (;;)
    {
        Dir_Event.UpEvent();

        osDelay(1);
    }
}

// ==================== 云台状态观测函数实现 ====================

bool Dir::Dir_GimbalYawLargeMotor()
{
    bool status = TASK::GIMBAL::gimbal.Dir_YawLargeMotor();
    DirData.gimbal.yaw_large_motor = status;
    return status;
}

bool Dir::Dir_GimbalYawSmallMotor()
{
    bool status = TASK::GIMBAL::gimbal.Dir_YawSmallMotor();
    DirData.gimbal.yaw_small_motor = status;
    return status;
}

bool Dir::Dir_GimbalPitchMotor()
{
    bool status = TASK::GIMBAL::gimbal.Dir_PitchMotor();
    DirData.gimbal.pitch_motor = status;
    return status;
}

bool Dir::Dir_GimbalYawLargePID()
{
    bool status = TASK::GIMBAL::gimbal.Dir_YawLargePID();
    DirData.gimbal.yaw_large_pid = status;
    return status;
}

bool Dir::Dir_GimbalYawSmallPID()
{
    bool status = TASK::GIMBAL::gimbal.Dir_YawSmallPID();
    DirData.gimbal.yaw_small_pid = status;
    return status;
}

bool Dir::Dir_GimbalPitchPID()
{
    bool status = TASK::GIMBAL::gimbal.Dir_PitchPID();
    DirData.gimbal.pitch_pid = status;
    return status;
}

bool Dir::Dir_GimbalControlLoop()
{
    bool status = TASK::GIMBAL::gimbal.Dir_ControlLoop();
    DirData.gimbal.control_loop = status;
    return status;
}

// ==================== 遥控器状态观测函数实现 ====================

bool Dir::Dir_Remote()
{
    bool status = BSP::Remote::dr16.ISDir();
    DirData.remote.dr16 = status;
    return status;
}

// ==================== 状态更新函数 ====================

void Dir::UpEvent()
{
    // 更新云台状态
    Dir_GimbalYawLargeMotor();
    Dir_GimbalYawSmallMotor();
    Dir_GimbalPitchMotor();
    Dir_GimbalYawLargePID();
    Dir_GimbalYawSmallPID();
    Dir_GimbalPitchPID();
    Dir_GimbalControlLoop();
    
    // 更新遥控器状态
    Dir_Remote();
}

// ==================== 全局实例 ====================

Dir Dir_Event;
