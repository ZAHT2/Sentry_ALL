#pragma once

#include "GimbalTask.hpp"

/**
 * @brief 云台状态观测数据结构体
 */
struct GimbalDirData
{
    bool yaw_large_motor;      // 大Yaw电机状态
    bool yaw_small_motor;      // 小Yaw电机状态
    bool pitch_motor;          // Pitch电机状态
    bool yaw_large_pid;        // 大Yaw PID状态
    bool yaw_small_pid;        // 小Yaw PID状态
    bool pitch_pid;            // Pitch PID状态
    bool control_loop;         // 控制循环状态
};

/**
 * @brief 远程控制状态观测数据结构体
 */
struct RemoteDirData
{
    bool dr16;                 // DR16遥控器状态
};

/**
 * @brief 状态观测数据结构体
 */
struct DirDataStruct
{
    GimbalDirData gimbal;      // 云台状态
    RemoteDirData remote;      // 遥控器状态
};

/**
 * @brief 状态观测类
 */
class Dir
{
public:
    // 云台状态观测函数
    bool Dir_GimbalYawLargeMotor();
    bool Dir_GimbalYawSmallMotor();
    bool Dir_GimbalPitchMotor();
    bool Dir_GimbalYawLargePID();
    bool Dir_GimbalYawSmallPID();
    bool Dir_GimbalPitchPID();
    bool Dir_GimbalControlLoop();
    
    // 遥控器状态观测函数
     bool Dir_Remote();
    
    // 获取状态数据
    const DirDataStruct& getDirData() const
    {
        return DirData;
    }
    
    // 更新所有状态
    void UpEvent();

private:
    DirDataStruct DirData;
};

/**
 * @brief 获取遥控器断联状态
 *
 * @return true 断联
 * @return false 通信正常
 */
bool Dir_Remote();

extern Dir Dir_Event;

