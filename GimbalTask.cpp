#include "GimbalTask.hpp"
#include "cmsis_os2.h"
void GimbalTask(void *argument)
{
    for (;;)
    {
        TASK::GIMBAL::gimbal.upDate();
        osDelay(GIMBAL_CONTROL_PERIOD_MS);
    }
}

namespace TASK::GIMBAL
{
    Gimbal::Gimbal()
        : pid_yaw_large_pos(0, 16384.0f),
          pid_yaw_large_vel(0, 12.0f),
          pid_yaw_small_pos(0, 16384.0f),
          pid_yaw_small_vel(0, 12.0f),
          pid_pitch_pos(0, 16384.0f),
          pid_pitch_vel(0, 12.0f),
          kpid_yaw_large_pos(YAW_LARGE_POS_KP, YAW_LARGE_POS_KI, YAW_LARGE_POS_KD),
          kpid_yaw_large_vel(YAW_LARGE_VEL_KP, YAW_LARGE_VEL_KI, YAW_LARGE_VEL_KD),
          kpid_yaw_small_pos(YAW_SMALL_POS_KP, YAW_SMALL_POS_KI, YAW_SMALL_POS_KD),
          kpid_yaw_small_vel(YAW_SMALL_VEL_KP, YAW_SMALL_VEL_KI, YAW_SMALL_VEL_KD),
          kpid_pitch_pos(PITCH_POS_KP, PITCH_POS_KI, PITCH_POS_KD),
          kpid_pitch_vel(PITCH_VEL_KP, PITCH_VEL_KI, PITCH_VEL_KD),
          task_tick(0),
          last_update_time(0)
    {
        // 初始化FSM状态
        Init(4, DISABLE);
        
        // 初始化所有PID控制器
        pid_yaw_large_pos.clearPID();
        pid_yaw_large_vel.clearPID();
        pid_yaw_small_pos.clearPID();
        pid_yaw_small_vel.clearPID();
        pid_pitch_pos.clearPID();
        pid_pitch_vel.clearPID();
    }

    void Gimbal::upDate()
    {
        task_tick++;
        last_update_time = HAL_GetTick();
        
        UpState();
        updateFeedback();
        
        yawLargeControl();
        yawSmallControl();
        pitchControl();
        
        applyLimits();
        sendCan();
    }

    void Gimbal::UpState()
    {
        Status[Now_Status_Serial].Count_Time++;
        
        // 根据状态更新目标值
        switch (Now_Status_Serial)
        {
        case DISABLE:
        {
            // 禁用状态：目标值等于当前值
            yaw_large.target_angle = yaw_large.current_angle;
            yaw_large.target_velocity = yaw_large.current_velocity;
            
            yaw_small.target_angle = yaw_small.current_angle;
            yaw_small.target_velocity = yaw_small.current_velocity;
            
            pitch.target_angle = pitch.current_angle;
            pitch.target_velocity = pitch.current_velocity;
            break;
        }
        case NORMAL:
        {
            // 正常状态：根据遥控器输入计算目标值
            // TODO: 实现遥控器输入处理
            break;
        }
        case VISION:
        {
            // 视觉模式：根据视觉反馈计算目标值
            // TODO: 实现视觉反馈处理
            break;
        }
        case AUTO:
        {
            // 自动模式：根据预设逻辑计算目标值
            // TODO: 实现自动控制逻辑
            break;
        }
        }
    }

    void Gimbal::updateFeedback()
    {
        // 从IMU获取反馈数据
        // TODO: 实现IMU反馈读取
        
        // 从电机获取反馈数据
        // TODO: 实现电机反馈读取
    }

    void Gimbal::yawLargeControl()
    {
        // 位置环PID控制
        pid_yaw_large_pos.GetPidPos(kpid_yaw_large_pos, yaw_large.target_angle, 
                                     yaw_large.current_angle, 50.0f);
        yaw_large.pid_pos_output = pid_yaw_large_pos.GetCout();
        
        // 速度环PID控制
        pid_yaw_large_vel.GetPidPos(kpid_yaw_large_vel, yaw_large.pid_pos_output,
                                     yaw_large.current_velocity, 12.0f);
        yaw_large.pid_vel_output = pid_yaw_large_vel.GetCout();
    }

    void Gimbal::yawSmallControl()
    {
        // 位置环PID控制
        pid_yaw_small_pos.GetPidPos(kpid_yaw_small_pos, yaw_small.target_angle,
                                     yaw_small.current_angle, 50.0f);
        yaw_small.pid_pos_output = pid_yaw_small_pos.GetCout();
        
        // 速度环PID控制
        pid_yaw_small_vel.GetPidPos(kpid_yaw_small_vel, yaw_small.pid_pos_output,
                                     yaw_small.current_velocity, 12.0f);
        yaw_small.pid_vel_output = pid_yaw_small_vel.GetCout();
    }

    void Gimbal::pitchControl()
    {
        // 位置环PID控制
        pid_pitch_pos.GetPidPos(kpid_pitch_pos, pitch.target_angle,
                                pitch.current_angle, 50.0f);
        pitch.pid_pos_output = pid_pitch_pos.GetCout();
        
        // 速度环PID控制
        pid_pitch_vel.GetPidPos(kpid_pitch_vel, pitch.pid_pos_output,
                                pitch.current_velocity, 12.0f);
        pitch.pid_vel_output = pid_pitch_vel.GetCout();
    }

    void Gimbal::applyLimits()
    {
        // 限制Pitch轴角度在安全范围内
        pitch.target_angle = (pitch.target_angle > PITCH_ANGLE_MAX) ? PITCH_ANGLE_MAX : pitch.target_angle;
        pitch.target_angle = (pitch.target_angle < PITCH_ANGLE_MIN) ? PITCH_ANGLE_MIN : pitch.target_angle;
    }

    void Gimbal::resetControllers()
    {
        // 重置所有PID控制器
        pid_yaw_large_pos.clearPID();
        pid_yaw_large_vel.clearPID();
        pid_yaw_small_pos.clearPID();
        pid_yaw_small_vel.clearPID();
        pid_pitch_pos.clearPID();
        pid_pitch_vel.clearPID();
    }

    void Gimbal::sendCan()
    {
        // 发送大Yaw轴MIT控制命令
        BSP::Motor::DM::Motor6006_Yaw.ctrl_Motor(&hcan1, 1, 
                                                  yaw_large.target_angle, 
                                                  yaw_large.pid_pos_output,
                                                  DM_MIT_KP, DM_MIT_KD, 
                                                  yaw_large.pid_vel_output);
        
        // 发送小Yaw轴MIT控制命令
        BSP::Motor::DM::Motor4310_SmallYaw.ctrl_Motor(&hcan2, 1,
                                                       yaw_small.target_angle,
                                                       yaw_small.pid_pos_output,
                                                       DM_MIT_KP, DM_MIT_KD,
                                                       yaw_small.pid_vel_output);
        
        // 发送Pitch轴MIT控制命令
        BSP::Motor::DM::Motor4310_Pitch.ctrl_Motor(&hcan2, 1,
                                                    pitch.target_angle,
                                                    pitch.pid_pos_output,
                                                    DM_MIT_KP, DM_MIT_KD,
                                                    pitch.pid_vel_output);
    }

    void Gimbal::setNowStatus(Gimbal_Status state)
    {
        Set_Status(state);
    }

    // ==================== 状态观测函数 ====================
    
    bool Gimbal::Dir_YawLargeMotor()
    {
        // 检查大Yaw电机是否正常工作
        // 检查反馈数据是否有效
        return yaw_large.current_angle != 0.0f || yaw_large.current_velocity != 0.0f;
    }

    bool Gimbal::Dir_YawSmallMotor()
    {
        // 检查小Yaw电机是否正常工作
        return yaw_small.current_angle != 0.0f || yaw_small.current_velocity != 0.0f;
    }

    bool Gimbal::Dir_PitchMotor()
    {
        // 检查Pitch电机是否正常工作
        return pitch.current_angle != 0.0f || pitch.current_velocity != 0.0f;
    }

    bool Gimbal::Dir_YawLargePID()
    {
        // 检查大Yaw PID是否正常工作
        // 检查PID输出是否在合理范围内
        return (yaw_large.pid_pos_output >= -50.0f && yaw_large.pid_pos_output <= 50.0f) &&
               (yaw_large.pid_vel_output >= -12.0f && yaw_large.pid_vel_output <= 12.0f);
    }

    bool Gimbal::Dir_YawSmallPID()
    {
        // 检查小Yaw PID是否正常工作
        return (yaw_small.pid_pos_output >= -50.0f && yaw_small.pid_pos_output <= 50.0f) &&
               (yaw_small.pid_vel_output >= -12.0f && yaw_small.pid_vel_output <= 12.0f);
    }

    bool Gimbal::Dir_PitchPID()
    {
        // 检查Pitch PID是否正常工作
        return (pitch.pid_pos_output >= -50.0f && pitch.pid_pos_output <= 50.0f) &&
               (pitch.pid_vel_output >= -12.0f && pitch.pid_vel_output <= 12.0f);
    }

    bool Gimbal::Dir_ControlLoop()
    {
        // 检查控制循环是否正常执行
        // 检查执行时间是否在5ms以内
        uint32_t current_time = HAL_GetTick();
        return (current_time - last_update_time) <= GIMBAL_CONTROL_PERIOD_MS;
    }

    // 全局实例
    Gimbal gimbal;
}
