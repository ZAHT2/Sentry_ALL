#include "cmsis_os2.h"
#include "../APP_Task/CommunicationTask.hpp"
#include "../Remote/Dbus.hpp"
#include "../Remote/RemoteModeManager.hpp"
#include "tim.h"
#include "usart.h"
#include <cstring>

void CommunicateTask(void *argument)
{
    // 初始化接收
    Gimbal_to_Chassis_Data.Init();
    
    for (;;)
    {
        Gimbal_to_Chassis_Data.Data_send();
        osDelay(10);
    }
}

Communication::Gimbal_to_Chassis Gimbal_to_Chassis_Data;

namespace Communication
{
    void Gimbal_to_Chassis::Init()
    {
        // 初始化接收缓冲区 - 使用DMA模式接收Booster数据
        HAL_UART_Receive_DMA(&Double_Board_Huart, recv_buffer, sizeof(Booster));
    }

void Gimbal_to_Chassis::PackSendData(){
    uint8_t *ptr = send_buffer;
    
    *ptr++ = FRAME_HEAD;
    
    const auto memcpy_safe = [&](const auto &data) {
        std::memcpy(ptr, &data, sizeof(data));
        ptr += sizeof(data);
    };
    
    memcpy_safe(direction);
    memcpy_safe(chassis_mode);
    memcpy_safe(navigation);
    
    len = sizeof(Direction) + sizeof(ChassisMode) + sizeof(Navigation) + 1;

}


    void Gimbal_to_Chassis::UnpackRecvData()
    {
        // 解包接收数据：从缓冲区读取Booster数据
        std::memcpy(&booster, recv_buffer, sizeof(Booster));
    }

    void Gimbal_to_Chassis::Data_send()
    {
        using namespace BSP;
        
        // 获取遥控器实例
        auto *remote = Mode::RemoteModeManager::Instance().getActiveController();
        
        // 通道值转换为uint8_t的lambda函数
        auto channel_to_uint8 = [](float value) { 
            return static_cast<uint8_t>(value * 110.0f + 110.0f); 
        };

        // ========== 更新Direction结构体 ==========
        direction.LX = channel_to_uint8(BSP::Remote::dr16.remoteLeft().x);
        direction.LY = channel_to_uint8(BSP::Remote::dr16.remoteLeft().y);

        // 更新旋转速度
        if (chassis_mode.Rotating_mode)
        {
            direction.Rotating_vel = channel_to_uint8(BSP::Remote::dr16.sw());
        }

        // 更新云台偏角误差（需要实现CalcuGimbalToChassisAngle函数）
         direction.Yaw_encoder_angle_err = CalcuGimbalToChassisAngle();

        // ========== 更新ChassisMode结构体 ==========
        chassis_mode.Universal_mode = remote->isUniversalMode();
        chassis_mode.Follow_mode = remote->isFollowMode();
        chassis_mode.Rotating_mode = remote->isRotatingMode();
        chassis_mode.Auto_mode = remote->isChassisAutoMode();
        chassis_mode.stop = remote->isStopMode();

        // ========== 更新Navigation结构体 ==========
        // 导航数据需要从其他模块获取，这里仅作示例
        // navigation.Nav_route = ...;
        // navigation.Nav_route_stop = ...;
        // navigation.Nav_X = ...;
        // navigation.Nav_Y = ...;

        // ========== 打包并发送数据 ==========
        PackSendData();
        HAL_UART_Transmit_DMA(&Double_Board_Huart, send_buffer, len);
    }

    void Gimbal_to_Chassis::Data_receive(UART_HandleTypeDef *huart)
    {
        // 检查是否是我们使用的UART
        if (huart != &Double_Board_Huart)
        {
            return;
        }

        // 解包接收到的Booster数据
        UnpackRecvData();

        // 重新启动DMA接收
        HAL_UART_Receive_DMA(&Double_Board_Huart, recv_buffer, sizeof(Booster));
    }

    void Gimbal_to_Chassis::SlidingWindowRecovery()
    {
        // 滑动窗口恢复 - 用于处理接收数据错误
        const int window_size = RECV_BUFFER_SIZE;
        int found_pos = -1;

        // 寻找有效的帧头
        for (int i = 0; i < window_size; i++)
        {
            if (recv_buffer[i] == FRAME_HEAD)
            {
                found_pos = i;
                break;
            }
        }

        // 如果找到有效头，则重新排列数据
        if (found_pos > 0)
        {
            std::memmove(recv_buffer, &recv_buffer[found_pos], window_size - found_pos);
            int remaining_space = window_size - (window_size - found_pos);
            HAL_UART_Receive_DMA(&Double_Board_Huart, recv_buffer + (window_size - found_pos), remaining_space);
        }
        else if (found_pos < 0)
        {
            // 未找到有效头，重新开始接收
            HAL_UART_Receive_DMA(&Double_Board_Huart, recv_buffer, window_size);
        }
    }

    bool Gimbal_to_Chassis::ISDir()
    {
        is_dir = dirTime.ISDir(50);
        return is_dir;
    }
    float Gimbal_to_Chassis::CalcuGimbalToChassisAngle()
    {
        //DM的初始角度
        // TODO: 实现云台到底盘角度计算
        return 0.0f;

    // float encoder_angle = BSP::Motor::Dji::Motor6020.getAngleDeg(1);

    // // 计算最终角度误差 --------------------------------------------------
    // return Tools.Zero_crossing_processing(Init_Angle, encoder_angle, 360.0f) - encoder_angle;
    }

    void Gimbal_to_Chassis::Turn_hurt_into_Derection()
    {
        // 将装甲板ID转化为具体方位
        // 需要根据实际的hurt_data_0x0206.armor_id来实现
        // 这里仅作示例框架
        
        // uint8_t armor_id = hurt_data_0x0206.armor_id;
        // float enemy_derection = 0.0f;
        
        // switch (armor_id)
        // {
        //     case 1:
        //         enemy_derection = ID_armo_1;
        //         break;
        //     case 2:
        //         enemy_derection = ID_armo_2;
        //         break;
        //     case 3:
        //         enemy_derection = ID_armo_3;
        //         break;
        //     case 4:
        //         enemy_derection = ID_armo_4;
        //         break;
        //     default:
        //         break;
        // }
        
        // setHurtDerection(enemy_derection);
    };

} // namespace Communication
