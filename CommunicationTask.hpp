#pragma once

#include "../Remote/Dbus.hpp"
#include "../BSP/StaticTime.hpp"
#include "../APP_Task/EventTask.hpp"
#include "../Algorithm/stdxx.hpp"

#define Double_Board_Huart huart6

namespace Communication
{
    // ==================== 发送数据结构体 ====================
    
    /// @brief 方向控制结构体 - 发送
    struct __attribute__((packed)) Direction
    {
        uint8_t LX;                      // 左摇杆X轴
        uint8_t LY;                      // 左摇杆Y轴
        uint8_t Rotating_vel;            // 旋转速度
        float Yaw_encoder_angle_err;     // 云台偏角误差
        uint8_t target_offset_angle;     // 目标偏移角
        int8_t Power;                    // 功率
    }; // 9字节

    /// @brief 底盘模式结构体 - 发送
    struct __attribute__((packed)) ChassisMode
    {
        uint8_t Universal_mode : 1;      // 通用模式
        uint8_t Follow_mode : 1;         // 跟随模式
        uint8_t Rotating_mode : 1;       // 旋转模式
        uint8_t Auto_mode : 1;           // 自动模式
        uint8_t stop : 1;                // 停止模式
        uint8_t reserved : 3;            // 保留位
    }; // 1字节

    /// @brief 导航结构体 - 发送
    struct __attribute__((packed)) Navigation
    {
        uint8_t Nav_route : 2;           // 导航路线
        uint8_t Nav_route_stop : 1;      // 到达标志位
        uint8_t reserved : 5;            // 保留位
        float Nav_X;                     // 导航X坐标
        float Nav_Y;                     // 导航Y坐标
    }; // 9字节

    // ==================== 接收数据结构体 ====================
    
    /// @brief 增压器/裁判系统结构体 - 接收
    struct __attribute__((packed)) Booster
    {
        uint8_t head_one;                // 帧头
        uint8_t head_two;                
        uint16_t booster_heat_cd;        // 增压器热量冷却时间
        uint16_t booster_heat_max;       // 增压器最大热量
        uint16_t booster_now_heat;       // 增压器当前热量
        uint8_t hurt_derection;          // 伤害方向
    }; // 9字节

    // ==================== 通信管理类 ====================

    class Gimbal_to_Chassis
    {
    public:
        // 初始化和任务函数
        void Init();
        void Data_send();
        void Data_receive(UART_HandleTypeDef *huart);
        bool ISDir();
        uint8_t len;
        // ========== 发送数据 - Direction Getter ==========
        uint8_t getLX() const 
        {
             return direction.LX; 
        }
        uint8_t getLY() const
        { 
            return direction.LY; 
        }
        uint8_t getRotatingVel() const 
        { 
            return direction.Rotating_vel; 
        }
        float getEncoderAngleErr() const 
        { 
            return direction.Yaw_encoder_angle_err * 0.017453; 
        }
        uint8_t getTargetOffsetAngle() const 
        { 
            return direction.target_offset_angle; 
        }
        int8_t getPower() const 
        { 
            return direction.Power; 
        }

        // ========== 发送数据 - ChassisMode Getter ==========
        bool GetUniversal() const 
        { 
            return chassis_mode.Universal_mode; 
        }
        bool GetFollow() const
        { 
            return chassis_mode.Follow_mode;
        }
        bool GetRotating() const 
        {
             return chassis_mode.Rotating_mode; 
        }
        bool GetAuto() const 
        { 
            return chassis_mode.Auto_mode; 
        }
        bool GetStop() const 
        { 
            return chassis_mode.stop; 
        }

        // ========== 发送数据 - Navigation Getter ==========
        uint8_t getNavRoute() const 
        { 
            return navigation.Nav_route; 
        }
        bool isNavRouteStop() const 
        { 
            return navigation.Nav_route_stop; 
        }
        float getNavigation_x() const 
        { 
            return navigation.Nav_X; 
        }
        float getNavigation_y() const 
        { 
            return navigation.Nav_Y; 
        }

        // ========== 接收数据 - Booster Setter ==========
        // void setNowBoosterHeat(uint16_t now_heat) 
        // { 
        //     booster.booster_now_heat = now_heat; 
        // }
        // void setBoosterMAX(uint16_t booster_max_heat)
        // { 
        //     booster.booster_heat_max = booster_max_heat; 
        // }
        // void setBoosterCd(uint16_t booster_cd) 
        // {
        //      booster.booster_heat_cd = booster_cd; 
        // }
        // void setHurtDerection(uint8_t derection) 
        // { 
        //     booster.hurt_derection = derection; 
        // }
        // void setHeatOne(uint8_t heat)
        // {
        //      booster.heat_one = heat; 
        // }
        // void setHeatTwo(uint8_t heat) 
        // {
        //      booster.heat_two = heat; 
        // }

        // ========== 接收数据 - Booster Getter ==========
        uint16_t getNowBoosterHeat() const
        { 
            return booster.booster_now_heat; 
        }
        uint16_t getBoosterMAX() const 
        { 
            return booster.booster_heat_max; 
        }
        uint16_t getBoosterCd() const 
        { 
            return booster.booster_heat_cd; 
        }
        uint8_t getHurtDerection() const 
        { 
            return booster.hurt_derection; 
        }
        uint8_t getHeatOne() const 
        { 
            return booster.head_one; 
        }
        uint8_t getHeatTwo() const 
        { 
            return booster.head_two; 
        }

        // 工具函数
        void Turn_hurt_into_Derection();

    private:
        // 帧头和长度
      float CalcuGimbalToChassisAngle();
      static constexpr uint8_t FRAME_HEAD = 0xA5;
      static constexpr uint8_t SEND_BUFFER_SIZE =
          1 + sizeof(Direction) + sizeof(ChassisMode) + sizeof(Navigation); // 帧头 + 数据
      static constexpr uint8_t RECV_BUFFER_SIZE = sizeof(Booster);

      // 发送缓冲区
      uint8_t send_buffer[SEND_BUFFER_SIZE]; // 21
      // 可以直接define 大小
      //  接收缓冲区
      uint8_t recv_buffer[RECV_BUFFER_SIZE]; // 9

      // 数据结构体实例
      Direction direction;
      ChassisMode chassis_mode;
      Navigation navigation;
      Booster booster;

      // 接收相关
      bool is_dir;
      RM_StaticTime dirTime;

      // 私有函数
      void SlidingWindowRecovery();
      void PackSendData();
      void UnpackRecvData();
    };

}; // namespace Communication

extern Communication::Gimbal_to_Chassis Gimbal_to_Chassis_Data;

// 将RTOS任务引至.c文件
#ifdef __cplusplus
extern "C"
{
#endif
    void CommunicateTask(void *argument);
#ifdef __cplusplus
}
#endif