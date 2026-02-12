#pragma once
#include "../BSP/StaticTime.hpp"

#include "stdint.h"
#include "usart.h"

#define ClickerHuart huart3
#define REMOTE_MAX_LEN 18

namespace BSP ::Remote
{
class Dr16
{
  public: // 公有成员函数
    Dr16() = default;

    // 遥控器初始化
    void Init();
    // 解析数据
    void Parse(UART_HandleTypeDef *huart, int Size);
    bool ISDir();

    struct Vector
    {
        constexpr static inline Vector zero() // 一键初始化
        {
            return {0, 0};
        }

        double x, y;
    };

  public: // 公有成员变量
    bool Dir_Flag = false;

    enum class Switch
    {
        UNKNOWN = 0,
        UP = 1,
        DOWN = 2,
        MIDDLE = 3
    };

  private: // 私有成员函数
    // 遥控器数据解析
    void SaveData(const uint8_t *pData);
    // 更新遥控器状态
    void UpdateStatus();
    // 清除ORE错误
    void ClearORE(UART_HandleTypeDef *huart, uint8_t *pData, int Size);

  private: // 私有成员变量
    struct __attribute__((packed)) Dr16DataPart1
    {
        uint64_t joystick_channel0 : 11;
        uint64_t joystick_channel1 : 11;
        uint64_t joystick_channel2 : 11;
        uint64_t joystick_channel3 : 11;

        uint64_t switch_left : 2;
		uint64_t switch_right : 2;

        uint64_t padding : 16;
    };

    struct __attribute__((packed)) Dr16DataPart2
    {
        int16_t mouse_x;
        int16_t mouse_y;
        int16_t mouse_z;
        uint8_t mouse_left;
        uint8_t mouse_right;
        uint16_t keyboard;
        uint16_t sw;
    };



  private:
    uint8_t pData[REMOTE_MAX_LEN];

    // 数据部分part1为遥感与开关
    uint64_t data_part1_;
    // 数据部分part2为鼠标、键盘和拨轮
    uint64_t data_part2_;
    uint32_t data_part3_;

    // 调用zero初始化
    Vector joystick_right_ = Vector::zero();
    Vector joystick_left_ = Vector::zero();

    Switch switch_right_ = Switch::UNKNOWN;
    Switch switch_left_ = Switch::UNKNOWN;
    
    double sw_ = 0.0;

    RM_StaticTime dirTime;

  public: // get方法
    /**
     * @brief 获取遥控器右侧摇杆的值
     *
     * @return Vector
     */
    inline Vector remoteRight()
    {
        return joystick_right_;
    };

    /**
     * @brief 获取遥控器左侧摇杆的值
     *
     * @return Vector
     */
    Vector remoteLeft()
    {
        return joystick_left_;
    };

    /**
     * @brief 获取右侧开关的状态
     *
     * @return Switch
     */
    Switch switchRight()
    {
        return switch_right_;
    };

    /**
     * @brief 获取左侧开关的状态
     *
     * @return Switch
     */
    Switch switchLeft()
    {
        return switch_left_;
    };

    /**
     * @brief 获取拨轮的值
     *
     * @return double 归一化后的拨轮值
     */
    double sw()
    {
        return sw_;
    };
};

extern Dr16 dr16;
} // namespace BSP::Remote
#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus
    void init();
#ifdef __cplusplus
}
#endif // __cplusplus