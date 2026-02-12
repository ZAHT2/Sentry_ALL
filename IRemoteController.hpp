#pragma once
#include "../Remote/Dbus.hpp"

namespace Mode
{
/**
 * @brief 遥控器接口类，定义所有遥控器必须实现的方法
 */
class IRemoteController
{
  public:
    virtual ~IRemoteController() = default;

    // 连接状态
    virtual bool isConnected() const = 0;

    // 云台模式
    virtual bool isNormalMode() const = 0;
    virtual bool isVisionMode() const = 0;
    virtual bool isAutoMode() const = 0;
    virtual bool isDisabledMode() const = 0;
    virtual bool isLauncherEnabled() const = 0;
    virtual bool isStopMode() const = 0;

    // 底盘模式
    virtual bool isUniversalMode() const = 0;
    virtual bool isFollowMode() const = 0;
    virtual bool isRotatingMode() const = 0;
    virtual bool isChassisAutoMode() const = 0;

    // 获取摇杆值
    virtual float getLeftX() const = 0;
    virtual float getLeftY() const = 0;
    virtual float getRightX() const = 0;
    virtual float getRightY() const = 0;

    virtual float getSw() const = 0;

    // 更新状态
    virtual void update() = 0;
};

} // namespace Mode
