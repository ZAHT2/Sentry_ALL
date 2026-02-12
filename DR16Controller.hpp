#pragma once

#include "../Remote/IRemoteController.hpp"
#include "../Remote/Dbus.hpp"
#include "../APP_Task/CommunicationTask.hpp"
#include "../APP_Task/EventTask.hpp"

namespace Mode
{
using namespace BSP::Remote;

/**
 * @brief DR16遥控器实现
 */
class DR16RemoteController : public IRemoteController
{
  public:
    bool isConnected() const override
    {
        return Dir_Event.Dir_Remote(); // Dir_Remote为true表示断连
    }

    bool isNormalMode() const override
    {
        return (dr16.switchRight() != Dr16::Switch::DOWN) && 
               (dr16.switchLeft() != Dr16::Switch::MIDDLE || dr16.switchRight() != Dr16::Switch::MIDDLE);
    }

    bool isVisionMode() const override
    {
        return (dr16.switchRight() == Dr16::Switch::DOWN) && 
               (dr16.switchLeft() != Dr16::Switch::DOWN);
    }

    bool isAutoMode() const override
    {
        return (dr16.switchLeft() == Dr16::Switch::MIDDLE) && (dr16.switchRight() == Dr16::Switch::MIDDLE);
    }

    bool isDisabledMode() const override
    {
        return (dr16.switchLeft() == Dr16::Switch::DOWN) && 
               (dr16.switchRight() == Dr16::Switch::DOWN);
    }

    bool isLauncherEnabled() const override
    {
        // 发射机构只在左上+右中时开启
        return (dr16.switchLeft() == Dr16::Switch::UP) && 
               (dr16.switchRight() == Dr16::Switch::MIDDLE);
    }

    bool isStopMode() const override
    {
        return (dr16.switchLeft() == Dr16::Switch::DOWN) && 
               (dr16.switchRight() == Dr16::Switch::DOWN) ||
               (Dir_Event.Dir_Remote() == true);
    }

    bool isUniversalMode() const override
    {
        return (dr16.switchLeft() == Dr16::Switch::UP);
    }

    bool isFollowMode() const override
    {
        return (dr16.switchLeft() == Dr16::Switch::MIDDLE) && (dr16.switchRight() != Dr16::Switch::MIDDLE);
    }

    bool isRotatingMode() const override
    {
        return (dr16.switchLeft() == Dr16::Switch::DOWN) && (dr16.switchRight() != Dr16::Switch::DOWN);
    }

    bool isChassisAutoMode() const override
    {
        return (dr16.switchLeft() == Dr16::Switch::MIDDLE) && (dr16.switchRight() == Dr16::Switch::MIDDLE);
    }

    float getLeftX() const override
    {
        return dr16.remoteLeft().x;
    }

    float getLeftY() const override
    {
        return dr16.remoteLeft().y;
    }

    float getRightX() const override
    {
        return dr16.remoteRight().x;
    }

    float getRightY() const override
    {
        return dr16.remoteRight().y;
    }

    float getSw() const override
    {
        return dr16.sw();
    }

    void update() override
    {
        // DR16没有需要额外更新的内容
    }
};

} // namespace Mode
