#pragma
#include "can.h"
#include "../BSP/StaticTime.hpp" //静态定时器
#include "../APP_Task/EventTask.hpp"

namespace BSP::PowerMeter
{
class rx_message
{
public:
float pm_voltage=0.0f;
float pm_current=0.0f;
float pm_power=0.0f;
    uint32_t Stdld;
    uint8_t Data[8];
    RM_StaticTime time;
};
void PM01Parse(CAN_RxHeaderTypeDef RxHeader, uint8_t* RxData);
void ISDir();
extern PowerMeter::rx_message pm01;
}