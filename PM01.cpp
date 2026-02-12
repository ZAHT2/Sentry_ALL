#include "PM01.hpp"
#include "../BSP/Bsp_Can.hpp"
using namespace BSP::PowerMeter;
BSP::PowerMeter::rx_message pm01;
// void USB_LP_CAN1_RX0_IRQHandle(void)
// {
//     if(CAN_GetITStatus(CAN1, CAN_IT_FMP0) != RESET)
//     {
//      CAN_ITConfig(CAN1, CAN_IT_FMP0, DISABLE);
//      CAN_ClearITPendingBit(CAN1, CAN_IT_FMP0);
//      CAN_Receive(CAN1,CAN_FIFO0,&rx_message_t);

//     }

// }
void BSP::PowerMeter::PM01Parse(CAN_RxHeaderTypeDef RxHeader, uint8_t *RxData)
{
    if (RxHeader.StdId == 0x212)
    {
        pm01.pm_voltage = (float)(int32_t)((RxData[1] << 8) | RxData[0]) / 100.0f;
        pm01.pm_current = (float)(int32_t)((RxData[3] << 8) | RxData[2]) / 100.0f;
        pm01.pm_power = pm01.pm_voltage * pm01.pm_current;
        pm01.time.UpLastTime();
    }
}
void BSP::PowerMeter::ISDir()
{
    bool PMflag = pm01.time.ISDir(1000);
    if (PMflag == false)
    {
        pm01.pm_voltage = 0.0f;
        pm01.pm_current = 0.0f;
        pm01.pm_power = 0.0f;
    }
}