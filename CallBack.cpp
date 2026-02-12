#include "CallBack.hpp"
#include "../BSP/PM01.hpp"
#include "../Motor/Dji/DjiMotor.hpp"
#include "../Motor/DM/DmMotor.hpp"
#include "../Remote/Dbus.hpp"
#include "../Remote/DR16Controller.hpp"
#include "../Remote/IRemoteController.hpp"
#include "../Remote/RemoteModeManager.hpp"
#include "Variable.hpp"
#include "../BSP/IMU/HI12H3_IMU.hpp"

// can_filo0中断接收
CAN_RxHeaderTypeDef RxHeader; // can接收数据
uint8_t RxHeaderData[8] = {0};

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    // 接受信息
    HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &RxHeader, RxHeaderData);
    if (hcan == &hcan1)
    {
                                     //Dji
    }
    if (hcan == &hcan2)
    {
        BSP::Motor::DM::Motor4310.Parse(RxHeader, RxHeaderData);//DM
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    //auto &mini = BSP::Remote::Mini::Instance();
    BSP::Remote::dr16.Parse(huart, Size);
    BSP::IMU::imu.Parse(huart, Size);
}

// UART中断
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{

}