#include "Init.hpp"
#include "State.hpp"
#include "../BSP/Bsp_Can.hpp"
#include "../Remote/Dbus.hpp"
#include "../APP_Task/CommunicationTask.hpp"
#include "tim.h"
//extern  CAN_Status_Flags can_status;
bool InitFlag = false;
void Init()
{
	BSP::Remote::dr16.Init();
	CAN::BSP::Can_Init();

	Gimbal_to_Chassis_Data.Init();
	
	HAL_TIM_Base_Start_IT(&htim7);
	InitFlag = true;
}
