#include "GYRO_fuc.h"
#define to_rad 0.01745
GYRO::GYRO(UART_HandleTypeDef *huartx)
     :SerialDevice(huartx)
{
	huart_ = huartx;
}

void GYRO::Get_Data()
{
	 GYR_Updata();
	 Yaw_angle = fAngle[2]*to_rad;
	 Z_Acc = fAcc[2];
	 Y_Acc = fAcc[1];
	 X_Acc = fAcc[0];
}

void GYRO::handleReceiveData(uint8_t byte)
{
	WitSerialDataIn(byte);
}