#include "3507.h"
#include "fdcan.h"
#include "can.h"
#include "motor.h"
#include "DBUS.h"
#include "cmsis_os.h"
#include "stdlib.h"
#include "stdbool.h"

Motor_3507_Typedef Motor_3507 = {0};
uint8_t DM_EnableData[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFC};

int float_to_uint(float x_float, float x_min, float x_max, int bits)
{
    /* Converts a float to an unsigned int, given range and number of bits */
    float span = x_max - x_min;
    float offset = x_min;
    return (int) ((x_float-offset)*((float)((1<<bits)-1))/span);
}

float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    /* converts unsigned int to float, given range and number of bits */
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}

void Motor_3507_Data_Decode(Motor_3507_Typedef *Motor_3507_, FDCAN_RxFrame_TypeDef *Motor_rec)
{
  Motor_3507_ -> Motor_3507_ReceData.id = (Motor_rec -> Data[0]) & 0x0F;
	Motor_3507_ -> Motor_3507_ReceData.state = (Motor_rec -> Data[0]) >> 4;
	Motor_3507_ -> Motor_3507_ReceData.p_int = ((Motor_rec -> Data[1])<<8)|(Motor_rec -> Data[2]);
	Motor_3507_ -> Motor_3507_ReceData.v_int = ((Motor_rec -> Data[3])<<4)|((Motor_rec -> Data[4])>>4);
	Motor_3507_ -> Motor_3507_ReceData.t_int = (((Motor_rec -> Data[4])&0xF)<<8)|(Motor_rec -> Data[5]);
	Motor_3507_ -> Motor_3507_ReceData.pos = uint_to_float(Motor_3507_ -> Motor_3507_ReceData.p_int, DM3507_P_MIN, DM3507_P_MAX, 16);
	Motor_3507_ -> Motor_3507_ReceData._speed = uint_to_float(Motor_3507_ -> Motor_3507_ReceData.v_int,  DM3507_V_MIN, DM3507_V_MAX, 12);
	Motor_3507_ -> Motor_3507_ReceData.tor = uint_to_float(Motor_3507_ -> Motor_3507_ReceData.t_int, DM3507_T_MIN, DM3507_T_MAX, 12); 
  
  Motor_3507_ -> pid.Pos_Current = 	Motor_3507_ -> Motor_3507_ReceData.pos;
	Motor_3507_ -> pid.Current = Motor_3507_ -> Motor_3507_ReceData._speed;	
}


void Motor_3507_Ctrl(uint16_t motor_id, float pos, float vel, float kp, float kd, float torque) //0x04
{
	
	uint8_t data[8];
	uint16_t pos_tmp,vel_tmp,kp_tmp,kd_tmp,tor_tmp;
//    uint16_t id = motor_id + MIT_MODE;
	uint16_t id = motor_id;

	pos_tmp = float_to_uint(pos, DM3507_P_MIN, DM3507_P_MAX, 16);
	vel_tmp = float_to_uint(vel, DM3507_V_MIN, DM3507_V_MAX, 12);
	tor_tmp = float_to_uint(torque, DM3507_T_MIN, DM3507_T_MAX, 12);
	kp_tmp  = float_to_uint(kp,  DM3507_KP_MIN, DM3507_KP_MAX, 12);
	kd_tmp  = float_to_uint(kd,  DM3507_KD_MIN, DM3507_KD_MAX, 12);
  
	
	FDCAN_Motor1.Data[0] = (pos_tmp >> 8);
	FDCAN_Motor1.Data[1] = pos_tmp;
	FDCAN_Motor1.Data[2] = (vel_tmp >> 4);
	FDCAN_Motor1.Data[3] = ((vel_tmp&0xF)<<4)|(kp_tmp>>8);
	FDCAN_Motor1.Data[4] = kp_tmp;
	FDCAN_Motor1.Data[5] = (kd_tmp >> 4);
	FDCAN_Motor1.Data[6] = ((kd_tmp&0xF)<<4)|(tor_tmp>>8);
	FDCAN_Motor1.Data[7] = tor_tmp;		
}

void Motor_3507_Init(void)
{
	FDCAN_Motor1.Header.Identifier = 0x04;
	FDCAN_Motor1.Data[0] = DM_EnableData[0];
	FDCAN_Motor1.Data[1] = DM_EnableData[1];
	FDCAN_Motor1.Data[2] = 0xFF;
	FDCAN_Motor1.Data[3] = 0xFF;
	FDCAN_Motor1.Data[4] = DM_EnableData[4];
	FDCAN_Motor1.Data[5] = DM_EnableData[5];
	FDCAN_Motor1.Data[6] = DM_EnableData[6];
	FDCAN_Motor1.Data[7] = DM_EnableData[7];
	
	Motor_Send(&FDCAN_Motor1);
}


void Motor_3507_SetTor(float Tor)
{
	Motor_3507_Ctrl(0x04, 0, 0, 0, 0, Tor);
}



uint32_t _3507_lastWakeTime;
float target_speed = 0;
float pre_speed;
void Motor_3507_TestPidPramater(void *pvParameters)
{
	_3507_lastWakeTime = osKernelSysTick();
  Pid_SetMotor(&Motor_3507.pid, 10.f, 0, 0, 1.f, 0, 0.08f);
  Pid_SetMotorLimit(&Motor_3507.pid, 0, 0, 9.5, 0, 0, 4.95f);
	
	for(;;)
	{
		if(P_stRemoteData_Recv.ch3 > 300 && P_stRemoteData_Recv.ch3 < 700)
		{
			target_speed = pre_speed;
//			Motor_3507_SetTor(-5.f);
		}
	
		if(P_stRemoteData_Recv.ch3 < -300 && P_stRemoteData_Recv.ch3 > -700)
		{
			target_speed = -pre_speed;	
//      Motor_3507_SetTor(5.f);			
		}

		if(abs(P_stRemoteData_Recv.ch3) < 300)
		{
			target_speed = 0;	
//      Motor_3507_SetTor(0.f);			
		}
		
		Pid_SingleCircle_Calc(&Motor_3507.pid, target_speed);
		Motor_3507_SetTor(Motor_3507.pid.Total_Out);
		
	  osDelayUntil(&_3507_lastWakeTime, 1);
		
	}
}







uint8_t flag = 0;
float Motor_3507_motor_target_angle = 0;
uint32_t Motor_3507_ChangeMagzine_lastWakeTime;
float motor_target_angle;
extern bool init_flag;
void Motor_3507_ChangeMagzine(void *pvParameters)
{
	Motor_3507_ChangeMagzine_lastWakeTime = osKernelSysTick();
  Pid_SetMotor(&Motor_3507.pid, 30.f, 0, 0, 0.8f, 0, 0.2f);
  Pid_SetMotorLimit(&Motor_3507.pid, 0, 0, 13.0, 0, 0, 5.0f);
//		Pid_SetMotor(&Motor_3507.pid, 2.f, 0, 0, 0.5f, 0, 0.13f);
//		Pid_SetMotorLimit(&Motor_3507.pid, 0, 0, 4.0, 0, 0, 3.95f);

  for(;;)
	{
		if(init_flag == 1)
		{
			switch(flag)
			{
				case 0:
				{
					motor_target_angle = pos_0;				
					break;
				}
				case 1:
				{
					motor_target_angle = pos_1;
					break;
				}
				case 2:
				{
					motor_target_angle = pos_2;
					break;
				}
				case 3:
				{
					motor_target_angle = pos_3;
					break;
				}
				case 4:
				{
					motor_target_angle = pos_4;
					break;
				}
				case 5:
				{
					motor_target_angle = pos_5;				
					break;
				}
				case 6:
				{
					Pid_SetMotor(&Motor_3507.pid, 2.f, 0, 0, 0.5f, 0, 0.13f);
          Pid_SetMotorLimit(&Motor_3507.pid, 0, 0, 4.0, 0, 0, 3.95f);

					motor_target_angle = pos_6;
					break;
				}
				
			}
			Pid_DoubleCircle_Calc(&Motor_3507.pid, motor_target_angle);
			Motor_3507_SetTor(Motor_3507.pid.Total_Out);	
//			Motor_3507_SetTor(0.0f);
		}		
		osDelayUntil(&Motor_3507_ChangeMagzine_lastWakeTime, 1);
	}
	
}











