#ifndef __3507_H
#define __3507_H

#include "stdint.h"
#include "can.h"
#include "pid.h"

#define DM3507_P_MIN -12.566f    //rad
#define DM3507_P_MAX 12.566f
#define DM3507_V_MIN -50.0f        //rad/s
#define DM3507_V_MAX 50.0f
#define DM3507_T_MIN -5.0f        //Nm
#define DM3507_T_MAX 5.0f
#define DM3507_KP_MIN 0.0f
#define DM3507_KP_MAX 500.0f
#define DM3507_KD_MIN 0.0f
#define DM3507_KD_MAX 5.0f

typedef struct
{
	uint8_t id;
	uint8_t state;
	uint16_t p_int;
	uint16_t v_int;
	uint16_t t_int;
	float pos;
	float _speed;
	float tor;
}Motor_3507_RecvTypedef;

typedef struct
{
	Motor_3507_RecvTypedef Motor_3507_ReceData;
	Pid_InitTypeDef pid;
}Motor_3507_Typedef;

extern Motor_3507_Typedef Motor_3507;

void Motor_3507_Data_Decode(Motor_3507_Typedef *Motor_3507_, FDCAN_RxFrame_TypeDef *Motor_rec);
void Motor_3507_Ctrl(uint16_t motor_id, float pos, float vel, float kp, float kd, float torque); //id:0x04
void Motor_3507_Init(void);
void Motor_3507_SetTor(float Tor);
void Motor_3507_TestPidPramater(void *pvParameters);
void Motor_3507_ChangeMagzine(void *pvParameters);



#define pos_0 -2.36555672
#define pos_1 -3.2023
#define pos_2 -4.4015
#define pos_3 -5.3027
#define pos_4 -6.4757
#define pos_5 -7.4080
#define pos_6 -8.5013







#endif
