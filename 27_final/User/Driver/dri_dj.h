#ifndef __DRI_DJ_H
#define __DRI_DJ_H

#include "main.h"
#include "fdcan.h"
#include "pid.h"
#include "dri_dm.h"

#define engage_maximum_current       (-9000.0f)
#define dis_engage_rotate_speed      (-4000.0f)
#define lower_dis_engage_rotate_speed (-199.0f)

typedef struct
{
	int16_t Speed;
	int16_t Last_Speed;
	int16_t Pos;
	int16_t Last_Pos;
	int16_t Pos_div;
	int16_t circle;
	float Raw_Pos;
	float shaft_angle;
	int16_t Filter_Speed;
	int16_t SpeedBuf[6];
	int16_t BufCount;
	uint8_t first_flag;
	int16_t zero_angle;
	int32_t total_speed;
}DJ_Motor_2006;

typedef struct
{
	DJ_Motor_2006 Motor;
    Pid_InitTypeDef Pid;
	FDCAN_TxFrame_TypeDef TxFrame;
	FDCAN_RxFrame_TypeDef RxFrame;
}DJ_Motor_2006_TypeDef;

extern FDCAN_RxFrame_TypeDef FDCAN2_RX;
extern FDCAN_TxFrame_TypeDef DJ_2006;
void FDCAN_ClearData(FDCAN_TxFrame_TypeDef *fdcan);
void Motor_Send(FDCAN_TxFrame_TypeDef *TxFrame);
void Motor_Decode(FDCAN_RxFrame_TypeDef *Motor_rec);
void engage(void);
void dis_engage(void);
extern DJ_Motor_2006_TypeDef dj_2006;
extern uint16_t motor_2006_dead_counter;

#define FDCAN_Motor2 DJ_2006
#define Motor_2 dj_2006

#endif
