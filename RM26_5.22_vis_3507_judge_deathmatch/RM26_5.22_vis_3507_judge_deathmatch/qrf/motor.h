#ifndef __MOTOR_H
#define __MOTOR_H

#include "stm32h7xx_hal.h"

#include "stdint.h"
#include "pid.h"
#include "can.h"

#define PI 3.1415926
#define g 9.8

#define Pos_1 30.0683
#define Pos_2 150.2373
#define Pos_3 270.2050

#define weight_1 0.140 * g  //kg
#define weight_2 0.1435 * g //kg
#define weight_3 0.1391 * g //kg
//#define weight_2 0 //kg
//#define weight_3 0 //kg

#define current_transfer_para 16384.f / 3.f

#define radius 0.121  //meter
#define torque_per_A 0.601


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
}Motor_M3508;


typedef struct Motor_TypeDef
{
	Motor_M3508 Motor;
  Pid_InitTypeDef Pid;
	FDCAN_TxFrame_TypeDef TxFrame;
	FDCAN_RxFrame_TypeDef RxFrame;
	
}Motor_TypeDef;


void Motor_Decode(FDCAN_RxFrame_TypeDef *Motor_rec);
void Motor_Send(FDCAN_TxFrame_TypeDef *TxFrame);
void Motor_Ctrl(Motor_TypeDef *motor);
void MOTOR_CTRL(void);
void FrictionMotor_Ctrl(void);
void FullAuto_MotorSetPos(Motor_TypeDef *motor, double Target);
void FullAuto_ShootMotor(double Target);
void FullAuto_ChangeMagzine_Motor(void);
void FullAuto_ShootMotor_Stop(void);
void FullAuto_MagzineMotor_Stop(void);
void Motor_StopAll(void);
double angle_threekills(double angle);
uint8_t order_threekills(double angle);

extern Motor_TypeDef Motor_1;
extern Motor_TypeDef Motor_2;
extern Motor_TypeDef Motor_3;
extern Motor_TypeDef Motor_4;
extern Motor_TypeDef Motor_5;
extern Motor_TypeDef Motor_6;
extern Motor_TypeDef Motor_7;




#endif
