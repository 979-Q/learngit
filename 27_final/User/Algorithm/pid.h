#ifndef __PID_H
#define __PID_H

#include "stdint.h"

typedef struct  PID_TypeDef
{
	float Error;
	float Current;
	float Target;
	float KP;
	float KI;
	float KD;
	float KP_Part;
	float KD_Part;
	float KI_Single_Part;
	float KI_Sum;
	float Total_Out;
	float Last_Current;
	
	float Pos_Error;
	float Pos_Current;
	float Pos_Target;
	float Pos_KP;
	float Pos_KI;
	float Pos_KD;
	float Pos_KP_Part;
	float Pos_KD_Part;
	float Pos_KI_Single_Part;
	float Pos_KI_Sum;
	float Pos_Total_Out;
	float Pos_Last_Current;

  float KI_Single_Part_Max;
	float KI_Sum_Max;
	float Max_Total_Out;
	float Pos_KI_Single_Part_Max;
	float Pos_KI_Sum_Max;
	float Pos_Max_Total_Out;
	
	float Right_Pos_Max_Total_Out;
	float Left_Pos_Max_Total_Out;
	
}Pid_InitTypeDef;


extern Pid_InitTypeDef Pid_motor;
void Pid_SetMotor(Pid_InitTypeDef *Pid, double Pos_Kp, double Pos_Ki, double Pos_Kd, double Kp, double Ki, double Kd);
void Pid_SingleCircle_Calc(Pid_InitTypeDef *Pid, double Target);
void Pid_DoubleCircle_Calc(Pid_InitTypeDef *Pid , double Target);
void Pid_SetMotorLimit(Pid_InitTypeDef *Pid, double Pos_KI_Single_Part_Max, double Pos_KI_Sum_Max,  double Pos_Max_Total_Out, double KI_Single_Part_Max, double KI_Sum_Max, double Max_Total_Out);
void Pid_SetCurrent(Pid_InitTypeDef *Pid, double Current);
void Pid_SetPosCurrent(Pid_InitTypeDef *Pid, double Current);
void YAW_Pid_DoubleCircle_Calc(Pid_InitTypeDef *Pid , double Target);
void YAW_Pid_SetMotorLimit(Pid_InitTypeDef *Pid, double Pos_KI_Single_Part_Max, double Pos_KI_Sum_Max,  double Left_Pos_Max_Total_Out, double Right_Pos_Max_Total_Out, double KI_Single_Part_Max, double KI_Sum_Max, double Max_Total_Out);



#endif
