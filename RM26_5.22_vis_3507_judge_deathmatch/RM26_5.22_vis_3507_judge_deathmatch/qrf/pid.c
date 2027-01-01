#include "pid.h"
#include "math.h"


void Pid_SetMotor(Pid_InitTypeDef *Pid, double Pos_Kp, double Pos_Ki, double Pos_Kd, double Kp, double Ki, double Kd)
{
	Pid -> KP = Kp;
	Pid -> KI = Ki;
	Pid -> KD = Kd;
	Pid -> Pos_KP = Pos_Kp;
	Pid -> Pos_KI = Pos_Ki;
	Pid -> Pos_KD = Pos_Kd;	
}

void Pid_SetMotorLimit(Pid_InitTypeDef *Pid, double Pos_KI_Single_Part_Max, double Pos_KI_Sum_Max,  double Pos_Max_Total_Out, double KI_Single_Part_Max, double KI_Sum_Max, double Max_Total_Out)
{
	Pid -> KI_Single_Part_Max = KI_Single_Part_Max;
	Pid -> KI_Sum_Max = KI_Sum_Max;
	Pid -> Max_Total_Out = Max_Total_Out;
	Pid -> Pos_KI_Single_Part_Max = Pos_KI_Single_Part_Max;
	Pid -> Pos_KI_Sum_Max = Pos_KI_Sum_Max;
	Pid -> Pos_Max_Total_Out = Pos_Max_Total_Out;	
}





void Pid_DoubleCircle_Calc(Pid_InitTypeDef *Pid , double Target)
{
	Pid -> Pos_Target = Target;
	Pid -> Pos_Error = Pid -> Pos_Target - Pid -> Pos_Current;
	
	Pid -> Pos_KP_Part = Pid -> Pos_Error * Pid -> Pos_KP;
	
	Pid -> Pos_KI_Single_Part += Pid -> Pos_Error *  Pid -> Pos_KI;
	if(fabs(Pid -> Pos_KI_Single_Part) > Pid -> Pos_KI_Single_Part_Max)
	{
		if(Pid -> Pos_KI_Single_Part > 0)
			Pid -> Pos_KI_Single_Part = Pid -> Pos_KI_Single_Part_Max;
		else
			Pid -> Pos_KI_Single_Part = - Pid -> Pos_KI_Single_Part_Max;
	}
	
	Pid -> Pos_KI_Sum += Pid -> Pos_KI_Single_Part;
	if(fabs(Pid -> Pos_KI_Sum) >  Pid -> Pos_KI_Sum_Max)
	{
		if(Pid -> Pos_KI_Sum > 0)
			Pid -> Pos_KI_Sum = Pid -> Pos_KI_Sum_Max;
		else
			Pid -> Pos_KI_Sum = - Pid -> Pos_KI_Sum_Max;
	}
	
	Pid -> Pos_KD_Part = (Pid -> Pos_Last_Current - Pid -> Pos_Current) * Pid -> Pos_KD;
	
	Pid -> Pos_Total_Out = Pid -> Pos_KP_Part + Pid -> Pos_KI_Sum + Pid -> Pos_KD_Part;
	
	Pid -> Pos_Last_Current = Pid -> Pos_Current;
	
	if(Pid -> Pos_Total_Out > Pid -> Pos_Max_Total_Out) Pid -> Pos_Total_Out = Pid -> Pos_Max_Total_Out;
	if(Pid -> Pos_Total_Out < -Pid -> Pos_Max_Total_Out) Pid -> Pos_Total_Out = -Pid -> Pos_Max_Total_Out;

  ////////////////
	
	
	Pid -> Target = Pid -> Pos_Total_Out; 
	Pid -> Error = Pid -> Target - Pid -> Current;
	
	Pid -> KP_Part = Pid -> Error * Pid -> KP;
	
	Pid -> KI_Single_Part += Pid -> Error *  Pid -> KI;
	if(fabs(Pid -> KI_Single_Part) > Pid -> KI_Single_Part_Max)
	{
		if(Pid -> KI_Single_Part > 0)
			Pid -> KI_Single_Part = Pid -> KI_Single_Part_Max;
		else
			Pid -> KI_Single_Part = - Pid -> KI_Single_Part_Max;
	}
	
	Pid -> KI_Sum += Pid -> KI_Single_Part;
	if(fabs(Pid -> KI_Sum) > Pid -> KI_Sum_Max)
	{
		if(Pid -> KI_Sum > 0)
			Pid -> KI_Sum = Pid -> KI_Sum_Max;
		else
			Pid -> KI_Sum = - Pid -> KI_Sum_Max;
	}
	
	Pid -> KD_Part = (Pid -> Last_Current - Pid -> Current) * Pid -> KD;
	
	Pid -> Total_Out = Pid -> KP_Part + Pid -> KI_Sum + Pid -> KD_Part;
	
	Pid -> Last_Current = Pid -> Current;
	
	if(Pid -> Total_Out > Pid -> Max_Total_Out) Pid -> Total_Out = Pid -> Max_Total_Out;
	if(Pid -> Total_Out < -Pid -> Max_Total_Out) Pid -> Total_Out = -Pid -> Max_Total_Out;
}







void Pid_SingleCircle_Calc(Pid_InitTypeDef *Pid, double Target)
{
	Pid -> Target = Target;
	Pid -> Error = Pid -> Target - Pid -> Current;
	
	Pid -> KP_Part = Pid -> Error * Pid -> KP;
	
	Pid -> KI_Single_Part += Pid -> Error *  Pid -> KI;
	if(fabs(Pid -> KI_Single_Part) > Pid -> KI_Single_Part_Max)
	{
		if(Pid -> KI_Single_Part > 0)
			Pid -> KI_Single_Part = Pid -> KI_Single_Part_Max;
		else
			Pid -> KI_Single_Part = - Pid -> KI_Single_Part_Max;
	}
	
	Pid -> KI_Sum += Pid -> KI_Single_Part;
	if(fabs(Pid -> KI_Sum) > Pid -> KI_Sum_Max)
	{
		if(Pid -> KI_Sum > 0)
			Pid -> KI_Sum = Pid -> KI_Sum_Max;
		else
			Pid -> KI_Sum = - Pid -> KI_Sum_Max;
	}
	
	Pid -> KD_Part = (Pid -> Last_Current - Pid -> Current) * Pid -> KD;
	
	Pid -> Total_Out = Pid -> KP_Part + Pid -> KI_Sum + Pid -> KD_Part;
	
	Pid -> Last_Current = Pid -> Current;
	
	if(Pid -> Total_Out > Pid -> Max_Total_Out) Pid -> Total_Out = Pid -> Max_Total_Out;
	if(Pid -> Total_Out < -Pid -> Max_Total_Out) Pid -> Total_Out = -Pid -> Max_Total_Out;
}




void Pid_SetCurrent(Pid_InitTypeDef *Pid, double Current)
{
	Pid -> Current = Current;
	return;
}


void Pid_SetPosCurrent(Pid_InitTypeDef *Pid, double Current)
{
	Pid -> Pos_Current = Current;
	return;
}


void YAW_Pid_DoubleCircle_Calc(Pid_InitTypeDef *Pid , double Target)
{
	Pid -> Pos_Target = Target;
	Pid -> Pos_Error = Pid -> Pos_Target - Pid -> Pos_Current;
	
	Pid -> Pos_KP_Part = Pid -> Pos_Error * Pid -> Pos_KP;
	
	Pid -> Pos_KI_Single_Part += Pid -> Pos_Error *  Pid -> Pos_KI;
	if(fabs(Pid -> Pos_KI_Single_Part) > Pid -> Pos_KI_Single_Part_Max)
	{
		if(Pid -> Pos_KI_Single_Part > 0)
			Pid -> Pos_KI_Single_Part = Pid -> Pos_KI_Single_Part_Max;
		else
			Pid -> Pos_KI_Single_Part = - Pid -> Pos_KI_Single_Part_Max;
	}
	
	Pid -> Pos_KI_Sum += Pid -> Pos_KI_Single_Part;
	if(fabs(Pid -> Pos_KI_Sum) >  Pid -> Pos_KI_Sum_Max)
	{
		if(Pid -> Pos_KI_Sum > 0)
			Pid -> Pos_KI_Sum = Pid -> Pos_KI_Sum_Max;
		else
			Pid -> Pos_KI_Sum = - Pid -> Pos_KI_Sum_Max;
	}
	
	Pid -> Pos_KD_Part = (Pid -> Pos_Last_Current - Pid -> Pos_Current) * Pid -> Pos_KD;
	
	Pid -> Pos_Total_Out = Pid -> Pos_KP_Part + Pid -> Pos_KI_Sum + Pid -> Pos_KD_Part;
	
	Pid -> Pos_Last_Current = Pid -> Pos_Current;
	
	if(Pid -> Pos_Total_Out > Pid -> Right_Pos_Max_Total_Out) Pid -> Pos_Total_Out = Pid -> Right_Pos_Max_Total_Out;
	if(Pid -> Pos_Total_Out < -Pid -> Left_Pos_Max_Total_Out) Pid -> Pos_Total_Out = -Pid -> Left_Pos_Max_Total_Out;

  ////////////////
	
	
	Pid -> Target = Pid -> Pos_Total_Out; 
	Pid -> Error = Pid -> Target - Pid -> Current;
	
	Pid -> KP_Part = Pid -> Error * Pid -> KP;
	
	Pid -> KI_Single_Part += Pid -> Error *  Pid -> KI;
	if(fabs(Pid -> KI_Single_Part) > Pid -> KI_Single_Part_Max)
	{
		if(Pid -> KI_Single_Part > 0)
			Pid -> KI_Single_Part = Pid -> KI_Single_Part_Max;
		else
			Pid -> KI_Single_Part = - Pid -> KI_Single_Part_Max;
	}
	
	Pid -> KI_Sum += Pid -> KI_Single_Part;
	if(fabs(Pid -> KI_Sum) > Pid -> KI_Sum_Max)
	{
		if(Pid -> KI_Sum > 0)
			Pid -> KI_Sum = Pid -> KI_Sum_Max;
		else
			Pid -> KI_Sum = - Pid -> KI_Sum_Max;
	}
	
	Pid -> KD_Part = (Pid -> Last_Current - Pid -> Current) * Pid -> KD;
	
	Pid -> Total_Out = Pid -> KP_Part + Pid -> KI_Sum + Pid -> KD_Part;
	
	Pid -> Last_Current = Pid -> Current;
	
	if(Pid -> Total_Out > Pid -> Max_Total_Out) Pid -> Total_Out = Pid -> Max_Total_Out;
	if(Pid -> Total_Out < -Pid -> Max_Total_Out) Pid -> Total_Out = -Pid -> Max_Total_Out;
}


void YAW_Pid_SetMotorLimit(Pid_InitTypeDef *Pid, double Pos_KI_Single_Part_Max, double Pos_KI_Sum_Max,  double Left_Pos_Max_Total_Out, double Right_Pos_Max_Total_Out, double KI_Single_Part_Max, double KI_Sum_Max, double Max_Total_Out)
{
	Pid -> KI_Single_Part_Max = KI_Single_Part_Max;
	Pid -> KI_Sum_Max = KI_Sum_Max;
	Pid -> Max_Total_Out = Max_Total_Out;
	Pid -> Pos_KI_Single_Part_Max = Pos_KI_Single_Part_Max;
	Pid -> Pos_KI_Sum_Max = Pos_KI_Sum_Max;
	Pid -> Left_Pos_Max_Total_Out = Left_Pos_Max_Total_Out;	
	Pid -> Right_Pos_Max_Total_Out = Right_Pos_Max_Total_Out;	
	
}

