#include "motor.h"
#include "DBUS.h"
#include "math.h"
#include "stdlib.h"
#include "can.h"

Motor_TypeDef Motor_1 = {0};
Motor_TypeDef Motor_2 = {0};
Motor_TypeDef Motor_3 = {0};
Motor_TypeDef Motor_4 = {0};
Motor_TypeDef Motor_5 = {0};
Motor_TypeDef Motor_6 = {0};
Motor_TypeDef Motor_7 = {0};

uint32_t init_time = 0;


double angle_threekills(double angle)
{
	double a = fabs(angle - Pos_1);
	double b = fabs(angle - Pos_2);
	double c = fabs(angle - Pos_3);
	
	if(a > b)
		if(b > c)
			return Pos_3;
		else
			return Pos_2;
  else
    if(a > c)
      return Pos_3;
    else
      return Pos_1;			
}

uint8_t order_threekills(double angle)
{
	double a = fabs(angle - Pos_1);     // 86
	double b = fabs(angle - Pos_2);    // 213
	double c = fabs(angle - Pos_3);    // 331
	
	if(a > b)
		if(b > c)
			return 3;
		else
			return 2;
  else
    if(a > c)
      return 3;
    else
      return 1;			
}



void Motor_Decode(FDCAN_RxFrame_TypeDef *Motor_rec)
{
    switch(Motor_rec -> Header.Identifier)
    {
        case 0x201:  // ??1:ID=0x201,???0x205??
        {
            Motor_1.Motor.Pos = (int16_t)(((Motor_rec -> Data[0]) << 8) | (Motor_rec -> Data[1]));
            Motor_1.Motor.Speed = (int16_t)((Motor_rec -> Data[2] << 8) | Motor_rec -> Data[3]); 

            Motor_1.Motor.Raw_Pos = Motor_1.Motor.Pos / 8192.f * 360;
            Motor_1.Motor.Pos_div = Motor_1.Motor.Pos - Motor_1.Motor.Last_Pos;

            if (Motor_1.Motor.Pos_div < -340)
            {
                Motor_1.Motor.circle++;
            }
            else if (Motor_1.Motor.Pos_div > 340)
            {
                Motor_1.Motor.circle--;
            }

            Motor_1.Motor.shaft_angle = Motor_1.Motor.circle * 360.0f + Motor_1.Motor.Raw_Pos;
            
            // ?????:??????,???6???
            Motor_1.Motor.SpeedBuf[Motor_1.Motor.BufCount++] = Motor_1.Motor.Speed;
            if (Motor_1.Motor.BufCount >= 6)
            {
                Motor_1.Motor.BufCount = 0;
            }

            // ????:??6???????(???0x205???sum???)
            Motor_1.Motor.total_speed = 0;  // ???????,??????
            for (uint8_t i = 0; i < 6; i ++)
            {
                Motor_1.Motor.total_speed += Motor_1.Motor.SpeedBuf[i];
            }
            Motor_1.Motor.Filter_Speed = Motor_1.Motor.total_speed / 6;
            
            Motor_1.RxFrame.Header.Identifier = 0x201;  // ??????ID
        
            // ???????????
            Motor_1.Motor.Last_Speed = Motor_1.Motor.Speed;
            Motor_1.Motor.Last_Pos = Motor_1.Motor.Pos;
            
            // ?PID???????
            Motor_1.Pid.Current = Motor_1.Motor.Speed;
            Motor_1.Pid.Pos_Current = Motor_1.Motor.shaft_angle;

            break;
        }

        case 0x202:  // ??2:ID=0x202,???0x205??
        {
            Motor_2.Motor.Pos = (int16_t)(((Motor_rec -> Data[0]) << 8) | (Motor_rec -> Data[1]));
            Motor_2.Motor.Speed = (int16_t)((Motor_rec -> Data[2] << 8) | Motor_rec -> Data[3]);

            Motor_2.Motor.Raw_Pos = Motor_2.Motor.Pos / 8192.f * 360;
            Motor_2.Motor.Pos_div = Motor_2.Motor.Pos - Motor_2.Motor.Last_Pos;

            if (Motor_2.Motor.Pos_div < -340)
            {
                Motor_2.Motor.circle++;
            }
            else if (Motor_2.Motor.Pos_div > 340)
            {
                Motor_2.Motor.circle--;
            }

            Motor_2.Motor.shaft_angle = Motor_2.Motor.circle * 360.0f + Motor_2.Motor.Raw_Pos;
            
            Motor_2.Motor.SpeedBuf[Motor_2.Motor.BufCount++] = Motor_2.Motor.Speed;
            if (Motor_2.Motor.BufCount >= 6)
            {
                Motor_2.Motor.BufCount = 0;
            }

            Motor_2.Motor.total_speed = 0;
            for (uint8_t i = 0; i < 6; i ++)
            {
                Motor_2.Motor.total_speed += Motor_2.Motor.SpeedBuf[i];
            }
            Motor_2.Motor.Filter_Speed = Motor_2.Motor.total_speed / 6;
            
            Motor_2.RxFrame.Header.Identifier = 0x202;  

            Motor_2.Motor.Last_Speed = Motor_2.Motor.Speed;
            Motor_2.Motor.Last_Pos = Motor_2.Motor.Pos;

            Motor_2.Pid.Current = Motor_2.Motor.Filter_Speed;
            Motor_2.Pid.Pos_Current = Motor_2.Motor.shaft_angle;

            break;
        }        

        case 0x203:  
        {
            Motor_3.Motor.Pos = (int16_t)(((Motor_rec -> Data[0]) << 8) | (Motor_rec -> Data[1]));
            Motor_3.Motor.Speed = (int16_t)((Motor_rec -> Data[2] << 8) | Motor_rec -> Data[3]);

            Motor_3.Motor.Raw_Pos = Motor_3.Motor.Pos / 8192.f * 360;
            Motor_3.Motor.Pos_div = Motor_3.Motor.Pos - Motor_3.Motor.Last_Pos;

            if (Motor_3.Motor.Pos_div < -340)
            {
                Motor_3.Motor.circle++;
            }
            else if (Motor_3.Motor.Pos_div > 340)
            {
                Motor_3.Motor.circle--;
            }

            Motor_3.Motor.shaft_angle = Motor_3.Motor.circle * 360.0f + Motor_3.Motor.Raw_Pos;
            
            Motor_3.Motor.SpeedBuf[Motor_3.Motor.BufCount++] = Motor_3.Motor.Speed;
            if (Motor_3.Motor.BufCount >= 6)
            {
                Motor_3.Motor.BufCount = 0;
            }

            Motor_3.Motor.total_speed = 0;
            for (uint8_t i = 0; i < 6; i ++)
            {
                Motor_3.Motor.total_speed += Motor_3.Motor.SpeedBuf[i];
            }
            Motor_3.Motor.Filter_Speed = Motor_3.Motor.total_speed / 6;
            
            Motor_3.RxFrame.Header.Identifier = 0x203;  

            Motor_3.Motor.Last_Speed = Motor_3.Motor.Speed;
            Motor_3.Motor.Last_Pos = Motor_3.Motor.Pos;

            Motor_3.Pid.Current = Motor_3.Motor.Speed;
            Motor_3.Pid.Pos_Current = Motor_3.Motor.shaft_angle;

            break;
        }        

        case 0x204:  // ??4:ID=0x204,???0x205??
        {
            Motor_4.Motor.Pos = (int16_t)(((Motor_rec -> Data[0]) << 8) | (Motor_rec -> Data[1]));
            Motor_4.Motor.Speed = (int16_t)((Motor_rec -> Data[2] << 8) | Motor_rec -> Data[3]);

            Motor_4.Motor.Raw_Pos = Motor_4.Motor.Pos / 8192.f * 360;
            Motor_4.Motor.Pos_div = Motor_4.Motor.Pos - Motor_4.Motor.Last_Pos;

            if (Motor_4.Motor.Pos_div < -340)
            {
                Motor_4.Motor.circle++;
            }
            else if (Motor_4.Motor.Pos_div > 340)
            {
                Motor_4.Motor.circle--;
            }

            Motor_4.Motor.shaft_angle = Motor_4.Motor.circle * 360.0f + Motor_4.Motor.Raw_Pos;
            
            Motor_4.Motor.SpeedBuf[Motor_4.Motor.BufCount++] = Motor_4.Motor.Speed;
            if (Motor_4.Motor.BufCount >= 6)
            {
                Motor_4.Motor.BufCount = 0;
            }

            Motor_4.Motor.total_speed = 0;
            for (uint8_t i = 0; i < 6; i ++)
            {
                Motor_4.Motor.total_speed += Motor_4.Motor.SpeedBuf[i];
            }
            Motor_4.Motor.Filter_Speed = Motor_4.Motor.total_speed / 6;
            
            Motor_4.RxFrame.Header.Identifier = 0x204;

            Motor_4.Motor.Last_Speed = Motor_4.Motor.Speed;
            Motor_4.Motor.Last_Pos = Motor_4.Motor.Pos;

            Motor_4.Pid.Current = Motor_4.Motor.Speed;
            Motor_4.Pid.Pos_Current = Motor_4.Motor.shaft_angle;

            break;
        }        

        case 0x205:  
        {
            Motor_5.Motor.Pos = (int16_t)(((Motor_rec -> Data[0]) << 8) | (Motor_rec -> Data[1]));
            Motor_5.Motor.Speed = (int16_t)((Motor_rec -> Data[2] << 8) | Motor_rec -> Data[3]);

            Motor_5.Motor.Raw_Pos = Motor_5.Motor.Pos / 8192.f * 360;
            Motor_5.Motor.Pos_div = Motor_5.Motor.Pos - Motor_5.Motor.Last_Pos;

            if (Motor_5.Motor.Pos_div < -340)
            {
                Motor_5.Motor.circle++;
            }
            else if (Motor_5.Motor.Pos_div > 340)
            {
                Motor_5.Motor.circle--;
            }

            Motor_5.Motor.shaft_angle = Motor_5.Motor.circle * 360.0f + Motor_5.Motor.Raw_Pos;
            
            Motor_5.Motor.SpeedBuf[Motor_5.Motor.BufCount++] = Motor_5.Motor.Speed;
            if (Motor_5.Motor.BufCount >= 6)
            {
                Motor_5.Motor.BufCount = 0;
            }

            Motor_5.Motor.total_speed = 0;
            for (uint8_t i = 0; i < 6; i ++)
            {
                Motor_5.Motor.total_speed += Motor_5.Motor.SpeedBuf[i];
            }
            Motor_5.Motor.Filter_Speed = Motor_5.Motor.total_speed / 6;
            
            Motor_5.RxFrame.Header.Identifier = 0x205; 

            Motor_5.Motor.Last_Speed = Motor_5.Motor.Speed;
            Motor_5.Motor.Last_Pos = Motor_5.Motor.Pos;

            Motor_5.Pid.Current = Motor_5.Motor.Speed;
            Motor_5.Pid.Pos_Current = Motor_5.Motor.shaft_angle;

            break;
        }        

		case 0x206:
		{

				Motor_6.Motor.Pos = (int16_t)(((Motor_rec -> Data[0]) << 8) | (Motor_rec -> Data[1]));
							
			  Motor_6.Motor.Speed = (int16_t)((Motor_rec -> Data[2] << 8) | Motor_rec -> Data[3]);
        
//			  if(Motor_6.Motor.first_flag == 0)
//				{
//					Motor_6.Motor.zero_angle = Motor_6.Motor.Pos;
//					Motor_6.Motor.first_flag ++;
//				}
				
				Motor_6.Motor.Raw_Pos = Motor_6.Motor.Pos / 8192.f * 360.f;
				Motor_6.Motor.Pos_div = Motor_6.Motor.Raw_Pos - Motor_6.Motor.Last_Pos;

				if (Motor_6.Motor.Pos_div < -340)
				{
						Motor_6.Motor.circle++;
				}
				else if (Motor_6.Motor.Pos_div > 340)
				{
						Motor_6.Motor.circle--;
				}

				Motor_6.Motor.shaft_angle = Motor_6.Motor.circle * 360.0f + Motor_6.Motor.Raw_Pos;
				
				Motor_6.Motor.SpeedBuf[Motor_6.Motor.BufCount++] = Motor_6.Motor.Speed;
				if (Motor_6.Motor.BufCount >= 6)
				{
						Motor_6.Motor.BufCount = 0;
				}

				int32_t sum = 0;
				for (uint8_t i = 0; i < 6; i ++)
				{
						sum += Motor_6.Motor.SpeedBuf[i];
				}
				Motor_6.Motor.Filter_Speed = sum / 6;
				
				Motor_6.RxFrame.Header.Identifier = 0x206;  

				Motor_6.Motor.Last_Speed = Motor_6.Motor.Speed;
				Motor_6.Motor.Last_Pos = Motor_6.Motor.Raw_Pos;
				
				Motor_6.Pid.Current = Motor_6.Motor.Speed;
				Motor_6.Pid.Pos_Current = Motor_6.Motor.shaft_angle;

				break;
			}		

        case 0x207:  
        {
            Motor_7.Motor.Pos = (int16_t)(((Motor_rec -> Data[0]) << 8) | (Motor_rec -> Data[1]));
            Motor_7.Motor.Speed = (int16_t)((Motor_rec -> Data[2] << 8) | (Motor_rec -> Data[3]));

            Motor_7.Motor.Raw_Pos = Motor_7.Motor.Pos / 8192.f * 360;
            Motor_7.Motor.Pos_div = Motor_7.Motor.Pos - Motor_7.Motor.Last_Pos;

            if (Motor_7.Motor.Pos_div < -340)
            {
                Motor_7.Motor.circle++;
            }
            else if (Motor_7.Motor.Pos_div > 340)
            {
                Motor_7.Motor.circle--;
            }

            Motor_7.Motor.shaft_angle = Motor_7.Motor.circle * 360.0f + Motor_7.Motor.Raw_Pos;
            
            Motor_7.Motor.SpeedBuf[Motor_7.Motor.BufCount++] = Motor_7.Motor.Speed;
            if (Motor_7.Motor.BufCount >= 6)
            {
                Motor_7.Motor.BufCount = 0;
            }

            Motor_7.Motor.total_speed = 0;
            for (uint8_t i = 0; i < 6; i ++)
            {
                Motor_7.Motor.total_speed += Motor_7.Motor.SpeedBuf[i];
            }
            Motor_7.Motor.Filter_Speed = Motor_7.Motor.total_speed / 6;
            
            Motor_7.RxFrame.Header.Identifier = 0x207;

            Motor_7.Motor.Last_Speed = Motor_7.Motor.Speed;
            Motor_7.Motor.Last_Pos = Motor_7.Motor.Pos;

            Motor_7.Pid.Current = Motor_7.Motor.Speed;
            Motor_7.Pid.Pos_Current = Motor_7.Motor.shaft_angle;

            break;
        }
    }
}


HAL_StatusTypeDef  Status;
static int16_t shoot_speed = 1000;
uint8_t to;


void Motor_Send(FDCAN_TxFrame_TypeDef *TxFrame)
{
	Status = HAL_FDCAN_AddMessageToTxFifoQ(TxFrame -> hcan, &TxFrame -> Header, TxFrame -> Data);	
}



float Raw_Pos_Handle(float Raw_Pos)
{
	if(Raw_Pos > 180.0)
	{
		return -(Raw_Pos - 360.0);
	}
	
	else if(Raw_Pos < -180.0)
	{
		return (Raw_Pos + 360.0);
	}
	
	else
		return Raw_Pos;
}

float degree2rad(float degree_angle)
{
	float rad_angle;
	rad_angle = degree_angle / 180.0 * PI;
	return rad_angle;
}

extern uint8_t flag;
double target_angle = 0;;
uint8_t order = 0;
uint8_t first_flag1 = 0; 
uint8_t first_flag2 = 0;
uint8_t first_flag3 = 0;
uint8_t first_flag4 = 0;
uint8_t first_flag5 = 0;
uint8_t first_flag6 = 0;
uint8_t first_flag_test = 0;
int32_t now = 0;
int32_t last1 = 0;
uint8_t remote_first = 0;
float temp_angle = 0;
float angle = 0;
float tff = 0;
float tff_current = 0;
float total_out_current = 0;
float rad_angle = 0;
void Motor_Ctrl(Motor_TypeDef *motor)
{
	
	switch(motor -> RxFrame.Header.Identifier)
	{
		case 0x201:
		{
			Pid_SetMotor(&motor -> Pid, 50, 0, 1, 0, 0, 0);
	    Pid_SetMotorLimit(&motor -> Pid, 0, 0, 3000, 0, 0, 0);
			Pid_SingleCircle_Calc(&motor -> Pid, shoot_speed);

			FDCAN_Motor1.Header.Identifier = 0x1FE;
			
			FDCAN_Motor1.Data[0] = (uint8_t)((int32_t)(motor -> Pid.Total_Out) >> 8);
			FDCAN_Motor1.Data[1] = (uint8_t)((int32_t)(motor -> Pid.Total_Out));

			break;
		}
		case 0x202:
		{
			Pid_SetMotor(&motor -> Pid, 50, 0, 1, 0, 0, 0);


	    Pid_SetMotorLimit(&motor -> Pid, 0, 0, 3000, 0, 0, 0);
			Pid_SingleCircle_Calc(&motor -> Pid, shoot_speed);

			
			FDCAN_Motor1.Header.Identifier = 0x1FE;
			
			FDCAN_Motor1.Data[2] = (uint8_t)((int32_t)(motor -> Pid.Total_Out) >> 8);
			FDCAN_Motor1.Data[3] = (uint8_t)((int32_t)(motor -> Pid.Total_Out));

			break;
		}
		case 0x203:
		{
			Pid_SetMotor(&motor -> Pid, 50, 0, 1, 0, 0, 0);
	    Pid_SetMotorLimit(&motor -> Pid, 0, 0, 2000, 0, 0, 0);
			Pid_SingleCircle_Calc(&motor -> Pid, shoot_speed);

			
			FDCAN_Motor1.Header.Identifier = 0x1FE;
			
			FDCAN_Motor1.Data[4] = (uint8_t)((int32_t)(motor -> Pid.Total_Out) >> 8);
			FDCAN_Motor1.Data[5] = (uint8_t)((int32_t)(motor -> Pid.Total_Out));

			break;
		}
		case 0x204:
		{
			
			Pid_SetMotor(&motor -> Pid, 50, 0, 1, 0, 0, 0);
	    Pid_SetMotorLimit(&motor -> Pid, 0, 0, 2000, 0, 0, 0);
			Pid_SingleCircle_Calc(&motor -> Pid, shoot_speed);
	
			FDCAN_Motor1.Header.Identifier = 0x1FE;
			
			FDCAN_Motor1.Data[6] = (uint8_t)((int32_t)(motor -> Pid.Total_Out) >> 8);
			FDCAN_Motor1.Data[7] = (uint8_t)((int32_t)(motor -> Pid.Total_Out));

			break;
		}
case 0x205:
{
			
    Pid_SetMotor(&motor -> Pid, 600, 0.01, 1, 0, 0, 0);
    Pid_SetMotorLimit(&motor -> Pid, 200, 1000, 19000, 0, 0, 0);
			
    if(P_stRemoteData_Recv.ch3 > 400)
    {
        Pid_SingleCircle_Calc(&motor -> Pid, -200);
        if(motor -> Pid.Total_Out > 0)
        {
					  motor -> Pid.Target = 0;
					
            motor -> Pid.Total_Out = 0;			
            FDCAN_Motor2.Data[0] = 0;
            FDCAN_Motor2.Data[1] = 0;
        }		
    }
			
    if(P_stRemoteData_Recv.ch3 < -400 )
    {
        Pid_SingleCircle_Calc(&motor -> Pid, 200);
        if(motor -> Pid.Total_Out < 0)
        {
					  motor -> Pid.Target = 0;
					
            motor -> Pid.Total_Out = 0;			
            FDCAN_Motor2.Data[0] = 0;
            FDCAN_Motor2.Data[1] = 0;
        }
    }
			
    if(abs(P_stRemoteData_Recv.ch3) < 400)
    {
				motor -> Pid.Target = 0;
			
        Pid_DoubleCircle_Calc(&motor -> Pid, 0);
        motor -> Pid.Total_Out = 0;
        FDCAN_ClearData(&FDCAN_Motor2);
    }
			
    FDCAN_Motor2.Header.Identifier = 0x200;
			
    FDCAN_Motor2.Data[0] = (uint8_t)((int32_t)(motor -> Pid.Total_Out) >> 8);
    FDCAN_Motor2.Data[1] = (uint8_t)((int32_t)(motor -> Pid.Total_Out));

    break;
}		

   case 0x206:             //magazine
		{
			
//////////////////////////////
			
//			if(P_stRemoteData_Recv.ch8 == 1694 || P_stRemoteData_Recv.ch8 == 353)
//			 now = P_stRemoteData_Recv.ch8;
//			
//			if(remote_first == 0)
//			{
//				if(now != 0)
//				{					
//					last1 = now;
//				  remote_first ++;
//				}
//			}
//			
//			if(now != last1)
//			{
//				HAL_Delay(100);
//				flag ++;
//			}
//			
//			
//			last1 = now;
			
			
			
			
									
			if(flag == 1)
			{
				if(first_flag3 == 0)
				{
					switch(order)
					{
						case 2:
						{
							target_angle = Pos_3 - 360.0;
							break;
						}
						case 3:
						{
							target_angle = Pos_1;
							break;
						}
						case 4:
						{
							target_angle = Pos_2;
							break;
						}					 					
					}
					
					first_flag3 ++;
				}
				Pid_DoubleCircle_Calc(&motor -> Pid, target_angle);	
				
				temp_angle = Pos_2 - Motor_6.Motor.Raw_Pos;
				angle = fabsf(Raw_Pos_Handle(temp_angle));
        
				if(Motor_6.Motor.Raw_Pos > Pos_2)
				{
					tff = weight_3 * radius * sin(degree2rad(120.f - angle))
							 -weight_1 * radius * sin(degree2rad(angle))
							 -weight_2 * radius * sin(degree2rad(60.f - angle));						
				}
				
				else
				{
					tff = weight_3 * radius * sin(degree2rad(60.f - angle))
							 +weight_1 * radius * sin(degree2rad(angle))
							 -weight_2 * radius * sin(degree2rad(120.f - angle));						
				}				
				
				tff_current = -tff / torque_per_A * current_transfer_para;				
//				tff_current = 0;				
				
				total_out_current = Motor_6.Pid.Total_Out;
			}
			
			
			else if(flag == 2)   //
			{
				if(first_flag4 == 0)
				{
					order ++;
					switch(order)
					{
						case 3:
						{
							target_angle = -87.5;
							break;
						}
						case 4:
						{
							target_angle = (Pos_1 + Pos_3 - 360.f) / 2.f;
							break;
						}
						case 5:
						{
							target_angle = (Pos_2 + Pos_1) / 2.0f;
							break;
						}
					}
					first_flag4 ++;
					
				}
				
				Pid_DoubleCircle_Calc(&motor -> Pid, target_angle);					
				temp_angle = Pos_2 - Motor_6.Motor.Raw_Pos;
				angle = fabsf(Raw_Pos_Handle(temp_angle));

				tff = weight_3 * radius * sin(degree2rad(60.f - angle))
				     -weight_2 * radius * sin(degree2rad(120.f - angle));
				
				tff_current = -tff / torque_per_A * current_transfer_para;
        
//				tff_current = 0;
				total_out_current = tff_current + Motor_6.Pid.Total_Out;
        
			}
			
			else if(flag == 3)  //
			{
				if(first_flag5 == 0)
				{
					switch(order)
					{
						case 3:
						{
							target_angle = Pos_2 - 360.0;
							break;
						}
						case 4:
						{
							target_angle = Pos_3 - 360;
							break;
						}
						case 5:
						{
							target_angle = Pos_1;
						}
					}
					
					first_flag5 ++;
				}
				Pid_DoubleCircle_Calc(&motor -> Pid, target_angle);	
				temp_angle = Pos_2 - Motor_6.Motor.Raw_Pos;
				angle = fabsf(Raw_Pos_Handle(temp_angle));

				if(angle < 120.0)
				{
					tff = -weight_3 * radius * sin(degree2rad(angle - 60.f))
					      -weight_2 * radius * sin(degree2rad(120.0 - angle));
				}
				else
				{
					tff = +weight_2 * radius * sin(degree2rad(angle - 120.f))
					     -weight_3 * radius * cos(degree2rad(150.f - angle));
				}
				tff_current = -tff / torque_per_A * current_transfer_para;
//				tff_current = 0;
				total_out_current = tff_current + Motor_6.Pid.Total_Out;
//				total_out_current = tff_current;

        				
			}
			
			
			else if(flag == 4)    //
			{
				Pid_SetMotor(&Motor_6.Pid, 7.0, 0, 0.0 , 67.0, 0, 1.1);  // 110   10.5   1.0
				Pid_SetMotorLimit(&Motor_6.Pid, 0, 0, 275.0, 0, 0, 8000.0);  // 600  8000
							
				target_angle = (Pos_1 + Pos_3 - 360.f) / 2.0 - 10.f;
				Pid_DoubleCircle_Calc(&motor -> Pid, target_angle);	
				total_out_current = Motor_6.Pid.Total_Out;
			}
			
			else if(flag == 5)      //
			{
				target_angle = Pos_3 - 360.f;
				Pid_DoubleCircle_Calc(&motor -> Pid, target_angle);	
				temp_angle = Pos_2 - Motor_6.Motor.Raw_Pos;
				angle = fabsf(Raw_Pos_Handle(temp_angle));
				
				if(angle > 120.f)
				{
					tff = -weight_3 * radius * sin(degree2rad(angle - 120.f));
				}
				else 
				{
					tff = weight_3 *radius * sin(degree2rad(120.f - angle));
				}
				tff_current = -tff / torque_per_A * current_transfer_para;
//				tff_current = 0;
				total_out_current = tff_current + Motor_6.Pid.Total_Out;
//				total_out_current = tff_current;
				
			}
			
			else if(flag == 6)
			{
				if(first_flag6 == 0)
				{
					target_angle -= 60;
					first_flag6 ++;
				}
				Pid_DoubleCircle_Calc(&motor -> Pid, target_angle);			
        total_out_current = Motor_6.Pid.Total_Out;				
   				
			}
			
			
						
			FDCAN_Motor1.Header.Identifier = 0x1FE;
			
			FDCAN_Motor1.Data[2] = (uint8_t)((int32_t)(total_out_current) >> 8);
			FDCAN_Motor1.Data[3] = (uint8_t)((int32_t)(total_out_current));

			break;
		}
		
/********************************************/ 		
		
case 0x207:
{
    
    Pid_SetMotor(&motor -> Pid, 100, 0.1, 10, 0, 0, 0);
    Pid_SetMotorLimit(&motor -> Pid, 50, 2000, 10000, 0, 0, 0);
    
    if(P_stRemoteData_Recv.ch2 > 400 && P_stRemoteData_Recv.ch5 == 1694)
    {
        Pid_SingleCircle_Calc(&motor -> Pid, -2200);
        if(motor -> Pid.Total_Out > 0)
        {
            motor -> Pid.Target = 0;
            motor -> Pid.Total_Out = 0;			
            FDCAN_Motor2.Data[4] = 0;
            FDCAN_Motor2.Data[5] = 0;
        }		
    }
    
    if(P_stRemoteData_Recv.ch2 < -400 && P_stRemoteData_Recv.ch5 == 1694)
    {
        Pid_SingleCircle_Calc(&motor -> Pid, 2200);
			  for(;flag == 0;flag ++)
			{
				to = motor->Pid.Total_Out;
			}
        if(motor -> Pid.Total_Out < 0)
        {
            motor -> Pid.Target = 0;
            
            motor -> Pid.Total_Out = 0;			
            FDCAN_Motor2.Data[4] = 0;
            FDCAN_Motor2.Data[5] = 0;
        }
    }
    
    if(abs(P_stRemoteData_Recv.ch2) < 50)
    {
        Pid_SingleCircle_Calc(&motor -> Pid, 0);
        motor -> Pid.Target = 0;
        
        motor -> Pid.Total_Out = 0;
        FDCAN_ClearData(&FDCAN_Motor2);
    }
    
    FDCAN_Motor2.Header.Identifier = 0x200;
    
    FDCAN_Motor2.Data[4] = (uint8_t)((int32_t)(motor -> Pid.Total_Out) >> 8);
    FDCAN_Motor2.Data[5] = (uint8_t)((int32_t)(motor -> Pid.Total_Out));

    break;
    }				

	}
}


void MOTOR_CTRL(void)
{
		Motor_Ctrl(&Motor_1);
		Motor_Ctrl(&Motor_2);
		Motor_Ctrl(&Motor_3);
		Motor_Ctrl(&Motor_4);
		Motor_Ctrl(&Motor_5);
		Motor_Ctrl(&Motor_6);
		Motor_Ctrl(&Motor_7);
}

void FrictionMotor_Ctrl(void)
{
		Motor_Ctrl(&Motor_1);
		Motor_Ctrl(&Motor_2);

	  Motor_Ctrl(&Motor_3);
		Motor_Ctrl(&Motor_4);

}	

void FullAuto_MotorSetPos(Motor_TypeDef *motor, double Target)
{
	switch(motor -> RxFrame.Header.Identifier)
	{
		case 0x205:
		{
			break;
		}
		
		case 0x206:
		{
			Pid_SetMotor(&motor -> Pid, 100, 0, 10 , 50, 0, 5);
			Pid_SetMotorLimit(&motor -> Pid, 0, 0, 8000	, 0, 0, 900);
      Pid_DoubleCircle_Calc(&motor -> Pid, Target);
			
			FDCAN_Motor2.Header.Identifier = 0x1FF;
			
			FDCAN_Motor2.Data[2] = (uint8_t)((int32_t)(motor -> Pid.Total_Out) >> 8);
			FDCAN_Motor2.Data[3] = (uint8_t)((int32_t)(motor -> Pid.Total_Out));
      
			break;
		}
		
//		case 0x207:
//		{
//    Pid_SetMotor(&motor -> Pid, 80, 0.1, 5, 0, 0, 0);
//    Pid_SetMotorLimit(&motor -> Pid, 50, 2000, 7000, 0, 0, 0);
//			
//		if(first_left == 0)
//		{
//			Pid_SingleCircle_Calc(&motor -> Pid, 2200);
//		}
//    else
//		{
//			Pid_SingleCircle_Calc(&motor -> Pid, -2200);
//		}			
//    
//		
//		FDCAN_Motor2.Header.Identifier = 0x1FF;
//		
//		FDCAN_Motor2.Data[4] = (uint8_t)(motor -> Pid.Total_Out >> 8);
//		FDCAN_Motor2.Data[5] = (uint8_t)(motor -> Pid.Total_Out);
//		
//		break;
//	}
	}
}

void FullAuto_ShootMotor(double Target)
{
	FullAuto_MotorSetPos(&Motor_6, Target);
}


void FullAuto_ChangeMagzine_Motor(void)
{
	FullAuto_MotorSetPos(&Motor_7, 0);
}

void FullAuto_ShootMotor_Stop(void)
{
	FDCAN_Motor2.Data[2] = 0;
	FDCAN_Motor2.Data[3] = 0;
}

void FullAuto_MagzineMotor_Stop(void)
{
	FDCAN_Motor2.Data[4] = 0;
	FDCAN_Motor2.Data[5] = 0;

}


void Motor_StopAll(void)
{
			FDCAN_Motor1.Data[0] = 0;
			FDCAN_Motor1.Data[1] = 0;
			FDCAN_Motor1.Data[2] = 0;
			FDCAN_Motor1.Data[3] = 0;
			FDCAN_Motor1.Data[4] = 0;
			FDCAN_Motor1.Data[5] = 0;
			FDCAN_Motor1.Data[6] = 0;
	    FDCAN_Motor2.Data[0] = 0;
	    FDCAN_Motor2.Data[1] = 0;
	    FDCAN_Motor2.Data[2] = 0;
	    FDCAN_Motor2.Data[3] = 0;
	    FDCAN_Motor2.Data[4] = 0;
	    FDCAN_Motor2.Data[5] = 0;
	
}
