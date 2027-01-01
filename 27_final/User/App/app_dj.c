#include "dri_dj.h"
#include "pid.h"

float current_shaft_pos;
uint8_t first_engage_flag = 0;
uint8_t first_dis_engage_flag = 0;
uint8_t light_door_cmd;
uint8_t first_entry_disengage_flag = 0;
uint32_t dis_engage_counter = 0;
uint8_t exti_cmd;
uint8_t where_is_trigger = 9;
extern uint8_t times;
uint16_t engage_times = 0;
uint8_t engage_stop_flag = 0;
uint8_t motor_2006_dead_flag = 0;
uint16_t motor_2006_dead_counter = 0;

void engage(void)
{
	where_is_trigger = 10;
	exti_cmd = 0;
	first_dis_engage_flag = 0;
	first_entry_disengage_flag = 0;
	dis_engage_counter = 0;
	light_door_cmd = 1;
	first_dis_engage_flag = 0;
	
	if(first_engage_flag == 0)
	{
		current_shaft_pos = Motor_2.Motor.shaft_angle;
		first_engage_flag ++;
		first_dis_engage_flag = 0;
	}
	
	if(engage_stop_flag == 0)
	{
		  engage_times ++;
		  if(engage_times > 33)
			{
				engage_stop_flag = 1;
				engage_times = 0;
			}
			FDCAN_Motor2.Header.Identifier = 0x200;
			
			FDCAN_Motor2.Data[2] = (uint8_t)((int32_t)(engage_maximum_current) >> 8);
			FDCAN_Motor2.Data[3] = (uint8_t)((int32_t)(engage_maximum_current));		
	}
	
	else
	{
			FDCAN_Motor2.Data[2] = 0;
			FDCAN_Motor2.Data[3] = 0;				
	}	
}

uint8_t last_time_read_pin = 9;
uint8_t this_time_read_pin;

void dis_engage(void)
{	
	if(motor_2006_dead_counter > 10)
		motor_2006_dead_flag = 1;
	
	engage_stop_flag = 0;
	light_door_cmd = 1;		
	if(first_engage_flag == 1)
	{
		first_engage_flag = 0;
	}
	
	if(motor_2006_dead_flag == 0)
	{
		if(first_entry_disengage_flag == 0 && times > 4)
		{			
			if(first_dis_engage_flag == 0 || first_dis_engage_flag == 1)
			{
			 	where_is_trigger = 1;
			 	Pid_SetMotor(&Motor_2.Pid, 0, 0, 0, 22.0, 0, 0);
			 	Pid_SetMotorLimit(&Motor_2.Pid, 0, 0, 0, 0, 0, 8000.0);
			
				Pid_SingleCircle_Calc(&Motor_2.Pid, dis_engage_rotate_speed);
				FDCAN_Motor2.Data[2] = (uint8_t)((int32_t)(Motor_2.Pid.Total_Out) >> 8);
				FDCAN_Motor2.Data[3] = (uint8_t)((int32_t)(Motor_2.Pid.Total_Out));		  		
			}

			if(first_dis_engage_flag >= 2)
			{
				where_is_trigger = 2;
				Pid_SetMotor(&Motor_2.Pid, 0, 0, 0, 9.0, 0, 1.0);
				Pid_SetMotorLimit(&Motor_2.Pid, 0, 0, 0, 0, 0, 7000.0);
				
				Pid_SingleCircle_Calc(&Motor_2.Pid, 0.0);
				FDCAN_Motor2.Data[2] = (uint8_t)((int32_t)(Motor_2.Pid.Total_Out) >> 8);
				FDCAN_Motor2.Data[3] = (uint8_t)((int32_t)(Motor_2.Pid.Total_Out));
    			dis_engage_counter ++;
				if(dis_engage_counter > 600)
				{
					first_entry_disengage_flag = 1;	
					dis_engage_counter = 0;
				}
			}		
  		}
		else
		{	 
			FDCAN_Motor2.Data[2] = 0;
			FDCAN_Motor2.Data[3] = 0;		  				 	 		
		}
	}

	if(motor_2006_dead_flag == 1)
	{
		if(first_entry_disengage_flag == 0 && times > 4)
		{
			if(first_dis_engage_flag == 0 || first_dis_engage_flag == 1)
			{
				FDCAN_Motor2.Header.Identifier = 0x200;

				FDCAN_Motor2.Data[2] = (uint8_t)((int32_t)(lower_dis_engage_rotate_speed) >> 8);
				FDCAN_Motor2.Data[3] = (uint8_t)((int32_t)(lower_dis_engage_rotate_speed));		       
			}

			if(first_dis_engage_flag >= 2)
			{
				FDCAN_Motor2.Header.Identifier = 0x200;

				FDCAN_Motor2.Data[2] = 0;
				FDCAN_Motor2.Data[3] = 0;		       

			}				
		}
	}
}
