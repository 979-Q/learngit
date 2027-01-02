#include "bow.h"
#include "app_dm.h"
#include "app_unitree.h"
#include "remote.h"
#include "miniPC.h"
#include "judge.h"
#include "dri_dj.h"
#include "dwt.h"
#include "tim.h"
#include "cmsis_os2.h"
#include <math.h>

#define DM_FEEDBACK_TIMEOUT_MS 100U
#define BOW_STEP_SPEED 0.02f

float yaw_first_time = 0;
uint8_t flag;
uint8_t start_flag;
uint8_t target_acquired_flag;
float vis_target = 0;
float vis_kp;
uint16_t locked_times = 0;
float yaw_speed = 0;
uint8_t stage = 0;
uint8_t yaw_swing_first_time = 0;
bool first_aimlocked_flag = 0;
float yaw_flag_angle = 0;
uint16_t locked_counter = 0;
uint8_t lost_aimging_flag_first_counter = 0;
float aiming_time_flag_counter = 0;
float waiting_time = 0;
float yaw_aiming_now_time = 0;
uint8_t cant_locked_flag = 0;
float cant_locked_flag_counter = 0;
float yaw_locking_time;
uint8_t times;
uint8_t bow_fullauto_first_time = 0;
uint8_t timer_flag = 0;
uint8_t timer_flag_temp = 0;
uint8_t temp_switch_flag = 0;
uint8_t q = 0;
uint8_t sudden_main_switch_flag = 0;
uint8_t sudden_timer_flag = 0;
uint8_t total_times = 0;
uint16_t times15_bug_counter = 0;
uint32_t safe_counter = 0;
Safety_enum yaw_safety = {SAFE};
bool fire_permission = 0;
uint8_t hatch_closed_times = 1;
bool target_locked_flag = 0;
bool hatch_closed_progFINISHED_flag = 1;
bool down_road_has_already_wait_flag = 0;
uint8_t who_trigger_the_timer;
extern uint8_t aiming_permission;
uint16_t waiting_3507_counter = 0;
uint8_t only_one_time_flag_plus = 0;

float flag_angle = 0.0f;
float shoot_angle = 0.0f;
/* Mark currently used by the bow sequence; sent to miniPC as dart number. */
uint8_t current_mark_number = 1U;
/* miniPC target values: 3=outpost, 4=fixed base, 5=moving base target. */
uint8_t current_mark_target = 3U;
uint8_t switch_times = 1;
float Ctrl_Yaw_Angle = 0.0f;
uint8_t remote = 0;
uint8_t direct = 0;
Safety_enum BOW_SAFETY = SAFE;
Unsafe_enum UNSAFE_Type = TOTAL_SAFE;
float unsafe_flag_angle = 0.0f;
where_is_prog_enum where_is_prog = WYH;

extern bool init_flag;

Bow_Motor_Typedef motor_BOW;

typedef struct
{
    float pos;
    float torque;
    float speed;
    float kp;
    float kd;
} Bow_Command;

static volatile Bow_Command bow_command;
static volatile bool bow_requested;
static uint8_t bow_enabled;
static uint32_t bow_retry_tick;

void Bow_Init(Bow_Motor_Typedef *motor)
{
    if (motor != &motor_BOW) return;
    *motor = (Bow_Motor_Typedef){0};
    bow_enabled = 0;
    bow_retry_tick = HAL_GetTick() - BOW_ENABLE_RETRY_MS;
    Bow_Start();

    if (HAL_FDCAN_GetState(&hfdcan1) == HAL_FDCAN_STATE_READY)
    {
        DM_Motor_Init();
    }
}

void Bow_Start(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    bow_command = (Bow_Command){0};
    bow_requested = true;
    __set_PRIMASK(mask);
}

void Bow_Stop(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    bow_requested = false;
    bow_command = (Bow_Command){0};
    bow_enabled = 0;
    __set_PRIMASK(mask);
}

static HAL_StatusTypeDef SetCommand(Bow_Motor_Typedef *motor, Bow_Command command)
{
    if (motor != &motor_BOW) return HAL_ERROR;
    if (!isfinite(command.pos) || !isfinite(command.speed) || !isfinite(command.torque) ||
        !isfinite(command.kp) || !isfinite(command.kd) ||
        fabsf(command.pos) > DM8009P_P_MAX || fabsf(command.speed) > DM8009P_V_MAX ||
        fabsf(command.torque) > DM8009P_T_MAX || command.kp < 0 || command.kp > 500 ||
        command.kd < 0 || command.kd > 5 ||
        (command.kp > 0 && command.kd < 5.0f / 4095.0f))
    {
        // 非法目标使现有目标归零，避免继续执行之前的运动。
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        bow_command = (Bow_Command){0};
        __set_PRIMASK(mask);
        return HAL_ERROR;
    }

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    bow_command = command;
    motor->Target_angle = command.pos * BOW_GEAR_RATIO;
    motor->Target_w = command.speed * BOW_GEAR_RATIO;
    __set_PRIMASK(mask);
    return HAL_OK;
}

void Bow_SetPos(Bow_Motor_Typedef *motor, float position, float kp, float kd, float speed)
{
    Bow_Command command = {.pos = position / BOW_GEAR_RATIO,
        .speed = speed / BOW_GEAR_RATIO, .kp = kp, .kd = kd};
    (void)SetCommand(motor, command);
}

void Bow_SetW(Bow_Motor_Typedef *motor, float speed, float kd)
{
    Bow_Command command = {.speed = speed / BOW_GEAR_RATIO, .kd = kd};
    (void)SetCommand(motor, command);
}

void Bow_SetT(Bow_Motor_Typedef *motor, float output_torque)
{
    Bow_Command command = {.torque = output_torque};
    (void)SetCommand(motor, command);
}

void Bow_Cmd(Bow_Motor_Typedef *motor)
{
    if (motor != &motor_BOW) return;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    Bow_Command command = bow_command;
    bool requested = bow_requested;
    __set_PRIMASK(mask);

    DM_Motor_RecvTypedef feedback = {0};
    if (DM_Motor_GetFeedback(&DM_Motor_8009P, &feedback))
    {
        motor->motor_recv = (Bow_RecvTypedef){
            .Pos = feedback.pos * BOW_GEAR_RATIO,
            .W = feedback._speed * BOW_GEAR_RATIO,
            .T = feedback.tor, .state = feedback.state,
            .valid = HAL_GetTick() - feedback.last_tick <= DM_FEEDBACK_TIMEOUT_MS
        };
    }
    else motor->motor_recv.valid = 0;

    if (!requested)
    {
        DM_Motor_SetW(&DM_Motor_8009P, 0.0f, 0.0f);
        DM_Motor_Cmd(&DM_Motor_8009P);
        return;
    }

    if (!bow_enabled)
    {
        uint32_t now = HAL_GetTick();
        if (feedback.valid && feedback.state == 1U)
        {
            bow_enabled = 1;
        }
        else if ((uint32_t)(now - bow_retry_tick) >= BOW_ENABLE_RETRY_MS)
        {
            if (feedback.valid && feedback.state >= 2U)
            {
                DM_Motor_ClearError(&DM_Motor_8009P);
            }
            DM_Motor_Enable(&DM_Motor_8009P);
            bow_retry_tick = now;
            return;
        }
        else
        {
            return;
        }
    }

    DM_Motor_SetData(&DM_Motor_8009P,
        command.pos, command.torque, command.speed, command.kp, command.kd);
    DM_Motor_Cmd(&DM_Motor_8009P);
}

void Bow_TaskRun(void *argument)
{
    (void)argument;
    uint32_t wake = osKernelGetTickCount();
    uint32_t period = osKernelGetTickFreq() / 1000U;
    if (period == 0U) period = 1U;
    for (;;)
    {
        Bow_Cmd(&motor_BOW);
        wake += period;
        if (osDelayUntil(wake) != osOK)
        {
            osDelay(period);
            wake = osKernelGetTickCount();
        }
    }
}

const float grab_angle = -8.000f;
const float original_angle = -5.400f;
const float back_safety_angle = -25.000f;
const float front_safety_angle = -4.000f;
const float mark1 = -14.400f;
const float mark2 = -14.400f;
const float mark3 = -14.400f;
const float mark4 = -14.400f;
const float mark_1 = -21.000f;
const float mark_2 = -21.000f;
const float mark_3 = -21.000f;
const float mark_4 = -21.000f;

static uint8_t Dart_TargetCode(void)
{
    /* 0x0105 dart_info bits 6-8: current selected dart target.
       0 means default/unselected or outpost; 1-4 are base targets. */
    return (uint8_t)((P_stgamestatus.dart_remaining_time.dart_remaining_time.dart_info >> 6) & 0x07U);
}

static void Dart_SetTarget(uint8_t target)
{
    current_mark_target = target;
    /* Keep the receive and transmit protocol structures on the same target. */
    Mcu_ReceData.target = target;
}

static float Dart_SelectMarkAngle(uint8_t dart_number)
{
    uint8_t target = Mcu_ReceData.target;

    /* If miniPC has not supplied a target yet, derive one from referee 0x0105. */
    if (target < 3U || target > 5U)
    {
        const uint8_t target_code = Dart_TargetCode();
        if (target_code == 0U)
            target = 3U; /* 前哨 */
        else if (target_code <= 2U)
            target = 4U; /* 基地固定 */
        else
            target = 5U; /* 基地随固 */
        Dart_SetTarget(target);
    }

    if (target == 3U)
    {
        switch (dart_number)
        {
            case 1U: return mark1;
            case 2U: return mark2;
            case 3U: return mark3;
            case 4U: return mark4;
            default: return mark1;
        }
    }

    switch (dart_number)
    {
        case 1U: return mark_1;
        case 2U: return mark_2;
        case 3U: return mark_3;
        case 4U: return mark_4;
        default: return mark_1;
    }
}

static void BOW_CheckSafetyAngle(void)
{
    /* The rear limit is an OR condition: either the measured angle reaches
       the rear threshold or the PE14 limit switch is active. */
    const bool rear_limit_active =
        (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_14) == GPIO_PIN_SET);
    const bool angle_valid = (motor_BOW.motor_recv.valid != 0U);
    const float angle = angle_valid ? motor_BOW.motor_recv.Pos
                                    : motor_BOW.Target_angle;

    if (angle_valid && angle <= front_safety_angle)
    {
        BOW_SAFETY = UNSAFE;
        UNSAFE_Type = UNSAFE_FRONT;
        unsafe_flag_angle = angle;
    }
    else if (rear_limit_active || (angle_valid && angle >= back_safety_angle))
    {
        BOW_SAFETY = UNSAFE;
        UNSAFE_Type = UNSAFE_BACK;
        unsafe_flag_angle = angle;
    }
}

void BOW_FullAuto(void *pvParameters)
{
	uint32_t BOW_FullAuto_lastWakeTime = osKernelGetTickCount();
	/* The first shot is dart/mark 1.  Later shots advance to mark2~mark4. */
	shoot_angle = Dart_SelectMarkAngle(1U);
	current_mark_number = 1U;
	for(;;)
	{				
		 if(init_flag == 0)
			 fire_permission = 0;
		 /* Safety is evaluated from the measured motor angle on every cycle,
		    independently of the current automatic/manual state. */
		 BOW_CheckSafetyAngle();
		 
		 
		/*** H-manual_fullauto mode select   ***/
		switch(P_stRemoteData_Recv.ch8)
		{
			case 353:  // up:MANUAL
			{
				break;
			}
			
			case 1694:
			{
				BOW_SAFETY = UNSAFE;
				UNSAFE_Type = UNSAFE_MANUAL;
				break;
			}
		}
		/*** E-manual_fullauto mode select   ***/
			
		
		
		/***   H-bow_unitree_motor init	 ***/
		if(motor_BOW.motor_recv.Pos == 0.0f && bow_fullauto_first_time == 0)
		{ 
			Bow_SetW(&motor_BOW, 0, 0.0f); 
      Bow_Cmd(&motor_BOW);    	
		}
		
		else
		{
			if(bow_fullauto_first_time == 0)
			{
				motor_BOW.Target_angle = motor_BOW.motor_recv.Pos;
				flag_angle = motor_BOW.motor_recv.Pos;
				bow_fullauto_first_time ++;
				start_flag ++;
//				times ++;
				if(timer_flag == 0)
				{
					clock_on(1);
					timer_flag ++;
				}
			}			
	 /***   E-bow_unitree_motor init	  ***/
			
					
			
			switch(BOW_SAFETY)
			{
				
			 /***    H-safe condition prog     ***/
			 case SAFE:
			 {
			 /***   H-fullauto (main function)   ***/
				if(bow_fullauto_first_time != 0 && fire_permission == 1 && target_locked_flag == 1 && hatch_closed_progFINISHED_flag == 1)
				{
					if(sudden_main_switch_flag == 1)
					{
						times = switch_times;
						sudden_main_switch_flag = 0;
						timer_flag = 0;
					}
					where_is_prog = MAIN_PROG; 
					hatch_closed_times = 1;
					switch(times)
					{
						case 1:
						{     
							times ++;
							break;
						}
						
						case 2:
						{
							times ++;
							break;
						}
						
						case 3:
						{
							
							motor_BOW.Target_angle += BOW_STEP_SPEED;
							
							/*** safety check ***/
			BOW_CheckSafetyAngle();
							/***************************/
							
							break;
						}
						
						case 4: //  first bullet till the end and shoot
						{
							if(motor_BOW.Target_angle < (flag_angle + Dart_SelectMarkAngle(1U)))
							{
								motor_BOW.Target_angle += BOW_STEP_SPEED;
							}
							else
							{
								motor_BOW.Target_angle = flag_angle + Dart_SelectMarkAngle(1U);
							}
							if(fabsf(motor_BOW.motor_recv.W) < 0.05f)
							{							
								
								if(timer_flag == 0)
								{
									timer_flag ++;
									clock_on(1);               								
								}								              				
							}
							break;
						}
						
						case 5:
						{
							engage();
							if(timer_flag_temp == 0)
							{
								clock_on(1);  
								timer_flag_temp ++;
							}
							break;
					
						}
						
						case 6:
						{
							dis_engage();
							times ++;
							timer_flag = 0;
							break;
						}
						
						/***   H-yaw angle adjust  ***/
						case 7:    
						{
						  dis_engage();
							times ++;
							break;
						}
						/***   E-yaw angle adjust  ***/
						
						case 8:      /* 2-grab */
						{
							
							dis_engage();
							timer_flag = 0;
							motor_BOW.Target_angle -= BOW_STEP_SPEED;
														
							break;
						}
						
						case 9:     
						{							
							safe_counter = 0;
							dis_engage();
							if(motor_BOW.Target_angle > (grab_angle))
							{
								motor_BOW.Target_angle -= BOW_STEP_SPEED;
							}							
							else
							{
								motor_BOW.Target_angle = grab_angle;
							}
							
							if(fabsf(motor_BOW.motor_recv.Pos - (grab_angle)) < 0.55f)
							{							
								times ++;
							}
							break;						
						}
						
						case 10:
						{
							dis_engage();
							motor_BOW.Target_angle += BOW_STEP_SPEED;
							
							/*** safety check ***/
			BOW_CheckSafetyAngle();
							/***************************/
							
							break;
						}
						
						case 11:
						{
							dis_engage();
							if(motor_BOW.Target_angle < front_safety_angle)
							{
								motor_BOW.Target_angle += BOW_STEP_SPEED;
							}
							else
							{
								motor_BOW.Target_angle = front_safety_angle;
							}
							if(fabsf(motor_BOW.motor_recv.W) < 0.02f)
							{
								if(timer_flag == 0)
								{
									down_road_has_already_wait_flag = 1;
									timer_flag ++;
									clock_on(1);
									flag ++;
								}
							}
							break;						
						}
						
						case 12:
						{
							down_road_has_already_wait_flag = 0;
							dis_engage();
							timer_flag = 0;
							motor_BOW.Target_angle -= BOW_STEP_SPEED;	
              waiting_3507_counter ++;
							if(waiting_3507_counter > 1900 && only_one_time_flag_plus == 0)
							{
								only_one_time_flag_plus = 1;
								flag ++;
							}
							break;
						}
						
						case 13:        //still forward
						{
							waiting_3507_counter = 0;
							only_one_time_flag_plus = 0;
							if(timer_flag == 0)
							{
								locked_counter = 0;
								target_locked_flag = 0;
								timer_flag ++;
							}
							
							if(q == 0)
							{
								q ++;
							}
							
							if(motor_BOW.Target_angle > (grab_angle))
							{
								motor_BOW.Target_angle -= BOW_STEP_SPEED;
							}
							else
							{
								motor_BOW.Target_angle = grab_angle;
							}
							
							if(fabsf(motor_BOW.motor_recv.Pos - (grab_angle)) < 0.55f)
							{
								times ++;
							}
							break;						
						}
						
						case 14:
						{	
							timer_flag = 0;
							
							motor_BOW.Target_angle += BOW_STEP_SPEED;
							timer_flag = 0;
							/*** safety check ***/
			BOW_CheckSafetyAngle();
							/***************************/
							
							break;
						}
						
						case 15:
						{													
							/* case 15 uses the selected mark angle (mark2/3/4). */
							current_mark_number = (total_times == 0U) ? 2U :
							                      (total_times == 1U) ? 3U : 4U;
							shoot_angle = Dart_SelectMarkAngle(current_mark_number);
							if(motor_BOW.Target_angle < (flag_angle + shoot_angle))
							{
								motor_BOW.Target_angle += BOW_STEP_SPEED;
							}
							else
							{
								motor_BOW.Target_angle = flag_angle + shoot_angle;
							}
							if(fabsf(motor_BOW.motor_recv.W) < 0.05f)
							{
								if(timer_flag == 0)
								{								
									clock_on(1);
									timer_flag ++;														
								}							
								
							}
							break;						
						}
						
						case 16:
						{
							engage();
							if(timer_flag == 0)
							{
							 clock_on(1);
							 timer_flag ++;
							}
							break;
						}
						
						case 17:
						{
							
							q = 0;
							timer_flag = 0;
							total_times ++;
							if(total_times <= 2)
							{
								times = 7;
								if(total_times == 1)
								{
									current_mark_number = 3U;
									shoot_angle = Dart_SelectMarkAngle(current_mark_number);
								}
								if(total_times == 2)
								{
									current_mark_number = 4U;
									shoot_angle = Dart_SelectMarkAngle(current_mark_number);
								}
							}
							
							else
							{							
								times = 50;
							}
							break; 
						}
					}				
					Bow_SetPos(&motor_BOW, motor_BOW.Target_angle, 0.08f, 1.5f, 0);
					Bow_Cmd(&motor_BOW);
				}
			 /***  E-fullauto (main function)   ***/			

				
			 /***  H-sudden stop function  ***/
				if(((bow_fullauto_first_time != 0 && fire_permission == 0) || hatch_closed_progFINISHED_flag == 0) && aiming_permission == 0)
				{
					target_locked_flag = 0;
					if(sudden_main_switch_flag == 0)
					{
						sudden_main_switch_flag = 1;
						timer_flag = 0;
					}
					
					where_is_prog = SUDDEN_PROG; 
					switch(times)
					{
						case 1:
						case 2:
						case 3:  //while first dart going down
						{
							Bow_SetPos(&motor_BOW, motor_BOW.Target_angle, 0.08f, 1.5f, 0);
							hatch_closed_progFINISHED_flag = 1;
							break;
						}
						
						case 4:  //while first dart has not shot yet still moving
						{
							switch_times = 3;
							switch(hatch_closed_times)
							{
								case 1:
								{
									motor_BOW.Target_angle += BOW_STEP_SPEED;									
									times15_bug_counter ++;
									if(times15_bug_counter > 300)
										hatch_closed_times ++;
									break;
									
								}
								case 2:
								{							
                  									
									motor_BOW.Target_angle -= BOW_STEP_SPEED;
									times15_bug_counter = 0;												
									break;										
								}
								
								case 3:
								{
									if(motor_BOW.Target_angle > grab_angle)
									{
										motor_BOW.Target_angle -= BOW_STEP_SPEED;
									}							
									else
									{
										motor_BOW.Target_angle = grab_angle;
									}
									
									if(fabsf(motor_BOW.motor_recv.Pos - (grab_angle)) < 0.45f)
									{							
										hatch_closed_times ++;
									}
									break;											
								}
								
								case 4:
								{
									break;										
								}									
							}
							if(hatch_closed_times != 4)
								hatch_closed_progFINISHED_flag = 0;
							else
								hatch_closed_progFINISHED_flag = 1;
							
							break;
						}
						
						case 5:  //first dart about to and going to shoot 
						case 6:
						case 7:
						{
							switch_times = 14;
							switch(hatch_closed_times)
							{								
								case 1:
								{
									engage();
									if(sudden_timer_flag == 0)
									{									
										clock_on(0);  
										sudden_timer_flag ++;
									}
									break;													
								}
								
								case 2:
								{
									dis_engage();
									hatch_closed_times ++;
									sudden_timer_flag = 0;
									break;													
								}
								
								case 3:
								{
									dis_engage();
																						
									motor_BOW.Target_angle -= BOW_STEP_SPEED;
																		
									break;													
								}
								
								case 4:
								{
									dis_engage();
									if(motor_BOW.Target_angle > (grab_angle))
									{
										motor_BOW.Target_angle -= BOW_STEP_SPEED;
									}							
									else
									{
										motor_BOW.Target_angle = grab_angle;
									}
									
								if(fabsf(motor_BOW.motor_recv.Pos - (grab_angle)) < 0.55f)
									{							
										hatch_closed_times ++;
									}
									break;																			
								}
								
								case 5:
								{
									dis_engage();
									motor_BOW.Target_angle += BOW_STEP_SPEED;
									
									/*** safety check ***/
									BOW_CheckSafetyAngle();
									/***************************/
									
									break;													
								}
								
								case 6:
								{
									dis_engage();
									if(motor_BOW.Target_angle < front_safety_angle)
									{
										motor_BOW.Target_angle += BOW_STEP_SPEED;
									}
									else
									{
										motor_BOW.Target_angle = front_safety_angle;
									}
								if(fabsf(motor_BOW.motor_recv.W) < 0.02f)
									{
										if((timer_flag == 0 && down_road_has_already_wait_flag == 0) || (fire_permission == 1 && timer_flag == 0))
										{
											timer_flag ++;
											clock_on(0);
											if(flag != 1 && flag != 3 && flag != 5)
											 flag ++;
										}
										if(down_road_has_already_wait_flag == 1)
										{
											who_trigger_the_timer = 0;
										}
										
									}
									break;																			
								}
								
								case 7:
								{
									dis_engage();
									sudden_timer_flag = 0;
									motor_BOW.Target_angle -= BOW_STEP_SPEED;
																		
									break;												
								}
								
								case 8:
								{
									if(q == 0)
									{
										flag ++;
										q ++;
									}
									
									if(motor_BOW.Target_angle > (grab_angle))
									{
										motor_BOW.Target_angle -= BOW_STEP_SPEED;
									}
									else
									{
										motor_BOW.Target_angle = grab_angle;
									}
									
								if(fabsf(motor_BOW.motor_recv.Pos - (grab_angle)) < 0.55f)
									{
										hatch_closed_times ++;
									}
									
									break;																			
								}
								
								case 9:
								{
									break;
								}
							}
							if(hatch_closed_times != 9)
								hatch_closed_progFINISHED_flag = 0;
							else
								hatch_closed_progFINISHED_flag = 1;
							break;
						}
												
						case 8:   // second dart going up
						{
							if(hatch_closed_times == 7)
							{
								hatch_closed_progFINISHED_flag = 1;
							}
							else
							{
								hatch_closed_progFINISHED_flag = 0;
							}
							switch_times = 14;
							switch(hatch_closed_times)
							{								
								case 1:
								{
									dis_engage();
									
									timer_flag = 0;
									motor_BOW.Target_angle -= BOW_STEP_SPEED;
									
									break;													
								}
								
								case 2:
								{
									dis_engage();
									if(motor_BOW.Target_angle > (grab_angle))
									{
										motor_BOW.Target_angle -= BOW_STEP_SPEED;
									}							
									else
									{
										motor_BOW.Target_angle = grab_angle;
									}
									
								if(fabsf(motor_BOW.motor_recv.Pos - (grab_angle)) < 0.55f)
									{							
										hatch_closed_times ++;
									}
									break;																			
								}
								
								case 3:
								{
									dis_engage();
									motor_BOW.Target_angle += BOW_STEP_SPEED;
									
									/*** safety check ***/
								BOW_CheckSafetyAngle();
									/***************************/
									
									break;													
								}
								
								case 4:
								{
									dis_engage();
									if(motor_BOW.Target_angle < front_safety_angle)
									{
										motor_BOW.Target_angle += BOW_STEP_SPEED;
									}
									else
									{
										motor_BOW.Target_angle = front_safety_angle;
									}
								if(fabsf(motor_BOW.motor_recv.W) < 0.02f)
									{
										if((timer_flag == 0 && down_road_has_already_wait_flag == 0) || (fire_permission == 1 && timer_flag == 0))
										{
											timer_flag ++;
											clock_on(0);
											if(flag != 1 && flag != 3 && flag != 5)
											 flag ++;
										}
										if(down_road_has_already_wait_flag == 1)
										{
											who_trigger_the_timer = 0;
										}
										
									}
									break;																			
								}
								
								case 5:
								{
									dis_engage();
									timer_flag = 0;
									motor_BOW.Target_angle -= BOW_STEP_SPEED;
																		
									break;													
								}
								
								case 6:
								{
									if(q == 0)
									{
										flag ++;
										q ++;
									}
									
									if(motor_BOW.Target_angle > (grab_angle))
									{
										motor_BOW.Target_angle -= BOW_STEP_SPEED;
									}
									else
									{
										motor_BOW.Target_angle = grab_angle;
									}
									
									if(fabsf(motor_BOW.motor_recv.Pos - (grab_angle)) < 0.55f)
									{
										hatch_closed_times ++;
									}
									
									break;																			
								}
								
								case 7:
								{
									break;
								}
										
							}								
						 break;
						}
						
						case 9:   // second dart grabbing
						{
							switch_times = 14;
							switch(hatch_closed_times)
							{									
								case 1:
								{
									dis_engage();
									if(motor_BOW.Target_angle > (grab_angle))
									{
										motor_BOW.Target_angle -= BOW_STEP_SPEED;
									}							
									else
									{
										motor_BOW.Target_angle = grab_angle;
									}
									
									if(fabsf(motor_BOW.motor_recv.Pos - (grab_angle)) < 0.55f)
									{							
										hatch_closed_times ++;
									}
									break;																			
								}
								
								case 2:
								{
									dis_engage();
									motor_BOW.Target_angle += BOW_STEP_SPEED;
									
									/*** safety check ***/
							BOW_CheckSafetyAngle();
									/***************************/
									
									break;													
								}
								
								case 3:
								{
									dis_engage();
									if(motor_BOW.Target_angle < front_safety_angle)
									{
										motor_BOW.Target_angle += BOW_STEP_SPEED;
									}
									else
									{
										motor_BOW.Target_angle = front_safety_angle;
									}
									if(fabsf(motor_BOW.motor_recv.W) < 0.02f)
									{
										if((timer_flag == 0 && down_road_has_already_wait_flag == 0) || (fire_permission == 1 && timer_flag == 0))
										{
											timer_flag ++;
											clock_on(0);
											if(flag != 1 && flag != 3 && flag != 5)
											 flag ++;
										}
										if(down_road_has_already_wait_flag == 1)
										{
											who_trigger_the_timer = 0;
										}
										
									}
									break;																			
								}
								
								case 4:
								{
									dis_engage();
									timer_flag = 0;
									motor_BOW.Target_angle -= BOW_STEP_SPEED;
																		
									break;													
								}
								
								case 5:
								{
									if(q == 0)
									{
										flag ++;
										q ++;
									}
									
									if(motor_BOW.Target_angle > (grab_angle))
									{
										motor_BOW.Target_angle -= BOW_STEP_SPEED;
									}
									else
									{
										motor_BOW.Target_angle = grab_angle;
									}
									
									if(fabsf(motor_BOW.motor_recv.Pos - (grab_angle)) < 0.55f)
									{
										hatch_closed_times ++;
									}
									
									break;																			
								}
								case 6:
								{
									break;
								}
							}
							if(hatch_closed_times != 6)
								hatch_closed_progFINISHED_flag = 0;
							else 
								hatch_closed_progFINISHED_flag = 1;
							break;										
						}
					
						case 10:  // second dart going down for reloading
						{
							switch_times = 14;
							switch(hatch_closed_times)
							{																		
								case 1:
								{
									dis_engage();
									motor_BOW.Target_angle += BOW_STEP_SPEED;
									
									/*** safety check ***/
							BOW_CheckSafetyAngle();
									/***************************/
									
									break;													
								}
								
								case 2:
								{
									dis_engage();
									if(motor_BOW.Target_angle < front_safety_angle)
									{
										motor_BOW.Target_angle += BOW_STEP_SPEED;
									}
									else
									{
										motor_BOW.Target_angle = front_safety_angle;
									}
									if(fabsf(motor_BOW.motor_recv.W) < 0.02f)
									{
										if((timer_flag == 0 && down_road_has_already_wait_flag == 0) || (fire_permission == 1 && timer_flag == 0))
										{
											timer_flag ++;
											clock_on(0);
											if(flag != 1 && flag != 3 && flag != 5)
											 flag ++;
										}
										if(down_road_has_already_wait_flag == 1)
										{
											who_trigger_the_timer = 0;
										}
										
									}
									break;																			
								}
								
								case 3:
								{
									dis_engage();
									timer_flag = 0;
									motor_BOW.Target_angle -= BOW_STEP_SPEED;
									
									
									break;													
								}
								
								case 4:
								{
									if(q == 0)
									{
										flag ++;
										q ++;
									}
									
									if(motor_BOW.Target_angle > (grab_angle))
									{
										motor_BOW.Target_angle -= BOW_STEP_SPEED;
									}
									else
									{
										motor_BOW.Target_angle = grab_angle;
									}
									
									if(fabsf(motor_BOW.motor_recv.Pos - (grab_angle)) < 0.55f)
									{
										hatch_closed_times ++;
									}
									
									break;																			
								}
								
								case 5:
								{
									break;
								}
							}
							if(hatch_closed_times != 5)
								hatch_closed_progFINISHED_flag = 0;
							else
								hatch_closed_progFINISHED_flag = 1;								
						 break;																				
						}
					
					
						case 11:  // second dart going down for reloading
						{
							switch_times = 14;
							switch(hatch_closed_times)
							{																											
								case 1:
								{
									dis_engage();
									if(motor_BOW.Target_angle < front_safety_angle)
									{
										motor_BOW.Target_angle += BOW_STEP_SPEED;
									}
									else
									{
										motor_BOW.Target_angle = front_safety_angle;
									}
									if(fabsf(motor_BOW.motor_recv.W) < 0.02f)
									{
										if((timer_flag == 0 && down_road_has_already_wait_flag == 0) || (fire_permission == 1 && timer_flag == 0))
										{
											timer_flag ++;
											clock_on(0);
											if(flag != 1 && flag != 3 && flag != 5)
											 flag ++;
										}
										if(down_road_has_already_wait_flag == 1)
										{
											who_trigger_the_timer = 0;
										}
										
									}
									break;																			
								}
								
								case 2:
								{
									dis_engage();
									timer_flag = 0;
									motor_BOW.Target_angle -= BOW_STEP_SPEED;
									
									
									break;													
								}
								
								case 3:
								{
									down_road_has_already_wait_flag = 0;
									if(q == 0)
									{
										flag ++;
										q ++;
									}
									
									if(motor_BOW.Target_angle > (grab_angle))
									{
										motor_BOW.Target_angle -= BOW_STEP_SPEED;
									}
									else
									{
										motor_BOW.Target_angle = grab_angle;
									}
									
									if(fabsf(motor_BOW.motor_recv.Pos - (grab_angle)) < 0.55f)
									{
										hatch_closed_times ++;
									}
									
									break;																			
								}
								
								case 4:
								{
									break;
								}
							}
							if(hatch_closed_times != 4)
								hatch_closed_progFINISHED_flag = 0;
							else
								hatch_closed_progFINISHED_flag = 1;								
						 break;																	
						}	
						
						case 12:  // second dart going up for relocating
						{							
							switch_times = 14;
							switch(hatch_closed_times)
							{																											
								case 1:
								{
									dis_engage();
									timer_flag = 0;
									motor_BOW.Target_angle -= BOW_STEP_SPEED;																	
									break;													
								}
								
								case 2:
								{
									if(q == 0)
									{
										if(only_one_time_flag_plus == 0)
										 flag ++;
										q ++;
									}
									
									if(motor_BOW.Target_angle > (grab_angle))
									{
										motor_BOW.Target_angle -= BOW_STEP_SPEED;
									}
									else
									{
										motor_BOW.Target_angle = grab_angle;
									}
									
									if(fabsf(motor_BOW.motor_recv.Pos - (grab_angle)) < 0.55f)
									{
										hatch_closed_times ++;
									}
									
									break;																			
								}
								
								case 3:
								{
									waiting_3507_counter = 0;
							    only_one_time_flag_plus = 0;
									break;
								}
							}
							if(hatch_closed_times != 3)
								hatch_closed_progFINISHED_flag = 0;
							else
								hatch_closed_progFINISHED_flag = 1;								
						 break;																									
						}
						case 13:  // passed the light door ready for down
						{
							waiting_3507_counter = 0;
							only_one_time_flag_plus = 0;
							
							switch_times = 14;
							switch(hatch_closed_times)
							{																																			
								case 1:
								{
									if(q == 0)
									{
										q ++;
									}
									
									if(motor_BOW.Target_angle > (grab_angle))
									{
										motor_BOW.Target_angle -= BOW_STEP_SPEED;
									}
									else
									{
										motor_BOW.Target_angle = grab_angle;
									}
									
									if(fabsf(motor_BOW.motor_recv.Pos - (grab_angle)) < 0.55f)
									{
										hatch_closed_times ++;
									}
									
									break;																			
								}
								
								case 2:
								{
									break;
								}
							}
							if(hatch_closed_times != 2)
								hatch_closed_progFINISHED_flag = 0;
							else
								hatch_closed_progFINISHED_flag = 1;								
						 break;																																
						}
			
					
					
						case 14:  // while second dart going down
						{
						Bow_SetPos(&motor_BOW, motor_BOW.Target_angle, 0.08f, 1.5f, 0);
							hatch_closed_progFINISHED_flag = 1;
							break;							
						}
			
					
					  case 15:  // while second dart has not shot yet still moving
						{
							switch_times = 14;
							switch(hatch_closed_times)
							{
								case 1:
								{
									motor_BOW.Target_angle += BOW_STEP_SPEED;
									times15_bug_counter ++;
									if(times15_bug_counter > 300)
										hatch_closed_times ++;
                  break;
									
								}
								case 2:
								{							
                  times15_bug_counter = 0;									
									motor_BOW.Target_angle -= BOW_STEP_SPEED;																
									break;										
								}
								case 3:
								{
									if(motor_BOW.Target_angle > (grab_angle))
									{
										motor_BOW.Target_angle -= BOW_STEP_SPEED;
									}							
									else
									{
										motor_BOW.Target_angle = grab_angle;
									}
									
									if(fabsf(motor_BOW.motor_recv.Pos - (grab_angle)) < 0.55f)
									{							
										hatch_closed_times ++;
									}
									break;											
							 }
								case 4:
								{
									break;							
								}

							}
							if(hatch_closed_times != 4)
								hatch_closed_progFINISHED_flag = 0;
							else
								hatch_closed_progFINISHED_flag = 1;															
							break;
						}
						case 16:	// shoot 					
						case 17:  // sum & reloading
						{
						  switch(hatch_closed_times)
							{
								case 1:
								{
									engage();
									if(sudden_timer_flag == 0)
									{
									 clock_on(0);
									 sudden_timer_flag ++;
									}
									break;													
								}
								
								case 2:
								{
									dis_engage();
									hatch_closed_times ++;
									sudden_timer_flag = 0;
									break;													
								}
								
								case 3:
								{
									
									q = 0;
									timer_flag = 0;
									sudden_timer_flag = 0;
									total_times ++;
									if(total_times <= 2)
									{
										switch_times = 14;
										if(total_times == 1)
									{
										current_mark_number = 3U;
										shoot_angle = Dart_SelectMarkAngle(current_mark_number);
									}
										if(total_times == 2)
									{
										current_mark_number = 4U;
										shoot_angle = Dart_SelectMarkAngle(current_mark_number);
									}
									}
									
									else
										times = 50;
									hatch_closed_times ++;
					       break;
								}

                case 4:
								{
									break;
								}
 							}
							
							if(hatch_closed_times >= 4 && times != 50)
							{
								switch(hatch_closed_times)
								{
									case 4:
									{
										dis_engage();
										hatch_closed_times ++;
										timer_flag = 0;
										break;													
									}
									
									case 5:
									{
										dis_engage();
																							
										motor_BOW.Target_angle -= BOW_STEP_SPEED;
										
										
										break;													
									}
									
									case 6:
									{
										dis_engage();
										if(motor_BOW.Target_angle > (grab_angle))
										{
											motor_BOW.Target_angle -= BOW_STEP_SPEED;
										}							
										else
										{
											motor_BOW.Target_angle = grab_angle;
										}
										
										if(fabsf(motor_BOW.motor_recv.Pos - (grab_angle)) < 0.55f)
										{							
											hatch_closed_times ++;
										}
										break;																			
									}
									
									case 7:
									{
										dis_engage();
										motor_BOW.Target_angle += BOW_STEP_SPEED;
										
										/*** safety check ***/
										BOW_CheckSafetyAngle();
										/***************************/
										
										break;													
									}
									
									case 8:
									{
										dis_engage();
										if(motor_BOW.Target_angle < front_safety_angle)
										{
											motor_BOW.Target_angle += BOW_STEP_SPEED;
										}
										else
										{
											motor_BOW.Target_angle = front_safety_angle;
										}
										if(fabsf(motor_BOW.motor_recv.W) < 0.02f)
										{
											if((timer_flag == 0 && down_road_has_already_wait_flag == 0) || (fire_permission == 1 && timer_flag == 0))
											{
												timer_flag ++;
												clock_on(0);
												if(flag != 1 && flag != 3 && flag != 5)
												 flag ++;
											}
											if(down_road_has_already_wait_flag == 1)
											{
												who_trigger_the_timer = 0;
											}
											
										}
										break;																			
									}
										
									case 9:
									{
										dis_engage();
										timer_flag = 0;
										motor_BOW.Target_angle -= BOW_STEP_SPEED;
										
										
										break;												
									}
									
									case 10:
									{
										if(q == 0)
										{
											flag ++;
											q ++;
										}
										
										if(motor_BOW.Target_angle > (grab_angle))
										{
											motor_BOW.Target_angle -= BOW_STEP_SPEED;
										}
										else
										{
											motor_BOW.Target_angle = grab_angle;
										}
										
									if(fabsf(motor_BOW.motor_recv.Pos - (grab_angle)) < 0.55f)
										{
											hatch_closed_times ++;
										}
										
										break;																			
									}
									
									case 11:
									{
										break;
									}
								}
							
						  }
						if(hatch_closed_times != 11)
              hatch_closed_progFINISHED_flag = 0;
           	else
              hatch_closed_progFINISHED_flag = 1;	
           
            if(times == 50)
            {
				     FDCAN_Motor2.Data[2] = 0;
			       FDCAN_Motor2.Data[3] = 0;										
						}							
					  break;
					}
				}
					 Bow_SetPos(&motor_BOW, motor_BOW.Target_angle, 0.08f, 1.5f, 0);
			 	   Bow_Cmd(&motor_BOW);
		   }
			 /***  E-sudden stop function  ***/			 
			 
			 
			 /***  H-yaw aiming prog   ***/
			 
				if((fire_permission == 1 && target_locked_flag == 0 && hatch_closed_progFINISHED_flag == 1) || aiming_permission == 1)
				{			
					dis_engage();							
					
					if(Mcu_ReceData.status == 0)
						target_acquired_flag = 0;
					else
						target_acquired_flag = 1;
				
					if(first_aimlocked_flag == 0)
					{						
							
						if(yaw.motor_recv.Pos == 0.0f && yaw_swing_first_time == 0)
						{ 
							Unitree_Motor_SetW(&yaw, 0, 0.0f);    
							Unitree_Motor_Cmd(&yaw);						
						}
						
						else
						{
							if(yaw_swing_first_time == 0)
							{
								yaw.Target_angle = yaw.motor_recv.Pos;			
								yaw_swing_first_time ++;																			
							}
							
							else
							{								
								
								/*************/
								if(lost_aimging_flag_first_counter == 0 && target_acquired_flag == 0)
								{
									lost_aimging_flag_first_counter ++;
									aiming_time_flag_counter = DWT_GetTimeline_s();	
									if(aiming_permission == 1)
										waiting_time = 7.f;
									else
										waiting_time = 2.f;
								}
								
								
								if(target_acquired_flag == 0)
								{
									yaw_aiming_now_time = DWT_GetTimeline_s();	
								}
														
								
								if(fabsf(yaw_aiming_now_time - aiming_time_flag_counter) > waiting_time && target_acquired_flag == 0)
								{
									target_locked_flag = 1;
									lost_aimging_flag_first_counter = 0;
									cant_locked_flag = 0;
								}
								/*************/						
								
								if(cant_locked_flag == 0 && target_acquired_flag == 1 && target_locked_flag == 0)
								{
									cant_locked_flag ++;
									cant_locked_flag_counter = DWT_GetTimeline_s();	
								}
								
								if(target_acquired_flag == 1 && target_locked_flag == 0)
								{
									yaw_locking_time = DWT_GetTimeline_s();	
								}
								
								if(fabsf(cant_locked_flag_counter - yaw_locking_time) > 6.5f && target_acquired_flag == 1 && target_locked_flag == 0)
								{
									target_locked_flag = 1;
									cant_locked_flag = 0;
									lost_aimging_flag_first_counter = 0;
								}
								/*************/														
										
								
								
								if(target_acquired_flag == 0)
								{			
									where_is_prog = YAW_SWING_PROG;                
									
									if(yaw.Target_angle < yaw_left_limit || yaw.Target_angle > yaw_right_limit)
									{
										if(yaw.Target_angle < yaw_left_limit)yaw.Target_angle += yaw_swing_speed;
										if(yaw.Target_angle > yaw_right_limit)yaw.Target_angle -= yaw_swing_speed;									
									}
									
									else
									{									
										if(yaw.Target_angle < yaw_pre_angle)yaw.Target_angle += yaw_swing_speed;
										if(yaw.Target_angle > yaw_pre_angle)yaw.Target_angle -= yaw_swing_speed;									
									}
									
								 Unitree_Motor_SetPos(&yaw, yaw.Target_angle, 6.3f, 10.5f, 0.0f);
								 Unitree_Motor_Cmd(&yaw);																			
								}
	
								
							 else if(target_acquired_flag == 1 && target_locked_flag == 0)
							 {
								where_is_prog = YAW_AIMING_PROG;
								if(fabsf(Mcu_ReceData.yaw_error) > 100.f)
								{
									vis_kp = 3.904f;
									stage = 1;
								}
								
								else if(fabsf(Mcu_ReceData.yaw_error) > 40.f)
								{
									vis_kp = 3.904f;
									stage = 2;
								}
								
								else if(fabsf(Mcu_ReceData.yaw_error) > 20.f)
								{
									vis_kp = 3.9448f;
									stage = 3;
								}
								
								else if(fabsf(Mcu_ReceData.yaw_error) > 7.7f && fabsf(Mcu_ReceData.yaw_error) < 20.f)
								{
									vis_kp = 5.735155f;
									stage = 4;
								}
								
								else if(fabsf(Mcu_ReceData.yaw_error) < 7.7f && fabsf(Mcu_ReceData.yaw_error) > 0.0f)
								{
									vis_kp = 6.278055f;
									stage = 5;
									
								}
								switch(stage)
								{
									case 1:
									{
									yaw_speed = 0.000475f;
										break;
									}
									case 2:
									{
										yaw_speed = 0.0001775f;
										break;
									}
									case 3:
									{
										yaw_speed = 0.0001175f;
										break;
									}
									case 4:
									{
										yaw_speed = 0.0000995f;
										break;
									}
									case 5:
									{
										yaw_speed = 0.00008600f;
										break;
									}
								}
								
									vis_target = yaw.motor_recv.Pos - (Mcu_ReceData.yaw_error + 0.0f) * vis_kp;
									
									if(vis_target < yaw_left_limit)
										vis_target = yaw_left_limit;
									if(vis_target > yaw_right_limit)
										vis_target = yaw_right_limit;				
									
									if(vis_target < yaw.Target_angle)
										yaw.Target_angle -= yaw_speed;
									if(vis_target > yaw.Target_angle)
										yaw.Target_angle += yaw_speed;
									
									if(yaw.Target_angle < yaw_left_limit)yaw.Target_angle += yaw_swing_speed;
									if(yaw.Target_angle > yaw_right_limit)yaw.Target_angle -= yaw_swing_speed;
									
									Unitree_Motor_SetPos(&yaw, yaw.Target_angle, 6.3f, 10.5f, 0.0f);
									Unitree_Motor_Cmd(&yaw);								
								}
								
							if(fabsf(Mcu_ReceData.yaw_error) < locked_area && Mcu_ReceData.yaw_error != 0.0f)
							{
								locked_times ++;
									target_locked_flag = 1;
									yaw_flag_angle = yaw.motor_recv.Pos;
									locked_times = 0;
									
									lost_aimging_flag_first_counter = 0;
									cant_locked_flag = 0;
							}
						}	
					 }						
				 }
						
					if(first_aimlocked_flag == 1)
					{
						dis_engage();
						where_is_prog = YAW_AIMING_PROG;
						Ctrl_Yaw_Angle = yaw_flag_angle;
						
						if(Ctrl_Yaw_Angle <= yaw_left_limit)Ctrl_Yaw_Angle = yaw_left_limit;
						else if(Ctrl_Yaw_Angle >= yaw_right_limit)Ctrl_Yaw_Angle = yaw_right_limit;
						
						if(Ctrl_Yaw_Angle > yaw.motor_recv.Pos && yaw.motor_recv.Pos != 0)
						{
								yaw.Target_angle += 0.0004f;
							if(yaw.Target_angle >= Ctrl_Yaw_Angle)yaw.Target_angle = Ctrl_Yaw_Angle;
						}
						
						if(Ctrl_Yaw_Angle < yaw.motor_recv.Pos && yaw.motor_recv.Pos != 0)
						{
								yaw.Target_angle -= 0.0004f;
							if(yaw.Target_angle <= Ctrl_Yaw_Angle)yaw.Target_angle = Ctrl_Yaw_Angle;
						}
						
						if(yaw.Target_angle <= yaw_left_limit && yaw.motor_recv.Pos != 0)yaw.Target_angle = yaw_left_limit;
						if(yaw.Target_angle >= yaw_right_limit && yaw.motor_recv.Pos != 0)yaw.Target_angle = yaw_right_limit;
						
						
						if((yaw.motor_recv.Pos == 0.0f && yaw_first_time == 0) || init_flag == 0)
						{ 
							Unitree_Motor_SetW(&yaw, 0, 0.0f);     	
						}
						
						else
						{
							if(yaw_first_time == 0)
							{
								yaw.Target_angle = yaw.motor_recv.Pos;						
								yaw_first_time ++;
							}
							
							else
							{         					
								Unitree_Motor_SetPos(&yaw, yaw.Target_angle, 6.4f, 10.5f, 0.0f);							
							}
						}					
							Unitree_Motor_Cmd(&yaw);	
						
									if(fabsf(yaw.motor_recv.W) < 0.05f && fabsf(yaw.motor_recv.Pos - Ctrl_Yaw_Angle) < 0.0001f)
							{
								locked_counter ++;
								if(locked_counter > 3000)
								{
									target_locked_flag = 1;
								  locked_counter = 0;
								}
								
							}
							
					}
				}		 
			 /***  E-yaw aiming prog   ***/ 					 
		     break;
		    }/***    E-safe condition prog     ***/	
			 
			 case UNSAFE:
			 {
				where_is_prog = UNSAFE_PROG; 
					FDCAN_Motor2.Data[2] = 0;
					FDCAN_Motor2.Data[3] = 0;
					switch(UNSAFE_Type)
					{
								
					case UNSAFE_BACK:
   				{		
				    FDCAN_Motor2.Data[2] = 0;
			      FDCAN_Motor2.Data[3] = 0;				
  
						
						Bow_SetW(&motor_BOW, 0, 3.0f); 
						break;						
					}
					
					case UNSAFE_FRONT:
					{
				    FDCAN_Motor2.Data[2] = 0;
			      FDCAN_Motor2.Data[3] = 0;				
            Bow_SetW(&motor_BOW, 0, 3.0f); 
						break;
					}
					
					case UNSAFE_MANUAL:
						{
						Bow_SetW(&motor_BOW, 0, 3.0f); 
						break;
					}						

					
					default:
					{
						break;
					}
				}
				Bow_Cmd(&motor_BOW);
			  }		
		
	    }			
		
	   }/***  init finished  ***/		
     	
	 BOW_FullAuto_lastWakeTime += 1U; (void)osDelayUntil(BOW_FullAuto_lastWakeTime);

	}
}
