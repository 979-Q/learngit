#include "app_dm.h"
#include "dri_dm.h"
#include "pid.h"
#include "cmsis_os2.h"

static uint8_t reload_flag = 0;
/* bow.c keeps the reference-project magazine index in this variable. */
extern uint8_t flag;
float DM_Motor_3507_motor_target_angle = 0;
uint32_t DM_Motor_3507_ChangeMagzine_lastWakeTime;
float motor_target_angle;
bool init_flag = false;
static bool app_initialized;
static volatile bool reload_requested = false;
static uint32_t dm3507_init_counter;
static bool dm3507_enable_sent;

void App_DM_Init(void)
{
    if (app_initialized) return;
    DM_Motor_Init();

    Pid_SetMotor(&DM_Motor_3507.pid, 30.f, 0, 0, 0.8f, 0, 0.2f);
    Pid_SetMotorLimit(&DM_Motor_3507.pid, 0, 0, 13.f, 0, 0, 5.f);
    Bow_Init(&motor_BOW);
    app_initialized = true;
    init_flag = false;
    dm3507_init_counter = 0U;
    dm3507_enable_sent = false;
    /* Start the reference-equivalent continuous position hold.  The actual
       CAN command remains blocked until App_DM_Service completes startup. */
    Reload_Start();
}

void App_DM_Service(void)
{
    if (!app_initialized || init_flag)
        return;

    /* The 3507 is a direct-ID MIT motor (0x04), so its master_id is already
       known.  Keep the discovery branch for any future unknown DM motor, then
       send clear-error/enable once.  The timeout prevents a missing feedback
       frame from deadlocking the whole application forever. */
    if (DM_Motor_3507.master_id == DM_MST_ID_UNKNOWN)
    {
        DM_Motor_ReadMasterID(&DM_Motor_3507);
    }
    else if (!dm3507_enable_sent)
    {
        DM_Motor_ClearError(&DM_Motor_3507);
        DM_Motor_Enable(&DM_Motor_3507);
        dm3507_enable_sent = true;
    }

    if (dm3507_init_counter < 10000U)
        dm3507_init_counter++;

    if (DM_Motor_3507.motor_recv.valid || dm3507_init_counter >= 10000U)
        init_flag = true;
}

void Reload_Select(uint8_t index)
{
    if (index > 6U) return;
    reload_flag = index;
    flag = index;
    reload_requested = true;
}

void Reload_Stop(void)
{
    reload_requested = false;
}

void Reload_Start(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    reload_requested = true;
    __set_PRIMASK(mask);
}

void Reload(void *pvParameters)
{
    DM_Motor_3507_ChangeMagzine_lastWakeTime = osKernelGetTickCount();
    Pid_SetMotor(&DM_Motor_3507.pid, 30.f, 0, 0, 0.8f, 0, 0.2f);
    Pid_SetMotorLimit(&DM_Motor_3507.pid, 0, 0, 13.0, 0, 0, 5.0f);

    for(;;)
	{

        /* Keep the 3507 position synchronized with the state machine.  This
           replaces the reference project's shared `flag` variable while
           retaining the explicit Reload_Select API for future callers. */
        if (flag <= 6U)
            reload_flag = flag;

        if(init_flag && reload_requested)
		{
			switch(reload_flag)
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
					Pid_SetMotor(&DM_Motor_3507.pid, 2.f, 0, 0, 0.5f, 0, 0.13f);
                    Pid_SetMotorLimit(&DM_Motor_3507.pid, 0, 0, 4.0, 0, 0, 3.95f);

					motor_target_angle = pos_6;
					break;
				}
			}
			Pid_DoubleCircle_Calc(&DM_Motor_3507.pid, motor_target_angle);
			DM_Motor_SetT(&DM_Motor_3507, DM_Motor_3507.pid.Total_Out);
			DM_Motor_Cmd(&DM_Motor_3507);
		}		
		DM_Motor_3507_ChangeMagzine_lastWakeTime += 1U; (void)osDelayUntil(DM_Motor_3507_ChangeMagzine_lastWakeTime);
	}
}

