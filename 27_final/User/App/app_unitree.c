#include "app_unitree.h"
#include "dri_unitree.h"
#include "miniPC.h"
#include "user_lib.h"
#include "cmsis_os2.h"
#include <math.h>

extern uint8_t direct;
extern uint8_t remote;
extern float yaw_speed;
extern float vis_target;
extern float vis_kp;
extern uint8_t stage;
extern uint16_t locked_times;
extern uint8_t target_acquired_flag;
extern bool target_locked_flag;
extern uint8_t yaw_swing_first_time;
extern float yaw_first_time;
extern float Ctrl_Yaw_Angle;

UnitreeMotor yaw;

void Yaw_Stop(void)
{
    Unitree_Motor_SetT(&yaw, 0);
}

uint32_t YAW_lastWakeTime = 0;

void Yaw_Cmd(void *pvParameters)
{
    Pid_SetMotor(&yaw.pid, 400.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    YAW_Pid_SetMotorLimit(&yaw.pid, 0.10f, 7.0f, 12.9f, 7.0f, 0.0f, 0.0f, 0.0f);

    YAW_lastWakeTime = osKernelGetTickCount();

    for (;;)
    {
        if (Ctrl_Yaw_Angle <= yaw_left_limit)
            Ctrl_Yaw_Angle = yaw_left_limit;
        else if (Ctrl_Yaw_Angle >= yaw_right_limit)
            Ctrl_Yaw_Angle = yaw_right_limit;

        if (Ctrl_Yaw_Angle > yaw.motor_recv.Pos &&
            yaw.motor_recv.Pos != 0)
        {
            yaw.Target_angle += 0.0004f;
            if (yaw.Target_angle >= Ctrl_Yaw_Angle)
                yaw.Target_angle = Ctrl_Yaw_Angle;
        }

        if (Ctrl_Yaw_Angle < yaw.motor_recv.Pos &&
            yaw.motor_recv.Pos != 0)
        {
            yaw.Target_angle -= 0.0004f;
            if (yaw.Target_angle <= Ctrl_Yaw_Angle)
                yaw.Target_angle = Ctrl_Yaw_Angle;
        }

        if (yaw.Target_angle <= yaw_left_limit &&
            yaw.motor_recv.Pos != 0)
            yaw.Target_angle = yaw_left_limit;

        if (yaw.Target_angle >= yaw_right_limit &&
            yaw.motor_recv.Pos != 0)
            yaw.Target_angle = yaw_right_limit;

        if (yaw.motor_recv.Pos == 0.0f && yaw_first_time == 0)
        {
            Unitree_Motor_SetW(&yaw, 0, 0.0f);
        }
        else
        {
            if (yaw_first_time == 0)
            {
                yaw.Target_angle = yaw.motor_recv.Pos;
                yaw_first_time++;
            }
            else
            {
                Unitree_Motor_SetPos(&yaw,yaw.Target_angle,6.5f, 10.5f, 0.0f);
            }
        }

        Unitree_Motor_Cmd(&yaw);
        YAW_lastWakeTime += 1U; (void)osDelayUntil(YAW_lastWakeTime);
    }
}

void YAW_Swing(void *pvParameters)
{
    uint32_t YAW_Swing_lastWakeTime = osKernelGetTickCount();

    for (;;)
    {
        if (yaw.motor_recv.Pos == 0.0f &&yaw_swing_first_time == 0)
        {
            Unitree_Motor_SetW(&yaw, 0, 0.0f);
        }
        else
        {
            if (yaw_swing_first_time == 0)
            {
                yaw.Target_angle = yaw.motor_recv.Pos;
                yaw_swing_first_time++;

                if (fabsf(yaw.motor_recv.Pos - 3.886f) > fabsf(yaw.motor_recv.Pos - 6.159f))
                {
                    direct = 2;
                }    
                else
                {
                    direct = 1; 
                }
            }

            else
            {
                switch (direct)
                {
                    case 1:
                        yaw.Target_angle -= 0.0004f;
                        if (yaw.Target_angle < yaw_left_limit)
                        {
                            yaw.Target_angle = yaw_left_limit;
                        }
                           

                        if (yaw.motor_recv.Pos < (yaw_left_limit + 0.07f))
                        {
                            direct = 2;
                        }
                        break;

                    case 2:
                        yaw.Target_angle += 0.0004f;
                        if (yaw.Target_angle > yaw_right_limit)
                        {
                            yaw.Target_angle = yaw_right_limit;
                        }
                        if (yaw.motor_recv.Pos > (yaw_right_limit - 0.05f))
                        {
                            direct = 1;
                        }    
                        break;
                }

                Unitree_Motor_SetPos(&yaw,yaw.Target_angle,6.5f, 10.5f, 0.0f);
            }
        }
        Unitree_Motor_Cmd(&yaw);
        YAW_Swing_lastWakeTime += 1U; (void)osDelayUntil(YAW_Swing_lastWakeTime);
    }
}

void Yaw_AimLock(void *pvParameters)
{
    uint32_t YAW_AimLock_lastWakeTime = osKernelGetTickCount();

    for (;;)
    {
        if (Mcu_ReceData.status == 0)
        {
            target_acquired_flag = 0;
        }
        else
        {
            target_acquired_flag = 1;
        }
            

        if (yaw.motor_recv.Pos == 0.0f && yaw_swing_first_time == 0)
        {
            Unitree_Motor_SetW(&yaw, 0, 0.0f);
        }
        else
        {
            if (yaw_swing_first_time == 0)
            {
                yaw.Target_angle = yaw.motor_recv.Pos;
                yaw_swing_first_time++;

                if (fabsf(yaw.motor_recv.Pos - yaw_left_limit) > fabsf(yaw.motor_recv.Pos - yaw_right_limit))
                {
                    direct = 2;
                }
                else
                    direct = 1;
            }

            else
            {
                if (target_acquired_flag == 0)
                {
                    switch (direct)
                    {
                        case 1:
                            yaw.Target_angle -= 0.0004f;
                            if (yaw.Target_angle < yaw_left_limit)
                            {
                                yaw.Target_angle = yaw_left_limit;
                            }

                            if 
                            (
                                fabsf(yaw.motor_recv.Pos - yaw_left_limit) < 0.1f 
                                && fabsf(yaw.motor_recv.W) < 0.1f
                            )
                            {
                                direct = 2;
                            }    
                            break;

                        case 2:
                            yaw.Target_angle += 0.0004f;

                            if(yaw.Target_angle > yaw_right_limit)
                            {
                                yaw.Target_angle = yaw_right_limit;
                            }
                                

                            if 
                            (
                                fabsf(yaw.motor_recv.Pos - yaw_right_limit) < 0.1f 
                                && fabsf(yaw.motor_recv.W) < 0.1f
                            )
                            {
                                direct = 1;
                            }
                            break;
                    }
                }

                else if 
                (
                    target_acquired_flag == 1 
                    && target_locked_flag == 0
                )
                {
                    if (fabsf(Mcu_ReceData.yaw_error) > 100.f)
                    {
                        vis_kp = 0.004f;
                        stage = 1;
                    }
                    else if (fabsf(Mcu_ReceData.yaw_error) > 20.f)
                    {
                        vis_kp = 0.002f;
                        stage = 2;
                    }
                    else if (fabsf(Mcu_ReceData.yaw_error) > 14.f)
                    {
                        vis_kp = 0.0015f;
                        stage = 3;
                    }
                    else if
                    (
                        fabsf(Mcu_ReceData.yaw_error) > 0.0f
                        && fabsf(Mcu_ReceData.yaw_error) < 14.f)
                    {
                        vis_kp = 0.00075f;
                        stage = 4;
                    }

                    switch (stage)
                    {
                        case 1: yaw_speed = 0.0003f;   break;
                        case 2: yaw_speed = 0.0001f;   break;
                        case 3: yaw_speed = 0.00007f;  break;
                        case 4: yaw_speed = 0.000025f; break;
                    }

                    vis_target = yaw.motor_recv.Pos - Mcu_ReceData.yaw_error * vis_kp;

                    if (vis_target < yaw_left_limit)
                    {
                        vis_target = yaw_left_limit;
                    }
                    if (vis_target > yaw_right_limit)
                    {
                        vis_target = yaw_right_limit;
                    }
                    if (vis_target < yaw.Target_angle)
                    {
                        yaw.Target_angle -= yaw_speed;
                    }
                    if (vis_target > yaw.Target_angle)
                    {
                        yaw.Target_angle += yaw_speed;
                    }
                    if (yaw.Target_angle < yaw_left_limit)
                    {
                        yaw.Target_angle = yaw_left_limit;
                    }
                    if (yaw.Target_angle > yaw_right_limit)
                    {
                        yaw.Target_angle = yaw_right_limit;
                    }
                }

                if
                (
                    fabsf(Mcu_ReceData.yaw_error) < locked_area
                    && Mcu_ReceData.yaw_error != 0.0f
                )
                {
                    locked_times++;
                    if (locked_times >= 30)
                    {
                        target_locked_flag = 1;
                    }
                }

                if (remote == 1)
                {
                    Unitree_Motor_SetPos(&yaw,yaw.Target_angle,6.5f, 10.5f, 0.0f);
                }

                if (remote == 0)
                {
                    Unitree_Motor_SetW(&yaw, 0, 0.0f);
                }
            }
        }
        Unitree_Motor_Cmd(&yaw);
        YAW_AimLock_lastWakeTime += 1U; (void)osDelayUntil(YAW_AimLock_lastWakeTime);
    }
}
