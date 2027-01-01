#ifndef __BOW_H
#define __BOW_H

#include "dri_unitree.h"
#include "dri_dm.h"
#include <stdbool.h>

extern UnitreeMotor yaw;
extern Safety_enum yaw_safety;
extern bool fire_permission;
extern bool hatch_closed_progFINISHED_flag;
extern uint8_t times;
extern uint8_t hatch_closed_times;
extern uint8_t timer_flag;
extern uint8_t temp_switch_flag;
extern uint8_t who_trigger_the_timer;

typedef struct
{
    float Pos;
    float W;
    float T;                 
    uint8_t state;
    uint8_t valid;  //是否有效
} Bow_RecvTypedef;

typedef Bow_RecvTypedef Bow_Rece;

typedef struct
{
    Bow_RecvTypedef motor_recv;
    float Target_angle;
    float Target_w;
} Bow_Motor_Typedef;

typedef Bow_Motor_Typedef Motor_Bow;

extern Bow_Motor_Typedef motor_BOW;

void Bow_Init(Bow_Motor_Typedef *motor);
void Bow_TaskRun(void *argument);
void BOW_FullAuto(void *argument);
void Bow_Start(void);
void Bow_Stop(void);

void Bow_SetPos(Bow_Motor_Typedef *motor, float position, float kp, float kd, float speed);
void Bow_SetW(Bow_Motor_Typedef *motor, float speed, float kd);
void Bow_SetT(Bow_Motor_Typedef *motor, float output_torque);
void Bow_Cmd(Bow_Motor_Typedef *motor);

#endif
