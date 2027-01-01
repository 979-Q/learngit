#ifndef APP_UNITREE_H
#define APP_UNITREE_H

#include "dri_unitree.h"

#define yaw_left_limit  0.3529f
#define yaw_right_limit 2.4100f

#define locked_area 5.5f
#define yaw_pre_angle 2.0000f
#define yaw_swing_speed 0.00035f

extern UnitreeMotor yaw;

void Yaw_Cmd(void *pvParameters);
void Yaw_Stop(void);
void Yaw_Swing(void *pvParameters);
void Yaw_AimLock(void *pvParameters);

#endif
