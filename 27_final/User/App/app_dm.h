#ifndef APP_DM_H
#define APP_DM_H

#include "main.h"
#include "bow.h"

#define BOW_GEAR_RATIO 9.1f
#define BOW_ENABLE_RETRY_MS 100U

void App_DM_Init(void);
/* Run the non-blocking 3507 startup/enable state machine from a 1 ms task. */
void App_DM_Service(void);
void Reload_Select(uint8_t index);
void Reload_Stop(void);
void Reload_Start(void);
void Reload(void *pvParameters);

void Bow_Init(Bow_Motor_Typedef *motor);
void Bow_SetPos(Bow_Motor_Typedef *motor, float Target_Pos_Rad, float Target_Kp, float Target_Kw, float Target_w);
void Bow_SetW(Bow_Motor_Typedef *motor, float Target_W, float K_W);
void Bow_Cmd(Bow_Motor_Typedef *motor);

#endif
