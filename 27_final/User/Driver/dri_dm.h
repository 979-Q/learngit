#ifndef __DRI_DM_H
#define __DRI_DM_H

#include "main.h"
#include "fdcan.h"
#include "pid.h"

#define DM_8009P_CAN_ID 0x002
#define DM_8009P_MST_ID 0x012

#define DM_3507_CAN_ID 0x004
#define DM_3507_MST_ID 0x004U   // 3507 采用直接 MIT 帧，反馈/控制使用同一标准 ID
#define DM_MST_ID_UNKNOWN 0xFFFFU

#define DM3507_P_MIN -12.566f   
#define DM3507_P_MAX 12.566f
#define DM3507_V_MIN -50.0f      
#define DM3507_V_MAX 50.0f
#define DM3507_T_MIN -5.0f      
#define DM3507_T_MAX 5.0f
#define DM3507_KP_MIN 0.0f
#define DM3507_KP_MAX 500.0f
#define DM3507_KD_MIN 0.0f
#define DM3507_KD_MAX 5.0f

#define DM8009P_P_MIN  -12.5f
#define DM8009P_P_MAX   12.5f
#define DM8009P_V_MIN  -45.0f
#define DM8009P_V_MAX   45.0f
#define DM8009P_T_MIN  -54.0f
#define DM8009P_T_MAX   54.0f
#define DM8009P_KP_MIN  0.0f
#define DM8009P_KP_MAX  500.0f
#define DM8009P_KD_MIN  0.0f
#define DM8009P_KD_MAX  5.0f

#define pos_0 -2.36555672
#define pos_1 -3.2023
#define pos_2 -4.4015
#define pos_3 -5.3027
#define pos_4 -6.4757
#define pos_5 -7.4080
#define pos_6 -8.5013

typedef struct
{
	FDCAN_HandleTypeDef *hcan;
	FDCAN_TxHeaderTypeDef Header;
	uint8_t Data[8];
}FDCAN_TxFrame_TypeDef;

typedef struct
{
	FDCAN_HandleTypeDef *hcan;
	FDCAN_RxHeaderTypeDef Header;
	uint8_t Data[8];
}FDCAN_RxFrame_TypeDef;

extern FDCAN_RxFrame_TypeDef FDCAN1_RX;
extern FDCAN_TxFrame_TypeDef DM_8009P;
extern FDCAN_TxFrame_TypeDef DM_3507;

typedef enum
{
    DM_MIT_MODE = 0
} DM_Mode;

typedef struct
{
    float P_MIN;
    float P_MAX;
    float V_MIN;
    float V_MAX;
    float T_MIN;
    float T_MAX;
    float KP_MIN;
    float KP_MAX;
    float KD_MIN;
    float KD_MAX;
} DM_Motor_LimitTypedef;

typedef struct
{
    uint8_t id;
    uint8_t state;
    uint16_t p_int;
    uint16_t v_int;
    uint16_t t_int;
    float pos;
    float _speed;
    float tor;
    uint8_t T_MOS;
    uint8_t T_Rotor;
    uint32_t last_tick;
    uint8_t valid;
} DM_Motor_RecvTypedef;

typedef struct
{
    union
    {
        volatile DM_Motor_RecvTypedef motor_recv;
        volatile DM_Motor_RecvTypedef DM_Motor_3507_Data;
        volatile DM_Motor_RecvTypedef DM_Motor_8009P_Data;
    };
    Pid_InitTypeDef pid;

    FDCAN_TxFrame_TypeDef *motor_send;
    const DM_Motor_LimitTypedef *limit;
    uint16_t id;
    volatile uint16_t master_id;
    DM_Mode mode;
    volatile uint8_t read_flag;
    volatile uint32_t read_tick;
    uint8_t cmd_valid;
}DM_Motor_Typedef;

typedef DM_Motor_Typedef DM_Motor_3507_Typedef;
typedef DM_Motor_Typedef DM_Motor_8009P_Typedef;

extern DM_Motor_3507_Typedef DM_Motor_3507;
extern DM_Motor_8009P_Typedef DM_Motor_8009P;

int float_to_uint(float x_float, float x_min, float x_max, int bits);
float uint_to_float(int x_int, float x_min, float x_max, int bits);

void DM_Motor_Init(void);
void DM_Motor_ReadMasterID(DM_Motor_Typedef *_motor);
void DM_Motor_Rece(FDCAN_HandleTypeDef *hfdcan);
uint8_t DM_Motor_Update(DM_Motor_Typedef *_motor, const FDCAN_RxFrame_TypeDef *frame);
uint8_t DM_Motor_GetFeedback(const DM_Motor_Typedef *_motor, DM_Motor_RecvTypedef *data);
void DM_Motor_Enable(DM_Motor_Typedef *_motor);
void DM_Motor_Disable(DM_Motor_Typedef *_motor);
void DM_Motor_ClearError(DM_Motor_Typedef *_motor);
void DM_Motor_SetData(DM_Motor_Typedef *_motor, float Pos, float T, float W, float K_P, float K_W);
void DM_Motor_SetT(DM_Motor_Typedef *_motor, float T);
void DM_Motor_SetPos(DM_Motor_Typedef *_motor, float Pos, float K_P, float K_W, float W);
void DM_Motor_SetW(DM_Motor_Typedef *_motor, float W, float K_W);
void DM_Motor_Cmd(DM_Motor_Typedef *_motor);

#endif
