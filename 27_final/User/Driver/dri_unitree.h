#ifndef __DRI_UNITREE_H
#define __DRI_UNITREE_H

#include "main.h"
#include "pid.h"
#include "state.h"
#include <stdint.h>

#pragma pack(push, 1)

#ifndef __COMDATA32_DEFINED
#define __COMDATA32_DEFINED
typedef union
{
    int32_t L;
    uint8_t u8[4];
    uint16_t u16[2];
    uint32_t u32;
    float F;
} COMData32;
#endif

typedef struct
{
    uint8_t start[2];
    uint8_t motorID;
    uint8_t reserved;
} COMHead;

typedef struct
{
    uint8_t mode;
    uint8_t ModifyBit;
    uint8_t ReadBit;
    uint8_t reserved;
    COMData32 Modify;
    int16_t T;
    int16_t W;
    int32_t Pos;
    int16_t K_P;
    int16_t K_W;
    uint8_t LowHzMotorCmdIndex;
    uint8_t LowHzMotorCmdByte;
    COMData32 Res[1];
} MasterComdV3;

typedef struct
{
    COMHead head;
    MasterComdV3 Mdata;
    COMData32 CRC32;
} MasterComdDataV3;

typedef struct
{
    uint8_t mode;
    uint8_t ReadBit;
    int8_t Temp;
    uint8_t MError;
    COMData32 Read;
    int16_t T;
    int16_t W;
    float LW;
    int16_t W2;
    float LW2;
    int16_t Acc;
    int16_t OutAcc;
    int32_t Pos;
    int32_t Pos2;
    int16_t gyro[3];
    int16_t acc[3];
    int16_t Fgyro[3];
    int16_t Facc[3];
    int16_t Fmag[3];
    uint8_t Ftemp;
    int16_t Force16;
    int8_t Force8;
    uint8_t FError;
    int8_t Res[1];
} ServoComdV3;

typedef struct
{
    COMHead head;
    ServoComdV3 Mdata;
    COMData32 CRCdata;
} ServoComdDataV3;

#pragma pack(pop)

typedef struct
{
    MasterComdDataV3 ComData;
    int hex_len;
    long long send_time;
    unsigned short id;
    unsigned short mode;
    float T;
    float W;
    float Pos;
    float K_P;
    float K_W;
    COMData32 Res;
} MOTOR_send;

typedef struct
{
    ServoComdDataV3 ServoData;
    int hex_len;
    long long resv_time;
    int correct;
    unsigned char motor_id;
    unsigned char mode;
    int Temp;
    unsigned char MError;
    float T;
    float W;
    float Pos;
    float footForce;
    float jointAngle;
} MOTOR_recv;

typedef struct
{
    UART_HandleTypeDef *huart;

    uint8_t id;
    uint8_t mode;
    GPIO_TypeDef *p_port_;
    uint16_t pin_;

    MOTOR_send motor_send;
    MOTOR_recv motor_recv;

    float ang_bias_;
    Pid_InitTypeDef pid;

    uint8_t first_flag;
    float zero_angle;
    float Rel_angle;
    float Target_angle;
    float Target_w;

    float degree_angle;
    uint16_t rx_len;
    uint16_t recv_first_flag;
    volatile uint8_t dma_rx_active;
} UnitreeMotor;

extern UnitreeMotor yaw;
extern Safety_enum yaw_safety;

void Unitree_Motor_Init(UnitreeMotor *_motor,UART_HandleTypeDef *_p_huart,uint8_t id,uint8_t _mode,float _ang_bias);
int Unitree_Motor_SendData(UnitreeMotor *_motor);
void Unitree_Motor_Update(UnitreeMotor *_motor, uint8_t *pData);
void Rx_Unitree_Motor_Init(UnitreeMotor *_motor);
void Unitree_Motor_SetData(UnitreeMotor *_motor,float Pos,float T,float W,float K_P,float K_W);
void Unitree_Motor_Cmd(UnitreeMotor *_motor);
void Unitree_Motor_Rece(UnitreeMotor *_motor);
void Unitree_Motor_SetT(UnitreeMotor *_motor, float _T);
void Unitree_Motor_SetPos(UnitreeMotor *_motor,float Target_Pos_Rad,float Target_Kp,float Target_Kw,float Target_w);
void Unitree_Motor_SetW(UnitreeMotor *_motor,float Target_W,float K_W);
uint32_t crc32_core(uint32_t *ptr, uint32_t len);

/* Compatibility aliases for callers that use the reference project's names. */
#define UnitreeMotor_Init       Unitree_Motor_Init
#define UnitreeMotor_SendData   Unitree_Motor_SendData
#define UnitreeMotor_Update     Unitree_Motor_Update
#define Rx_UnitreeMotor_Init    Rx_Unitree_Motor_Init
#define UnitreeMotor_SetMotorData Unitree_Motor_SetData
#define UnitreeMotor_Ctrl       Unitree_Motor_Cmd
#define UnitreeMotor_Rece       Unitree_Motor_Rece
#define UnitreeMotor_SetMotorT  Unitree_Motor_SetT
#define UnitreeMotor_SetMotorPos Unitree_Motor_SetPos
#define UnitreeMotor_SetMotorW  Unitree_Motor_SetW
#define UnitreeMotor_SetT       Unitree_Motor_SetT
#define UnitreeMotor_SetPos     Unitree_Motor_SetPos
#define UnitreeMotor_SetW       Unitree_Motor_SetW

#endif
