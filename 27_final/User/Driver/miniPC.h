#ifndef __MINIPC_H
#define __MINIPC_H

#include "main.h"
#include <stdbool.h>

void Mcu_Receive_data(const uint8_t *buf, uint32_t len);
void miniPC_Rece_Data(void);

typedef struct
{
    uint8_t header;
    uint8_t CRC8;
    uint8_t status;       // 0初始化 1识别到目标  2丢失目标 3没有目标
    float yaw_error;
    uint8_t target;       // 0初始化 1跟踪 2标定 3前哨 4固定 5随固
    uint16_t CRC16;
    bool Pass;
} Mcu_Rece;


typedef struct
{
    uint8_t header;
    uint8_t CRC8;
    uint8_t mode;         // 0初始化 1跟踪 2标定 
    uint8_t number;       // 第几发镖
    uint8_t target;       // 0初始化 1跟踪 2标定  3前哨 4固定 5随固
    uint8_t reserved;
    uint16_t CRC16;
} miniPC_Rece;


#ifndef __COMDATA32_DEFINED
#define __COMDATA32_DEFINED
typedef union
{
    uint8_t u8[4];
    uint16_t u16[2];
    uint32_t u32;
    int32_t L;
    float F;
} COMData32;
#endif


extern Mcu_Rece Mcu_ReceData;
extern miniPC_Rece miniPC_ReceData;

extern uint8_t miniPC_Rece_TransmitResult;

#endif
