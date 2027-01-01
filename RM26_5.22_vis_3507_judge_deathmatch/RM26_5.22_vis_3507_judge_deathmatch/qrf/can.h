#ifndef __CAN_H
#define __CAN_H

#include "fdcan.h"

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
extern FDCAN_RxFrame_TypeDef FDCAN2_RX;

extern FDCAN_TxFrame_TypeDef FDCAN_Motor1;
extern FDCAN_TxFrame_TypeDef FDCAN_Motor2;
void FDCAN_ClearData(FDCAN_TxFrame_TypeDef *fdcan);

#endif
