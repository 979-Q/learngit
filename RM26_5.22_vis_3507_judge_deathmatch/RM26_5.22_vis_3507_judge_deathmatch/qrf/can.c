#include "can.h"

FDCAN_RxFrame_TypeDef FDCAN1_RX;
FDCAN_RxFrame_TypeDef FDCAN2_RX;


FDCAN_TxFrame_TypeDef FDCAN_Motor1 = 
{
	.hcan = &hfdcan1,
	.Header.IdType = FDCAN_STANDARD_ID,
	.Header.TxFrameType = FDCAN_DATA_FRAME,
	.Header.DataLength = 8,
	.Header.ErrorStateIndicator = FDCAN_ESI_ACTIVE,
	.Header.BitRateSwitch = FDCAN_BRS_OFF,
	.Header.FDFormat = FDCAN_CLASSIC_CAN,
	.Header.TxEventFifoControl = FDCAN_NO_TX_EVENTS,
	.Header.MessageMarker = 0,
  .Data[0] = 0,	
	.Data[1] = 0,
  .Data[2] = 0,	
	.Data[3] = 0,
  .Data[4] = 0,	
	.Data[5] = 0,
  .Data[6] = 0,	
	.Data[7] = 0,
	
};

FDCAN_TxFrame_TypeDef FDCAN_Motor2 = 
{
	.hcan = &hfdcan2,
	.Header.IdType = FDCAN_STANDARD_ID,
	.Header.TxFrameType = FDCAN_DATA_FRAME,
	.Header.DataLength = 8,
	.Header.ErrorStateIndicator = FDCAN_ESI_ACTIVE,
	.Header.BitRateSwitch = FDCAN_BRS_OFF,
	.Header.FDFormat = FDCAN_CLASSIC_CAN,
	.Header.TxEventFifoControl = FDCAN_NO_TX_EVENTS,
	.Header.MessageMarker = 0,
  .Data[0] = 0,	
	.Data[1] = 0,
  .Data[2] = 0,	
	.Data[3] = 0,
  .Data[4] = 0,	
	.Data[5] = 0,
  .Data[6] = 0,	
	.Data[7] = 0,
	
};


void FDCAN_ClearData(FDCAN_TxFrame_TypeDef *fdcan)
{
	fdcan -> Data[0] = 0;
	fdcan -> Data[1] = 0;
	fdcan -> Data[2] = 0;
	fdcan -> Data[3] = 0;
	fdcan -> Data[4] = 0;
	fdcan -> Data[5] = 0;
	fdcan -> Data[6] = 0;
	fdcan -> Data[7] = 0;
	
}
