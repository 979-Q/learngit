#include "dri_dj.h"

FDCAN_RxFrame_TypeDef FDCAN2_RX = {.hcan = &hfdcan2};

FDCAN_TxFrame_TypeDef DJ_2006 = 
{
	.hcan = &hfdcan2,
	.Header.Identifier = 0x200,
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


DJ_Motor_2006_TypeDef dj_2006 = {0};
void Motor_Decode(FDCAN_RxFrame_TypeDef *Motor_rec)
{
    switch(Motor_rec -> Header.Identifier)
    {
        case 0x202: 
        {
            dj_2006.Motor.Pos = (int16_t)(((Motor_rec -> Data[0]) << 8) | (Motor_rec -> Data[1]));
            dj_2006.Motor.Speed = (int16_t)((Motor_rec -> Data[2] << 8) | Motor_rec -> Data[3]);

            dj_2006.Motor.Raw_Pos = dj_2006.Motor.Pos / 8192.f * 360;
            dj_2006.Motor.Pos_div = dj_2006.Motor.Pos - dj_2006.Motor.Last_Pos;

            if (dj_2006.Motor.Pos_div < -340)
            {
                dj_2006.Motor.circle++;
            }
            else if (dj_2006.Motor.Pos_div > 340)
            {
                dj_2006.Motor.circle--;
            }

            dj_2006.Motor.shaft_angle = dj_2006.Motor.circle * 360.0f + dj_2006.Motor.Raw_Pos;
            
            dj_2006.Motor.SpeedBuf[dj_2006.Motor.BufCount++] = dj_2006.Motor.Speed;
            if (dj_2006.Motor.BufCount >= 6)
            {
                dj_2006.Motor.BufCount = 0;
            }

            dj_2006.Motor.total_speed = 0;
            for (uint8_t i = 0; i < 6; i ++)
            {
                dj_2006.Motor.total_speed += dj_2006.Motor.SpeedBuf[i];
            }
            dj_2006.Motor.Filter_Speed = dj_2006.Motor.total_speed / 6;
            
            dj_2006.RxFrame.Header.Identifier = 0x202;  

            dj_2006.Motor.Last_Speed = dj_2006.Motor.Speed;
            dj_2006.Motor.Last_Pos = dj_2006.Motor.Pos;

            dj_2006.Pid.Current = dj_2006.Motor.Filter_Speed;
            dj_2006.Pid.Pos_Current = dj_2006.Motor.shaft_angle;

            break;
        }        

    }
}

uint8_t Status;
void Motor_Send(FDCAN_TxFrame_TypeDef *TxFrame)
{
	if (TxFrame == 0 || TxFrame->hcan == 0 ||
	    HAL_FDCAN_GetTxFifoFreeLevel(TxFrame->hcan) == 0U)
	{
		Status = 0U;
		return;
	}
	Status = (HAL_FDCAN_AddMessageToTxFifoQ(TxFrame -> hcan, &TxFrame -> Header, TxFrame -> Data) == HAL_OK);	
}
