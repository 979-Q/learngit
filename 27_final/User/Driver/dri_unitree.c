#include "dri_unitree.h"
#include <math.h>
#include <string.h>

#define _Pi 3.14159f

uint32_t crc32_core(uint32_t *ptr, uint32_t len) 
{ 
    uint32_t xbit = 0; 
    uint32_t data = 0; 
    uint32_t CRC32 = 0xFFFFFFFF; 
    const uint32_t dwPolynomial = 0x04c11db7; 
    for (uint32_t i = 0; i < len; i++) 
    { 
        xbit = 1UL << 31;
        data = ptr[i]; 
        for (uint32_t bits = 0; bits < 32; bits++) 
        { 
            if (CRC32 & 0x80000000) 
            { 
                CRC32 <<= 1; 
                CRC32 ^= dwPolynomial; 
            } 
            else 
                CRC32 <<= 1; 
            if (data & xbit) 
                CRC32 ^= dwPolynomial; 
 
            xbit >>= 1; 
        } 
    } 
    return CRC32; 
}

void Unitree_Motor_Init(UnitreeMotor *_motor, UART_HandleTypeDef *_p_huart, uint8_t id, uint8_t _mode, float _ang_bias)
{
	if (_motor == 0 || _p_huart == 0) return;
	_motor -> huart =  _p_huart;
	_motor -> id = id;
	_motor -> mode = _mode;
	_motor -> ang_bias_ = _ang_bias;
	_motor -> dma_rx_active = 0U;
	
	if(_motor -> huart ->Instance == USART3)
	{
		_motor -> p_port_ = GPIOB;
		_motor -> pin_ = GPIO_PIN_14;
	}
	else if(_motor -> huart ->Instance == USART2)
	{
		_motor -> p_port_ = GPIOD;
		_motor -> pin_ = GPIO_PIN_4;		
	}
	
	_motor -> motor_send.ComData.Mdata.T = 0;
	_motor -> motor_send.ComData.Mdata.W = 0;
	_motor -> motor_send.ComData.Mdata.Pos = 0;
	_motor -> motor_send.ComData.Mdata.K_P = 0;
	_motor -> motor_send.ComData.Mdata.K_W = 0;
	_motor -> motor_send.id = id;
	_motor -> motor_send.mode = _mode;
}

int Unitree_Motor_SendData(UnitreeMotor *_motor)
{
	if (_motor == 0) return -1;
	
	_motor -> motor_send.ComData.head.start[0] =  0xFE;
	_motor -> motor_send.ComData.head.start[1] = 0xEE;
	_motor -> motor_send.ComData.head.motorID = _motor -> motor_send.id;
	_motor -> motor_send.ComData.Mdata.mode = _motor -> motor_send.mode;
	_motor -> motor_send.ComData.Mdata.ModifyBit = 0xFF;
	_motor -> motor_send.ComData.Mdata.ReadBit = 0x00;	
	_motor -> motor_send.ComData.Mdata.T = (_motor -> motor_send.T) * 256;       
	_motor -> motor_send.ComData.Mdata.W = (_motor -> motor_send.W) * 128;
	_motor -> motor_send.ComData.Mdata.Pos = (_motor -> motor_send.Pos) * 16384 / (2 * _Pi);
	_motor -> motor_send.ComData.Mdata.K_P = (_motor -> motor_send.K_P) *  2048;
	_motor -> motor_send.ComData.Mdata.K_W = (_motor -> motor_send.K_W) * 1024;
     _motor -> motor_send.ComData.CRC32.u32 = crc32_core((uint32_t *)(&(_motor->motor_send.ComData)), 7);
	
     return 0;
}

void Unitree_Motor_Update(UnitreeMotor *_motor, uint8_t *pData)
{
	if (_motor == 0 || pData == 0) return;
	if(_motor -> motor_recv.ServoData.CRCdata.u32 == crc32_core((uint32_t *)(pData), 18))
	{
		_motor -> motor_recv.motor_id = _motor -> motor_recv.ServoData.head.motorID;
        _motor->motor_recv.mode = _motor->motor_recv.ServoData.Mdata.mode;
	
		_motor -> motor_recv.Temp = _motor -> motor_recv.ServoData.Mdata.Temp;
		_motor -> motor_recv.T = (float)(_motor -> motor_recv.ServoData.Mdata.T) / 256;
		_motor -> motor_recv.W = ((float)(_motor -> motor_recv.ServoData.Mdata.W) / 128) * 0.95f + (_motor -> motor_recv.W) * 0.05f;
		if(fabs(_motor -> motor_recv.W) < 1.5)
		{
			_motor -> motor_recv.W = 0;
		}
		
		_motor -> motor_recv.Pos = 6.2832f * ((float)_motor->motor_recv.ServoData.Mdata.Pos) / 16384.0f;
		
		if(_motor -> first_flag == 0)
		{			
			_motor -> zero_angle = _motor -> motor_recv.Pos;
			_motor -> first_flag ++;			
		}
		
		_motor -> Rel_angle = _motor -> motor_recv.Pos - _motor -> zero_angle;
		
		_motor -> motor_recv.MError = _motor -> motor_recv.ServoData.Mdata.MError;
		
		_motor -> pid.Current = _motor -> motor_recv.W;
		
		_motor -> pid.Pos_Current = _motor -> Rel_angle;
        _motor -> degree_angle = _motor -> motor_recv.Pos / 9.1f * (180.0 / 3.14159);
    }
}

void Unitree_Motor_SetData(UnitreeMotor *_motor, float Pos, float T, float W, float K_P, float K_W)
{
	_motor -> motor_send.id = _motor -> id;
	_motor -> motor_send.mode = _motor -> mode;
	_motor -> motor_send.T = T;
	_motor -> motor_send.W = W;
	_motor -> motor_send.Pos = Pos;
	_motor -> motor_send.K_P = K_P;
	_motor -> motor_send.K_W = K_W;
}

void Unitree_Motor_Cmd(UnitreeMotor *_motor)
{	
	if (_motor == 0 || _motor->huart == 0) return;
	Unitree_Motor_SendData(_motor);

	/* Yaw is on USART3.  Keep its request/response traffic entirely on
	   DMA1 stream 3 (RX) and stream 4 (TX); USART2 retains the legacy
	   blocking path for any other Unitree device. */
	if (_motor->huart->Instance == USART3)
	{
		if (_motor->dma_rx_active == 0U)
		{
			if (HAL_UARTEx_ReceiveToIdle_DMA(
					_motor->huart,
					(uint8_t *)&_motor->motor_recv.ServoData,
					sizeof(_motor->motor_recv.ServoData)) == HAL_OK)
			{
				_motor->dma_rx_active = 1U;
				if (_motor->huart->hdmarx != 0)
					__HAL_DMA_DISABLE_IT(_motor->huart->hdmarx, DMA_IT_HT);
			}
		}
		(void)HAL_UART_Transmit_DMA(
			_motor->huart,
			(uint8_t *)&_motor->motor_send.ComData,
			sizeof(_motor->motor_send.ComData));
		return;
	}

	HAL_UART_AbortReceive(_motor->huart);
	__HAL_UART_CLEAR_FLAG(_motor->huart, 
	UART_FLAG_RXNE | UART_FLAG_TC | UART_FLAG_FE | 
	UART_FLAG_ORE | UART_FLAG_IDLE | UART_FLAG_PE);
    _motor->huart->ErrorCode = HAL_UART_ERROR_NONE; 
	__HAL_UART_CLEAR_OREFLAG(_motor->huart); 	
	
    HAL_UARTEx_ReceiveToIdle(_motor->huart, (uint8_t *)&(_motor -> motor_recv.ServoData), sizeof(_motor->motor_recv.ServoData), &(_motor->rx_len), 5); 
	HAL_UART_Transmit(_motor->huart, (uint8_t *)&_motor->motor_send.ComData, sizeof(_motor->motor_send.ComData), 5);

    uint8_t *rp = (uint8_t *)&_motor->motor_recv.ServoData;
	if (rp[0] == 0xFE && rp[1] == 0xEE)
	{
		Unitree_Motor_Update(_motor, (uint8_t *)&_motor->motor_recv.ServoData);		
	}
}

void Unitree_Motor_Rece(UnitreeMotor *_motor)
{
    if (_motor == 0 || _motor->huart == 0) return;
	if (_motor->huart->Instance == USART3)
	{
		if (_motor->dma_rx_active == 0U &&
			HAL_UARTEx_ReceiveToIdle_DMA(
					_motor->huart,
					(uint8_t *)&_motor->motor_recv.ServoData,
					sizeof(_motor->motor_recv.ServoData)) == HAL_OK)
		{
			_motor->dma_rx_active = 1U;
			if (_motor->huart->hdmarx != 0)
				__HAL_DMA_DISABLE_IT(_motor->huart->hdmarx, DMA_IT_HT);
		}
		return;
	}
    HAL_UARTEx_ReceiveToIdle(_motor->huart,
        (uint8_t *)&_motor->motor_recv.ServoData,
        sizeof(_motor->motor_recv.ServoData), &_motor->rx_len, 5);
}

void Rx_Unitree_Motor_Init(UnitreeMotor *_motor)
{
	if (_motor == 0) return;
	if (_motor->p_port_ != 0)
	{
		HAL_GPIO_WritePin(_motor->p_port_, _motor->pin_, GPIO_PIN_RESET);
	}
}

void Unitree_Motor_SetPos(UnitreeMotor *_motor, float Target_Pos_Rad, float Target_Kp, float Target_Kw, float Target_w)
{
	Unitree_Motor_SetData(_motor, Target_Pos_Rad, 0, Target_w, Target_Kp, Target_Kw);
}

void Unitree_Motor_SetW(UnitreeMotor *_motor, float Target_W, float K_W)
{
	Unitree_Motor_SetData(_motor, 0, 0, Target_W, 0, K_W);
}

void Unitree_Motor_SetT(UnitreeMotor *_motor, float Target_T)
{
    Unitree_Motor_SetData(_motor, 0, Target_T, 0, 0, 0);
}
