#include "usart_bsp.h"
#include "usart.h"
volatile uint32_t last_dma_counter = 0;
#include "dma.h"
#include "DBUS.h"
#include "main.h"
#include "string.h"
#include "judge.h"



int hz10,hz11;
#define DATA_LEN 128
uint8_t RawData_Buff[2][DATA_LEN];

void usart5_int(void){	
	HAL_UART_Receive_DMA(&huart5,P_uintRemote_Data_Buf[0], REMOTE_DATA_RX_LEN);
	__HAL_UART_ENABLE_IT(&huart5, UART_IT_RXNE);  
  __HAL_UART_ENABLE_IT(&huart5, UART_IT_IDLE); 
}


void USART5_Receive(void)
{
    if( __HAL_UART_GET_FLAG(&huart5, UART_FLAG_IDLE) !=RESET )
    {
			  __HAL_UART_CLEAR_IDLEFLAG(&huart5); 
        HAL_UART_DMAStop(&huart5);   
        uint16_t receivedLen = REMOTE_DATA_RX_LEN - __HAL_DMA_GET_COUNTER(huart5.hdmarx); 		
        memcpy(P_uintRemote_Data_Buf[1],P_uintRemote_Data_Buf[0] , receivedLen);   
				memcpy(P_Remote_Data_Buf,P_uintRemote_Data_Buf[0] , receivedLen);   				
        HAL_UART_Receive_DMA(&huart5,P_uintRemote_Data_Buf[0], REMOTE_DATA_RX_LEN);
				fnRemote_RawDataDecode(&P_stRemoteData_Recv,P_Remote_Data_Buf);
		   
		}
   // hz10++;
	 
}

void usart1_int(void)
{
	HAL_UART_Receive_DMA(&huart1,P_uintRemote_Data_Buf[0], REMOTE_DATA_RX_LEN);
	__HAL_UART_ENABLE_IT(&huart1, UART_IT_RXNE);  
  __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE); 
}

   

int this_time_rx_len = 0;
void USART1_Receive(void)
{
	if( __HAL_UART_GET_FLAG(&huart1, UART_FLAG_IDLE) !=RESET )
	{
		__HAL_UART_CLEAR_IDLEFLAG(&huart1);
		HAL_UART_DMAStop(&huart1);
		
		this_time_rx_len = JUDGE_RX_BUF_LENGHT - __HAL_DMA_GET_COUNTER(huart1.hdmarx);
		memcpy(P_ucJudgeDataBuffer_temp, P_ucJudgeDataBuffer, this_time_rx_len);
		RM_Judge_DataEnqueue((unsigned char *)P_ucJudgeDataBuffer_temp, &P_stJudgeDataArrayListBuff, this_time_rx_len);
		HAL_UARTEx_ReceiveToIdle_DMA(&huart1, P_ucJudgeDataBuffer, JUDGE_RX_BUF_LENGHT);	
		
	}
}


