#include "miniPC.h"
#include "usbd_cdc_if.h"
#include "crc.h"
#include "stdbool.h"

float minipc_receData[10] = {0};

typedef union
{
	uint8_t u8[4];
	uint16_t u16[2];
	uint32_t u32;
	int32_t L;
	float F;
}COMData32;

COMData32 miniPC_receData;


extern const unsigned char CRC8_INIT;
uint8_t miniPC_receData_Buffer[9] = {0};
MiniPc_Receive_TypeDef MiniPc_ReceiveData;
void miniPC_receive_data(uint8_t* buf)
{
  memcpy(&miniPC_receData_Buffer, buf, 9);
	MiniPc_ReceiveData.header = miniPC_receData_Buffer[0];
	MiniPc_ReceiveData.CRC8 = miniPC_receData_Buffer[1];
	memcpy(&MiniPc_ReceiveData.yaw_error, &miniPC_receData_Buffer[2], 4);
	MiniPc_ReceiveData.target_status = miniPC_receData_Buffer[6];
	memcpy(&MiniPc_ReceiveData.CRC16, &miniPC_receData_Buffer[7], 2);
	
	if(  MiniPc_ReceiveData.header != 0xA5
		|| MiniPc_ReceiveData.CRC8 != crc8_core(&MiniPc_ReceiveData.header, 2, CRC8_INIT)
	  || MiniPc_ReceiveData.CRC16 != crc16_core(&MiniPc_ReceiveData.CRC8, 6, 0xFFFF))
	{
    MiniPc_ReceiveData.Pass = 0;
	}
	else
	{
		MiniPc_ReceiveData.Pass = 1;
	}
}


typedef struct __packed
{
    uint8_t header;
    uint8_t mode;
    uint8_t CRC8;
    uint8_t status;
    uint8_t number;
    uint8_t dune;
    uint16_t CRC16;
}CarData;

CarData miniPC_sendData;


uint8_t Send_Data[8] = {0};
bool transmit_result = 0;
void miniPC_send_data(void)
{	
	miniPC_sendData.header = 0xA5;
	miniPC_sendData.mode = 0x01;
	miniPC_sendData.CRC8 = crc8_core(&miniPC_sendData.header, 2, CRC8_INIT);
		
	miniPC_sendData.status = 1;
	miniPC_sendData.number = 1;
	miniPC_sendData.dune = 0;

	miniPC_sendData.CRC16 = crc16_core(&miniPC_sendData.header, 6, 0xFFFF);
	
	Send_Data[0] = miniPC_sendData.header;
	Send_Data[1] = miniPC_sendData.mode;
	Send_Data[2] = miniPC_sendData.CRC8;
	Send_Data[3] = miniPC_sendData.status;
	Send_Data[4] = miniPC_sendData.number;
	Send_Data[5] = miniPC_sendData.dune;
	memcpy(&Send_Data[6], &miniPC_sendData.CRC16, 2);
	
	transmit_result = CDC_Transmit_HS(Send_Data, 8);
}

