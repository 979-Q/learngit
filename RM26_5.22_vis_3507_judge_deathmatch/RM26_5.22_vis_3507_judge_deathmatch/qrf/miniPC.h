#ifndef __MINIPC_H
#define __MINIPC_H

#include "stdint.h"
#include "stdbool.h"

void miniPC_receive_data(uint8_t* buf);
void miniPC_send_data(void);

typedef struct
{
	uint8_t header;
	uint8_t CRC8;
	float yaw_error;
	uint8_t target_status;
	uint16_t CRC16;
	bool Pass;
}MiniPc_Receive_TypeDef;

#endif
