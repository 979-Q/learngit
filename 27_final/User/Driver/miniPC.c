#include "miniPC.h"
#include "CRC8_CRC16.h"
#include "usbd_cdc_if.h"
#include <string.h>

extern const uint8_t LAB_CRC8_INIT;
extern uint8_t current_mark_number;
extern uint8_t current_mark_target;
extern bool init_flag;

/* 
 * MCU接收miniPC的数据
 * Byte 0: header
 * Byte 1: CRC8
 * Byte 2: status
 * Byte 3~6: yaw_error
 * Byte 7: target
 * Byte 8~9: CRC16
 */
uint8_t Mcu_Rece_Data_Buffer[10] = {0};
Mcu_Rece Mcu_ReceData;


/*
 * miniPC接收MCU的数据
 * Byte 0: header
 * Byte 1: CRC8
 * Byte 2: mode
 * Byte 3: number
 * Byte 4: target
 * Byte 5: reserved
 * Byte 6~7: CRC16
 */
miniPC_Rece miniPC_ReceData;
uint8_t miniPC_Rece_Data_Buffer[8] = {0};
uint8_t miniPC_Rece_TransmitResult = 0;

void Mcu_Receive_data(const uint8_t* buf, uint32_t len)
{
    if (buf == NULL || len < sizeof(Mcu_Rece_Data_Buffer))
    {
        Mcu_ReceData.Pass = 0;
        return;
    }
    memcpy(Mcu_Rece_Data_Buffer, buf, 10);

    Mcu_ReceData.header = Mcu_Rece_Data_Buffer[0];
    Mcu_ReceData.CRC8 = Mcu_Rece_Data_Buffer[1];
    Mcu_ReceData.status = Mcu_Rece_Data_Buffer[2];

    memcpy
    (
        &Mcu_ReceData.yaw_error,
        &Mcu_Rece_Data_Buffer[3],
        4
    );

    Mcu_ReceData.target = Mcu_Rece_Data_Buffer[7];

    memcpy
    (
        &Mcu_ReceData.CRC16,
        &Mcu_Rece_Data_Buffer[8],
        2
    );

    if
    (
        Mcu_ReceData.header != 0xA5
        || Mcu_ReceData.CRC8 !=get_CRC8_check_sum(&Mcu_ReceData.header, 1, LAB_CRC8_INIT)
        || Mcu_ReceData.CRC16 !=get_CRC16_check_sum(&Mcu_Rece_Data_Buffer[0], 8, 0xFFFF)
    )
    {
        Mcu_ReceData.Pass = 0;
    }
    else
    {
        Mcu_ReceData.Pass = 1;
        if (Mcu_ReceData.target <= 5U)
        {
            current_mark_target = Mcu_ReceData.target;
        }
    }
}

void miniPC_Rece_Data(void)
{
    miniPC_ReceData.header = 0xA5;

    /*
     * mode:
     * 0 - 初始化
     * 1 - 跟踪
     * 2 - 标定
     */
    miniPC_ReceData.mode = init_flag ? 1U : 0U;

    /*
     * 第几发镖
     */
    /* Report which mark angle is currently being used: mark1..mark4 -> 1..4. */
    miniPC_ReceData.number = current_mark_number;

    /*
     * target:
     * 0 - 初始化
     * 1 - 跟随目标移动
     * 2 - 标定
     * 3 - 前哨
     * 4 - 固定
     * 5 - 随固
     */
    miniPC_ReceData.target = current_mark_target;
    Mcu_ReceData.target = miniPC_ReceData.target;

    miniPC_ReceData.reserved = 0;

    /*
     * CRC8校验header
     */
    miniPC_ReceData.CRC8 = get_CRC8_check_sum(&miniPC_ReceData.header, 1, LAB_CRC8_INIT);

    miniPC_Rece_Data_Buffer[0] = miniPC_ReceData.header;
    miniPC_Rece_Data_Buffer[1] = miniPC_ReceData.CRC8;
    miniPC_Rece_Data_Buffer[2] = miniPC_ReceData.mode;
    miniPC_Rece_Data_Buffer[3] = miniPC_ReceData.number;
    miniPC_Rece_Data_Buffer[4] = miniPC_ReceData.target;
    miniPC_Rece_Data_Buffer[5] = miniPC_ReceData.reserved;

    /*
     * CRC16校验前6个字节
     */
    miniPC_ReceData.CRC16 = get_CRC16_check_sum(&miniPC_Rece_Data_Buffer[0], 6, 0xFFFF);

    memcpy(&miniPC_Rece_Data_Buffer[6],&miniPC_ReceData.CRC16,2);

    miniPC_Rece_TransmitResult = CDC_Transmit_HS(miniPC_Rece_Data_Buffer,8);
}
