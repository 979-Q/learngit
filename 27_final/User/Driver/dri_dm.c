#include "dri_dm.h"
#include <math.h>
#include <string.h>

#define DM_READ_TIMEOUT_MS 100U

FDCAN_RxFrame_TypeDef FDCAN1_RX = {.hcan = &hfdcan1};

FDCAN_TxFrame_TypeDef DM_8009P = 
{
	.hcan = &hfdcan1,
	.Header.Identifier = DM_8009P_CAN_ID,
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

static const DM_Motor_LimitTypedef DM_8009P_Limit =
{
    DM8009P_P_MIN, DM8009P_P_MAX,
    DM8009P_V_MIN, DM8009P_V_MAX,
    DM8009P_T_MIN, DM8009P_T_MAX,
    DM8009P_KP_MIN, DM8009P_KP_MAX,
    DM8009P_KD_MIN, DM8009P_KD_MAX
};

DM_Motor_8009P_Typedef DM_Motor_8009P =
{
    .motor_send = &DM_8009P,
    .limit = &DM_8009P_Limit,
    .id = DM_8009P_CAN_ID,
    .master_id = DM_8009P_MST_ID,
    .mode = DM_MIT_MODE
};

FDCAN_TxFrame_TypeDef DM_3507 = 
{
	.hcan = &hfdcan1,
	.Header.Identifier = DM_3507_CAN_ID,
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

static const DM_Motor_LimitTypedef DM_3507_Limit =
{
    DM3507_P_MIN, DM3507_P_MAX,
    DM3507_V_MIN, DM3507_V_MAX,
    DM3507_T_MIN, DM3507_T_MAX,
    DM3507_KP_MIN, DM3507_KP_MAX,
    DM3507_KD_MIN, DM3507_KD_MAX
};

DM_Motor_3507_Typedef DM_Motor_3507 =
{
    .motor_send = &DM_3507,
    .limit = &DM_3507_Limit,
    .id = DM_3507_CAN_ID,
    .master_id = DM_3507_MST_ID,
    .mode = DM_MIT_MODE
};

static DM_Motor_Typedef *const DM_List[] = {&DM_Motor_3507, &DM_Motor_8009P};
#define DM_COUNT (sizeof(DM_List) / sizeof(DM_List[0]))

static const uint8_t DM_Enable[8]  = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFC};
static const uint8_t DM_Disable[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFD};
static const uint8_t DM_Clear[8]   = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFB};

int float_to_uint(float x_float, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return (int) ((x_float-offset)*((float)((1<<bits)-1))/span);
}

float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}

static uint8_t DM_Valid(const DM_Motor_Typedef *_motor)
{
    return _motor && _motor->motor_send && _motor->motor_send->hcan && _motor->limit;
}

// 寄存器帧、特殊帧共用发送函数，不覆盖已打包的普通控制帧。
static uint8_t DM_Send(FDCAN_HandleTypeDef *hcan, const FDCAN_TxHeaderTypeDef *Header, const uint8_t *Data)
{
    uint8_t ret = 0U;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (HAL_FDCAN_GetTxFifoFreeLevel(hcan))
    {
        ret = (HAL_FDCAN_AddMessageToTxFifoQ(hcan, Header, Data) == HAL_OK);
    }
    __set_PRIMASK(mask);
    return ret;
}

void DM_Motor_Init(void)
{
    // FDCAN1 专用总线，标准帧进入 FIFO0，软件按 Master ID 和电机 ID 分流。
    FDCAN_FilterTypeDef Filter = {0};
    Filter.IdType = FDCAN_STANDARD_ID;
    Filter.FilterIndex = 0;
    Filter.FilterType = FDCAN_FILTER_MASK;
    Filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    Filter.FilterID1 = 0;
    Filter.FilterID2 = 0;

    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &Filter) != HAL_OK) return;
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK) return;
    if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK) return;
    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) return;

    for (uint8_t i = 0; i < DM_COUNT; i++)
    {
        if (DM_List[i]->master_id == DM_MST_ID_UNKNOWN)
        {
            DM_Motor_ReadMasterID(DM_List[i]);
        }
    }
}

void DM_Motor_ReadMasterID(DM_Motor_Typedef *_motor)
{
    /* The 3507 uses the reference project's direct MIT ID (0x04), not the
       register-based master-ID discovery used by the 8009P. */
    if (!DM_Valid(_motor) || _motor == &DM_Motor_3507 ||
        _motor->master_id != DM_MST_ID_UNKNOWN) return;

    FDCAN_TxHeaderTypeDef Header = _motor->motor_send->Header;
    Header.Identifier = 0x7FF;
    Header.DataLength = FDCAN_DLC_BYTES_4;
    uint8_t Data[4] = {(uint8_t)_motor->id, (uint8_t)(_motor->id >> 8), 0x33, 0x07};

    uint8_t sent = 0U;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t now = HAL_GetTick();
    if (_motor->master_id == DM_MST_ID_UNKNOWN &&
        (!_motor->read_flag || now - _motor->read_tick > DM_READ_TIMEOUT_MS))
    {
        sent = DM_Send(_motor->motor_send->hcan, &Header, Data);
        _motor->read_tick = now;
        _motor->read_flag = sent;
    }
    __set_PRIMASK(mask);
}

static void DM_SpecialCmd(DM_Motor_Typedef *_motor, const uint8_t *Data)
{
    if (!DM_Valid(_motor) || _motor->master_id == DM_MST_ID_UNKNOWN) return;

    FDCAN_TxHeaderTypeDef Header = _motor->motor_send->Header;
    Header.Identifier = _motor->id + _motor->mode;
    Header.DataLength = FDCAN_DLC_BYTES_8;
    _motor->cmd_valid = 0;
    (void)DM_Send(_motor->motor_send->hcan, &Header, Data);
}

void DM_Motor_Enable(DM_Motor_Typedef *_motor)
{
    DM_SpecialCmd(_motor, DM_Enable);
}

void DM_Motor_Disable(DM_Motor_Typedef *_motor)
{
    DM_SpecialCmd(_motor, DM_Disable);
}

void DM_Motor_ClearError(DM_Motor_Typedef *_motor)
{
    DM_SpecialCmd(_motor, DM_Clear);
}

// 只接受正在等待的 MST_ID 寄存器回复。反馈 ID 允许为 0，不使用任何默认值。
static uint8_t DM_ReadReply(DM_Motor_Typedef *_motor, const FDCAN_RxFrame_TypeDef *frame)
{
    const uint8_t *d = frame->Data;
    uint32_t value = (uint32_t)d[4] | ((uint32_t)d[5] << 8) |
                     ((uint32_t)d[6] << 16) | ((uint32_t)d[7] << 24);

    if (!_motor->read_flag || _motor->master_id != DM_MST_ID_UNKNOWN ||
        HAL_GetTick() - _motor->read_tick > DM_READ_TIMEOUT_MS ||
        value != frame->Header.Identifier || value >= 0x7FFU) return 0;

    for (uint8_t i = 0; i < DM_COUNT; i++)
    {
        const DM_Motor_Typedef *other = DM_List[i];
        if (other == _motor || other->motor_send->hcan != frame->hcan) continue;
        if ((value & 0xFFU) == other->id) return 0;
        if (value == other->master_id && (_motor->id & 0x0F) == (other->id & 0x0F)) return 0;
    }

    _motor->master_id = (uint16_t)value;
    _motor->read_flag = 0;
    return 1;
}

uint8_t DM_Motor_Update(DM_Motor_Typedef *_motor, const FDCAN_RxFrame_TypeDef *frame)
{
    if (!DM_Valid(_motor) || !frame || frame->hcan != _motor->motor_send->hcan) return 0;
    if (frame->Header.IdType != FDCAN_STANDARD_ID || frame->Header.RxFrameType != FDCAN_DATA_FRAME ||
        frame->Header.FDFormat != FDCAN_CLASSIC_CAN || frame->Header.DataLength != FDCAN_DLC_BYTES_8 ||
        frame->Header.Identifier > 0x7FFU) return 0;

    const uint8_t *d = frame->Data;
    if (_motor != &DM_Motor_3507 &&
        d[0] == (uint8_t)_motor->id && d[1] == (_motor->id >> 8) && d[2] == 0x33 && d[3] == 0x07)
    {
        return DM_ReadReply(_motor, frame);
    }
    if (frame->Header.Identifier != _motor->master_id ||
        (d[0] & 0x0F) != (_motor->id & 0x0F)) return 0;

    const DM_Motor_LimitTypedef *limit = _motor->limit;
    DM_Motor_RecvTypedef data = {0};
    data.id = d[0] & 0x0F;
    data.state = d[0] >> 4;
    data.p_int = ((uint16_t)d[1] << 8) | d[2];
    data.v_int = ((uint16_t)d[3] << 4) | (d[4] >> 4);
    data.t_int = ((uint16_t)(d[4] & 0x0F) << 8) | d[5];
    data.pos = uint_to_float(data.p_int, limit->P_MIN, limit->P_MAX, 16);
    data._speed = uint_to_float(data.v_int, limit->V_MIN, limit->V_MAX, 12);
    data.tor = uint_to_float(data.t_int, limit->T_MIN, limit->T_MAX, 12);
    data.T_MOS = d[6];
    data.T_Rotor = d[7];
    data.last_tick = HAL_GetTick();
    data.valid = 1;

    _motor->motor_recv = data;
    _motor->pid.Pos_Current = data.pos;
    _motor->pid.Current = data._speed;
    return 1;
}

void DM_Motor_Rece(FDCAN_HandleTypeDef *hfdcan)
{
    if (hfdcan != FDCAN1_RX.hcan) return;
    uint32_t count = HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0);
    uint8_t Data[64];    // HAL 先按 DLC 读取，确认是经典 CAN 的 8 字节帧后再拷贝
    while (count--)
    {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &FDCAN1_RX.Header, Data) != HAL_OK) break;
        if (FDCAN1_RX.Header.DataLength != FDCAN_DLC_BYTES_8 ||
            FDCAN1_RX.Header.RxFrameType != FDCAN_DATA_FRAME) continue;
        memcpy(FDCAN1_RX.Data, Data, 8);
        for (uint8_t i = 0; i < DM_COUNT; i++)
        {
            if (DM_Motor_Update(DM_List[i], &FDCAN1_RX)) break;
        }
    }
}

uint8_t DM_Motor_GetFeedback(const DM_Motor_Typedef *_motor, DM_Motor_RecvTypedef *data)
{
    if (!_motor || !data) return 0;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *data = _motor->motor_recv;
    __set_PRIMASK(mask);
    return data->valid;
}

void DM_Motor_SetData(DM_Motor_Typedef *_motor, float Pos, float T, float W, float K_P, float K_W)
{
    if (!DM_Valid(_motor)) return;
    _motor->cmd_valid = 0;
    if (_motor->mode != DM_MIT_MODE || !isfinite(Pos) || !isfinite(T) || !isfinite(W) ||
        !isfinite(K_P) || !isfinite(K_W) || K_P < 0 || K_W < 0) return;

    const DM_Motor_LimitTypedef *limit = _motor->limit;
    uint16_t pos = float_to_uint(Pos, limit->P_MIN, limit->P_MAX, 16);
    uint16_t vel = float_to_uint(W, limit->V_MIN, limit->V_MAX, 12);
    uint16_t kp = float_to_uint(K_P, limit->KP_MIN, limit->KP_MAX, 12);
    uint16_t kd = float_to_uint(K_W, limit->KD_MIN, limit->KD_MAX, 12);
    uint16_t tor = float_to_uint(T, limit->T_MIN, limit->T_MAX, 12);

    if (K_P > 0 && kd == 0) return;
    // 防止极限输入与清错、使能、失能、保存零点的特殊帧重合。
    if (pos == 0xFFFF && vel == 0xFFF && kp == 0xFFF && kd == 0xFFF &&
        tor >= 0xFFB && tor <= 0xFFE) return;

    FDCAN_TxFrame_TypeDef *frame = _motor->motor_send;
    frame->Header.Identifier = _motor->id;
    frame->Header.DataLength = FDCAN_DLC_BYTES_8;
    frame->Data[0] = pos >> 8;
    frame->Data[1] = pos;
    frame->Data[2] = vel >> 4;
    frame->Data[3] = ((vel & 0x0F) << 4) | (kp >> 8);
    frame->Data[4] = kp;
    frame->Data[5] = kd >> 4;
    frame->Data[6] = ((kd & 0x0F) << 4) | (tor >> 8);
    frame->Data[7] = tor;
    _motor->cmd_valid = 1;
}

void DM_Motor_SetT(DM_Motor_Typedef *_motor, float T)
{
    DM_Motor_SetData(_motor, 0, T, 0, 0, 0);
}

void DM_Motor_SetPos(DM_Motor_Typedef *_motor, float Pos, float K_P, float K_W, float W)
{
    DM_Motor_SetData(_motor, Pos, 0, W, K_P, K_W);
}

void DM_Motor_SetW(DM_Motor_Typedef *_motor, float W, float K_W)
{
    DM_Motor_SetData(_motor, 0, 0, W, 0, K_W);
}

void DM_Motor_Cmd(DM_Motor_Typedef *_motor)
{
    if (!DM_Valid(_motor) || !_motor->cmd_valid) return;
    if (_motor->master_id == DM_MST_ID_UNKNOWN)
    {
        DM_Motor_ReadMasterID(_motor);
        return;
    }

    FDCAN_TxFrame_TypeDef *frame = _motor->motor_send;
    if (frame->Header.Identifier != _motor->id + _motor->mode) return;
    (void)DM_Send(frame->hcan, &frame->Header, frame->Data);
}
