#include "remote.h"

#define MOUSE_CLEARSHACK_TIME 600 // 鼠标消抖时间

uint8_t P_Remote_Data_Buf[REMOTE_DATA_RX_LEN];
uint8_t P_Remote_Data_Buf1[REMOTE_DATA_RX_LEN];
uint8_t P_uintRemote_Data_Buf[2][REMOTE_DATA_RX_LEN]; // 遥控器接收数据缓存
Remote_TypeDef P_stRemoteData_Recv;      // 遥控器接收数据变量
Remote_TypeDef P_stRemoteData_Recv_Last; // 上一次遥控器数据
uint16_t Key_temp;

// 原始数据解码
void fnRemote_RawDataDecode(Remote_TypeDef* st_data, uint8_t* sz_recvdata)
{
    // 记录上一次遥控器数据，用于按键跳变检测
    P_stRemoteData_Recv_Last = P_stRemoteData_Recv;

    st_data->ch1 = ((sz_recvdata[1] | sz_recvdata[2] << 8) & 0x7ff) - 1024;
    st_data->ch2 = ((sz_recvdata[2] >> 3 | sz_recvdata[3] << 5) & 0x7ff) - 1024;
    st_data->ch3 = ((sz_recvdata[3] >> 6 | sz_recvdata[4] << 2 | sz_recvdata[5] << 10) & 0x7ff) - 1024;
    st_data->ch4 = ((sz_recvdata[5] >> 1 | sz_recvdata[6] << 7) & 0x7ff) - 1024;
    st_data->ch5 = ((sz_recvdata[6] >> 4 | sz_recvdata[7] << 4) & 0x7ff);
    st_data->ch6 = ((sz_recvdata[7] >> 7 | sz_recvdata[8] << 1 | sz_recvdata[9] << 9) & 0x7ff);
    st_data->ch7 = ((sz_recvdata[9] >> 2 | sz_recvdata[10] << 6) & 0x7ff);
    st_data->ch8 = ((sz_recvdata[10] >> 5 | sz_recvdata[11] << 3) & 0x7ff);
}

// 遥控器获取摇杆值
int16_t fnRemote_GetSensingVal(e_Sensing_State state)
{
    switch (state)
    {
    case RightSensing_X:
        return P_stRemoteData_Recv.ch1;

    case RightSensing_Y:
        return P_stRemoteData_Recv.ch2;

    case LeftSensing_X:
        return P_stRemoteData_Recv.ch3;

    case LeftSensing_Y:
        return P_stRemoteData_Recv.ch4;

    default:
        return -1;
    }
}

// 遥控器获取开关值
uint8_t fnRemote_GetSwitchVal(e_Switch_State state)
{
    if (state == Left_Switch)
    {
        return P_stRemoteData_Recv.switch_left;
    }
    else if (state == Right_Switch)
    {
        return P_stRemoteData_Recv.switch_right;
    }
    else
    {
        return 0;
    }
}

// 获取鼠标值
uint8_t fnRemote_GetMouseVal(e_Mouse_State state)
{
    switch (state)
    {
    case Mouse_X:
    {
        return P_stRemoteData_Recv.mouse.x;
    }
    case Mouse_Y:
    {
        return P_stRemoteData_Recv.mouse.y;
    }

    default:
        return 0;
    }
}

// 检测鼠标是否被按下
uint8_t fnRemote_MouseCheckPush(e_Mouse_State state)
{
    switch (state)
    {
    case Mouse_Left:
    {
        return P_stRemoteData_Recv.mouse.press_left;
    }
    case Mouse_Right:
    {
        return P_stRemoteData_Recv.mouse.press_right;
    }

    default:
        return 0;
    }
}

// 检测按键是否被按下
// 鼠标跳变检测
// 跳变值检测函数
void Remote_MouseJumpVal_Dete(Remote_TypeDef* st_data, Remote_TypeDef* st_data_last, e_Mouse_State state)
{
    fnRemote_MouseCheckPush(state);
    static uint16_t time_count[2];

    if (time_count[0]++ >= MOUSE_CLEARSHACK_TIME) // 超过鼠标消抖时间
    {
        switch (state)
        {
        case Mouse_Left:
        {
            if ((st_data->mouse.press_left) && (!(st_data_last->mouse.press_left)))
            {
                st_data->mouse.jumppress_left = 1;
                time_count[0] = 0;
            }
            else
            {
                st_data->mouse.jumppress_left = 0;
            }
        }
        case Mouse_Right:
        {
            if ((st_data->mouse.press_right) && (!(st_data_last->mouse.press_right)))
            {
                st_data->mouse.jumppress_right = 1;
                time_count[0] = 0;
            }
            else
            {
                st_data->mouse.jumppress_right = 0;
            }
        }
        default:
        {
        };
        break;
        }
    }
}

// 按键消抖

// 按键滤波
uint8_t Key_Fliter(float vaule, float last_last_vaule)
{
    if (vaule == 1 && last_last_vaule == 1)
    {
        return 1;
    }
    else
    {
        return 0;
    }
}

// W S A D Shift Ctrl Q E R F
// 0 1 2 3 4  5    6 7 8 9
// G 10 Z 11 X 12 C 13 V 14 B 15

// 判断按键是否执行
uint8_t key_jump_flag(uint8_t* Key_Check, uint8_t Key_Vaule_Fliter)
{
    uint8_t key_return;
    if (*Key_Check == 1 && Key_Vaule_Fliter == 0)
        *Key_Check = 0;
    if (*Key_Check == 0 && Key_Vaule_Fliter == 1)
    {
        *Key_Check = 1;
        Key_Vaule_Fliter = 1;
        key_return = 1;
    }
    else
        key_return = 0;

    return key_return;
}

// 获取按键跳变值
uint8_t Key_Jump_Flag_Get(Remote_TypeDef* st_data, uint8_t Key_Number, uint8_t Jump_Max)
{
    static uint8_t Key_Check[18]; // 按键检测值，必须加 static 防止丢失
    uint8_t Key[18] = {
        st_data->Key.W, st_data->Key.S, st_data->Key.A, st_data->Key.D, st_data->Key.Shift,
        st_data->Key.Ctrl, st_data->Key.Q, st_data->Key.E, st_data->Key.R, st_data->Key.F,
        st_data->Key.G, st_data->Key.Z, st_data->Key.X, st_data->Key.C, st_data->Key.V,
        st_data->Key.B, st_data->Key.Switch, st_data->Key.press_left
    };

    static uint8_t* Key_Flag_indicator;
    static uint8_t* Key_Fliter_indicator;
    if (Key_Number > 17) Key_Number = 17;
    Key_Flag_indicator = st_data->Flag_Key + Key_Number;
    Key_Fliter_indicator = Key + Key_Number;
    if (Jump_Max == 0)
        return key_jump_flag(&Key_Check[Key_Number], *Key_Fliter_indicator);
    *Key_Flag_indicator += key_jump_flag(&Key_Check[Key_Number], *Key_Fliter_indicator);
    if (*Key_Flag_indicator > Jump_Max) *Key_Flag_indicator = 0;
    return *Key_Flag_indicator;
}
