#ifndef __REMOTE_H__
#define __REMOTE_H__

#include "main.h"

#define REMOTE_DATA_RX_LEN 144
#define REMOTE_DATAFRAME_LEN 18u // 遥控器数据帧长度

#define KEYNumber_W 0
#define KEYNumber_S 1
#define KEYNumber_A 2
#define KEYNumber_D 3
#define KEYNumber_Shift 4
#define KEYNumber_Ctrl 5
#define KEYNumber_Q 6
#define KEYNumber_E 7
#define KEYNumber_R 8
#define KEYNumber_F 9
#define KEYNumber_G 10
#define KEYNumber_Z 11
#define KEYNumber_X 12
#define KEYNumber_C 13
#define KEYNumber_V 14
#define KEYNumber_B 15
#define KEYNumber_Switch 16
#define KEYNumber_MouseLeft 17

// 按键编号定义
// W S A D Shift Ctrl Q E R F
// 0 1 2 3 4     5    6 7 8 9
// G 10 Z 11 X 12 C 13 V 14 B 15

typedef struct Remote_TypeDef
{
    int16_t ch1;    // 每个通道值范围：-660 ~ +660
    int16_t ch2;
    int16_t ch3;
    int16_t ch4;
    int16_t ch5;
    int16_t ch6;
    int16_t ch7;
    int16_t ch8;
    int16_t x;
    int16_t y;

    uint8_t switch_left;    // 左拨杆开关值（3档）
    uint8_t switch_right;   // 右拨杆开关值（3档）

    int16_t wheel;
    int16_t Remote_Wheel;

    struct
    {
        int16_t x;
        int16_t y;
        int16_t z;

        uint8_t press_left;
        uint8_t press_right;

        uint8_t jumppress_left;
        uint8_t jumppress_right;
    } mouse;

    struct
    {
/**********************************************************************************
 * 按键位定义: 15   14   13   12   11   10   9   8   7   6     5     4   3   2   1
 *            V    C    X    Z    G    F    R   E   Q  CTRL  SHIFT  D   A   S   W
************************************************************************************/
        uint16_t key_code;          // 按键编码
        uint16_t jumpkey_code;      // 按键跳变编码（单次触发）
    } keyBoard;

    struct
    {
        uint8_t ch1;
        uint8_t ch2;
        uint8_t ch3;
        uint8_t ch4;
        uint8_t ch5;
        uint8_t ch6;
        uint8_t ch7;
        uint8_t ch8;

        uint8_t W;
        uint8_t S;
        uint8_t A;
        uint8_t D;
        uint8_t Ctrl;
        uint8_t Shift;
        uint8_t Q;
        uint8_t E;
        uint8_t R;
        uint8_t F;
        uint8_t G;
        uint8_t Z;
        uint8_t X;
        uint8_t C;
        uint8_t V;
        uint8_t B;
        uint8_t Switch;
        uint8_t press_left;
    } Key;

    uint8_t Flag_Key[18];
} Remote_TypeDef;

// 按键跳变枚举
typedef enum
{
    Key_Jump_W = 0,
    Key_Jump_S,
    Key_Jump_A,
    Key_Jump_D,
    Key_Jump_Shift,
    Key_Jump_Ctrl,
    Key_Jump_Q,
    Key_Jump_E,
    Key_Jump_R,
    Key_Jump_F,
    Key_Jump_G,
    Key_Jump_Z,
    Key_Jump_X,
    Key_Jump_C,
    Key_Jump_V,
    Key_Jump_B,
} Key_Jump;

// 摇杆状态枚举
typedef enum
{
    RightSensing_Y, // 右摇杆 Y 轴
    RightSensing_X, // 右摇杆 X 轴
    LeftSensing_Y,  // 左摇杆 Y 轴
    LeftSensing_X   // 左摇杆 X 轴
} e_Sensing_State;

// 拨杆开关状态
typedef enum
{
    Left_Switch,  // 左拨杆开关
    Right_Switch  // 右拨杆开关
} e_Switch_State;

typedef enum
{
    Up = 1,      // 上
    Middle = 3,  // 中
    Down = 2     // 下
} e_Switch_Val;

typedef enum
{
    Up_r = 2,      // 上
    Middle_r = 3,  // 中
    Down_r = 1     // 下
} e_Switch_Val_right;

// 按键状态枚举
typedef enum
{
    W = 0,
    S,
    A,
    D,
    Shift,
    Ctrl,
    Q,
    E,
    R,
    F,
    G,
    Z,
    X,
    C,
    V,
    B,
    Left_up,
    Left_dowm,
    Left_mouse,
    Right_mouse,
    single_fire,
} e_Key_State;

// 鼠标状态枚举
typedef enum
{
    Mouse_X,
    Mouse_Y,
    Mouse_Left,
    Mouse_Right,
} e_Mouse_State;

// 按键滤波结构体
typedef struct
{
    int16_t Filter_NewVlaue;
    int16_t Filter_LastVlaue;
    int16_t Filter_Count;
} ButtonFilter_TypeDef;

// 射击按键滤波结构体
typedef struct
{
    int16_t Filter_NewVlaue_s;
    int16_t Filter_LastVlaue_s;
    int16_t Filter_Count_s;
} ButtonFilter_TypeDef_shoot;

// 鼠标跳变滤波结构体
typedef struct
{
    e_Mouse_State Mouse;
    int16_t Jump_NewVlaue;
    int16_t Jump_LastVlaue;
    int16_t jump_Count;
} MouseJumpFilter_TypeDef;

// 开关跳变滤波结构体
typedef struct
{
    e_Switch_State Switch;
    int16_t Jump_NewVlaue;
    int16_t Jump_LastVlaue;
    int16_t jump_Count;
} SwitchJumpFilter_TypeDef;

extern uint8_t P_uintRemote_Data_Buf[2][REMOTE_DATA_RX_LEN];
extern Remote_TypeDef P_stRemoteData_Recv;       // 遥控器接收数据变量
extern Remote_TypeDef P_stRemoteData_Recv_Last;
extern uint8_t P_Remote_Data_Buf[REMOTE_DATA_RX_LEN];
extern uint8_t P_Remote_Data_Buf1[REMOTE_DATA_RX_LEN];

void fnRemote_RawDataDecode(Remote_TypeDef* st_data, uint8_t* sz_recvdata);
int16_t fnRemote_GetSensingVal(e_Sensing_State state);
uint8_t fnRemote_GetSwitchVal(e_Switch_State state);
uint8_t fnRemote_MouseCheckPush(e_Mouse_State state);
uint8_t fnRemote_GetMouseVal(e_Mouse_State state);
uint8_t Key_Jump_Flag_Get(Remote_TypeDef* st_data, uint8_t Key_Number, uint8_t Jump_Max); // 获取按键跳变值
void KeyboardReceive(void);
void KeyboardReceive_A(void);
void KeyboardReceive_S(void);
void KeyboardReceive_W(void);
void KeyboardReceive_D(void);
void Remote_MouseJumpVal_Dete(Remote_TypeDef* st_data, Remote_TypeDef* st_data_last, e_Mouse_State state);
void Key_Jumping(float Key, float Key_flag);

#endif
