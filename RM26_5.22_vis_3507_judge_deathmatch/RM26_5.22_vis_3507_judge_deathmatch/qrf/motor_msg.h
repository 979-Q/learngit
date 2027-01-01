#ifndef __MOTOR_MSG
#define __MOTOR_MSG

#include "main.h"

#include "stdint.h"
#include "pid.h"
#include "crc.h"
#include "tim.h"
#include "stdbool.h"

/* ch5(left 1) up:bow    down:yaw   */
/* ch8(right 1) up:353(MANUAL)   down:1694(FULLAUTO) */   
#define speed 0.02f

#define safety_angle 67.8604-5.06528
//#define grab_angle 13.5f   //13.0
#define grab_angle 12.5f   //13.0

#define forward_angle 7.7f
//#define retreat_safety_angle 67.8604-15.06528
#define retreat_safety_angle 60.f


#define engage_maximum_current -9000.0f
#define dis_engage_rotate_speed -4000.0f
#define lower_dis_engage_rotate_speed -199.0f

#define yaw_left_limit 1.1175f
#define yaw_right_limit 3.1646f

#define locked_area 5.5f
#define yaw_pre_angle 1.67326189f

#define yaw_swing_speed 0.00035f



#pragma pack(1)

typedef enum
{
	SAFE,
	UNSAFE
}SAFETY_enum;

typedef enum
{
	UNSAFE_BACK,
	UNSAFE_FRONT,
	TOTAL_SAFE,
	UNSAFE_MANUAL
}UNSAFE_enum;

typedef enum
{
	WTF,
	NOWHERE,
	MAIN_PROG,
	SUDDEN_PROG,
	UNSAFE_PROG,
	YAW_SWING_PROG,
	YAW_AIMING_PROG
}where_is_prog_enum;

typedef union
{
	int32_t L;
	uint8_t u8[4];
	uint16_t u16[2];
	uint32_t u32;
	float F;
}COMData32;


typedef struct  
{
	unsigned char start[2];
	unsigned char motorID; 
	unsigned char reserved;
	
}COMHead;


typedef struct
{
  uint8_t none[8];

}LowHzmotorCmd;

typedef struct
{
	uint8_t mode;
	uint8_t ModifyBit;
	uint8_t ReadBit;
	uint8_t reserved;
	
	COMData32 Modify;

	int16_t T; //期望输出力矩 x256, 7+8
	int16_t W; //期望关节速度 x128, 8+7
	int32_t Pos; // 期望关节位置 x16384/6.2832,14bits
	
	int16_t K_P; //关节刚度系数 x2048, 4+11
	int16_t K_W;
	
	uint8_t LowHzMotorCmdIndex;	
	uint8_t LowHzMotorCmdByte;
	
	COMData32 Res[1];
	
}MasterComdV3;


typedef struct
{
	COMHead head;
	MasterComdV3 Mdata;
	COMData32 CRC32;
	
}MasterComdDataV3;


typedef struct
{
	uint8_t mode;
	uint8_t ReadBit;
	int8_t Temp;
	uint8_t MError;
	
	COMData32 Read;
	int16_t T;
	
	int16_t W;
	float LW;
	
	int16_t W2;
	float LW2;
	
	int16_t Acc;
	int16_t OutAcc;
	
	int32_t Pos;
	int32_t Pos2;
	
	int16_t gyro[3];
	int16_t acc[3];
	
	int16_t Fgyro[3];
	int16_t Facc[3];
	int16_t Fmag[3];
	uint8_t Ftemp;
	
	int16_t Force16;  //力传感器高16位
	int8_t Force8; //力传感器低8位
	
	uint8_t FError;
	
	int8_t Res[1];

}ServoComdV3;

typedef struct
{
//	uint8_t reserved;	
	COMHead head;
	ServoComdV3 Mdata;	
	COMData32 CRCdata;
	
} ServoComdDataV3;

#pragma pack()

typedef struct
{
	MasterComdDataV3 ComData;
	int hex_len;
	long long send_time;
	unsigned short id;
	unsigned short mode;
	
	float T;
	float W;
	float Pos;
	float K_P;
	float K_W;
	COMData32 Res;	
	
}MOTOR_send;


typedef struct
{
	ServoComdDataV3 ServoData;
	int hex_len;
	long long resv_time;
	int correct;
	
	unsigned char motor_id;
	unsigned char mode;
	int Temp;
	unsigned char MError;
	
	float T;
	float W;
	float Pos;
	
	
	
	float footForce;
	float jointAngle;
} MOTOR_recv;


typedef struct
{	
	UART_HandleTypeDef *huart;
	
	uint8_t id, mode;
	GPIO_TypeDef *p_port_;
	uint16_t pin_;
	MOTOR_send motor_send;
	MOTOR_recv motor_recv;
	float ang_bias_;
	Pid_InitTypeDef pid;
	uint8_t first_flag;
	float zero_angle;
	float Rel_angle;
	float Target_angle;
	float Target_w;
	uint32_t jlink;
	uint32_t jlink_1;
	uint32_t jlink_2;
	uint32_t jlink_3;
	float degree_angle;
	uint16_t rx_len;
	uint16_t recv_first_flag;
}UnitreeMotor;

void UnitreeMotor_Init(UnitreeMotor *_motor, UART_HandleTypeDef *_p_huart, uint8_t id, uint8_t _mode, float _ang_bias);
int UnitreeMotor_SendData(UnitreeMotor *_motor);
void UnitreeMotor_Update(UnitreeMotor *_motor, uint8_t *pData);
void Rx_UnitreeMotor_Init(UnitreeMotor *_motor);
void UnitreeMotor_SetMotorData(UnitreeMotor *_motor, float Pos, float T, float W, float K_P, float K_W);
void UnitreeMotor_Ctrl(UnitreeMotor *_motor);
void UnitreeMotor_Rece(UnitreeMotor *_motor);
void UnitreeMotor_SetMotorT(UnitreeMotor *_motor, float _T);
void UnitreeMotor_SetMotorPos(UnitreeMotor *_motor, float Target_Pos_Rad, float Target_Kp, float Target_Kw, float Target_w);
void UnitreeMotor_SetMotorW(UnitreeMotor *_motor, float Target_W, float K_W);
void A1_BOW_Ctrl(void *pvParameters);
void A1_YAW_Ctrl(void *pvParameters);
void A1_BOW_SHUTDOWN(void);
void A1_YAW_SHUTDOWN(void);
uint32_t crc32_core(uint32_t *ptr, uint32_t len);
void YAW_Swing(void *pvParameters);
void BOW_FullAuto(void *pvParameters);
void engage(void);
void dis_engage(void);
void Yaw_AimLock(void *pvParameters);
void ALL_Ctrl(void *pvParameters);

extern UnitreeMotor motor_YAW;
extern UnitreeMotor motor_BOW;
extern SAFETY_enum BOW_SAFETY;




#endif

