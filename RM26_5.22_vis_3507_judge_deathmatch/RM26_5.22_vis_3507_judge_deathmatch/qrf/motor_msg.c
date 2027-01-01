#include "motor_msg.h"
#include "cmsis_os.h"
#include "DBUS.h"
#include "stdlib.h"
#include "motor.h"
#include "kalman.h"
#include "miniPC.h"
#include "bsp_dwt.h"

extern MiniPc_Receive_TypeDef MiniPc_ReceiveData;

UnitreeMotor motor_YAW;
UnitreeMotor motor_BOW;
#define _Pi 3.14159

float current_shaft_pos;
uint8_t first_engage_flag = 0;
uint8_t first_dis_engage_flag = 0;

uint8_t light_door_cmd;

uint8_t first_entry_disengage_flag = 0;
uint32_t dis_engage_counter = 0;
extern uint8_t exti_cmd;
uint8_t where_is_trigger = 9;
extern uint8_t times;
uint16_t engage_times = 0;
uint8_t engage_stop_flag = 0;

uint8_t motor_2006_dead_flag = 0;
uint16_t motor_2006_dead_counter = 0;
void engage(void)
{
	where_is_trigger = 10;
	exti_cmd = 0;
	first_dis_engage_flag = 0;
	first_entry_disengage_flag = 0;
	dis_engage_counter = 0;
	light_door_cmd = 1;
	first_dis_engage_flag = 0;
	
	if(first_engage_flag == 0)
	{
		current_shaft_pos = Motor_2.Motor.shaft_angle;
		first_engage_flag ++;
		first_dis_engage_flag = 0;
	}
	
	if(engage_stop_flag == 0)
	{
		  engage_times ++;
		  if(engage_times > 33)
			{
				engage_stop_flag = 1;
				engage_times = 0;
			}
			FDCAN_Motor2.Header.Identifier = 0x200;
			
			FDCAN_Motor2.Data[2] = (uint8_t)((int32_t)(engage_maximum_current) >> 8);
			FDCAN_Motor2.Data[3] = (uint8_t)((int32_t)(engage_maximum_current));		
	}
	
	else
	{
			FDCAN_Motor2.Data[2] = 0;
			FDCAN_Motor2.Data[3] = 0;				
	}	
}

uint8_t last_time_read_pin = 9;
uint8_t this_time_read_pin;
void dis_engage(void)
{	
	if(motor_2006_dead_counter > 10)
		motor_2006_dead_flag = 1;
	
	engage_stop_flag = 0;
	light_door_cmd = 1;		
	if(first_engage_flag == 1)
	{
		first_engage_flag = 0;
	}
	
	
	
if(motor_2006_dead_flag == 0)
{
	if(first_entry_disengage_flag == 0 && times > 4)
	{			
		if(first_dis_engage_flag == 0 || first_dis_engage_flag == 1)
		{
		 where_is_trigger = 1;
		 Pid_SetMotor(&Motor_2.Pid, 0, 0, 0, 22.0, 0, 0);
		 Pid_SetMotorLimit(&Motor_2.Pid, 0, 0, 0, 0, 0, 8000.0);
		
		 Pid_SingleCircle_Calc(&Motor_2.Pid, dis_engage_rotate_speed);
		 FDCAN_Motor2.Data[2] = (uint8_t)((int32_t)(Motor_2.Pid.Total_Out) >> 8);
		 FDCAN_Motor2.Data[3] = (uint8_t)((int32_t)(Motor_2.Pid.Total_Out));		  		
		}
		
		if(first_dis_engage_flag >= 2)
		{
		 where_is_trigger = 2;
		 Pid_SetMotor(&Motor_2.Pid, 0, 0, 0, 9.0, 0, 1.0);
		 Pid_SetMotorLimit(&Motor_2.Pid, 0, 0, 0, 0, 0, 7000.0);
		
		 Pid_SingleCircle_Calc(&Motor_2.Pid, 0.0);
		 FDCAN_Motor2.Data[2] = (uint8_t)((int32_t)(Motor_2.Pid.Total_Out) >> 8);
		 FDCAN_Motor2.Data[3] = (uint8_t)((int32_t)(Motor_2.Pid.Total_Out));
     dis_engage_counter ++;
     if(dis_engage_counter > 600)
		 {
			 first_entry_disengage_flag = 1;	
			 dis_engage_counter = 0;
		 }
     		 
		}		
  }
	
	else
	{	 
    FDCAN_Motor2.Data[2] = 0;
	  FDCAN_Motor2.Data[3] = 0;		  				 	 		
	}
}

if(motor_2006_dead_flag == 1)
{
	if(first_entry_disengage_flag == 0 && times > 4)
	{
		if(first_dis_engage_flag == 0 || first_dis_engage_flag == 1)
		{
			FDCAN_Motor2.Header.Identifier = 0x200;
			
			FDCAN_Motor2.Data[2] = (uint8_t)((int32_t)(lower_dis_engage_rotate_speed) >> 8);
			FDCAN_Motor2.Data[3] = (uint8_t)((int32_t)(lower_dis_engage_rotate_speed));		       
		}
		
		if(first_dis_engage_flag >= 2)
		{
			FDCAN_Motor2.Header.Identifier = 0x200;
			
			FDCAN_Motor2.Data[2] = 0;
			FDCAN_Motor2.Data[3] = 0;		       
			
		}				
	}
}

}


static float AbsLimit(float _num, float _limit)
{
    if (_num > _limit)
    {
        _num = _limit;
    }
    else if (_num < -_limit)
    {
        _num = -_limit;
    }
    return _num;
}


uint32_t crc32_core(uint32_t *ptr, uint32_t len) 
{ 
    uint32_t xbit = 0; 
    uint32_t data = 0; 
    uint32_t CRC32 = 0xFFFFFFFF; 
    const uint32_t dwPolynomial = 0x04c11db7; 
    for (uint32_t i = 0; i < len; i++) 
    { 
        xbit = 1 << 31; 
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
void UnitreeMotor_Init(UnitreeMotor *_motor, UART_HandleTypeDef *_p_huart, uint8_t id, uint8_t _mode, float _ang_bias)
{
	_motor -> huart =  _p_huart;
	_motor -> id = id;
	_motor -> mode = _mode;
	_motor -> ang_bias_ = _ang_bias;
	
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
	
}

int UnitreeMotor_SendData(UnitreeMotor *_motor)
{
	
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
//  HAL_CRC_Calculate(&hcrc, (uint32_t *)&_motor -> motor_send.ComData, 7);
	return 0;
}



/////////////////////////////up tx  HAL_CRC_Calculate(&hcrc, (uint32_t *)(pData), 18))

/////////////////////////////down rx
void UnitreeMotor_Update(UnitreeMotor *_motor, uint8_t *pData)
{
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

void Rx_UnitreeMotor_Init(UnitreeMotor *_motor)
{
	HAL_GPIO_WritePin(GPIOD, GPIO_PIN_4, GPIO_PIN_RESET);
}



////////////////////////////all

void UnitreeMotor_SetMotorData(UnitreeMotor *_motor, float Pos, float T, float W, float K_P, float K_W)
{
	_motor -> motor_send.id = _motor -> id;
	_motor -> motor_send.mode = _motor -> mode;
	_motor -> motor_send.T = T;
	_motor -> motor_send.W = W;
	_motor -> motor_send.Pos = Pos;
	_motor -> motor_send.K_P = K_P;
	_motor -> motor_send.K_W = K_W;
	
}
 

//uint16_t rxlen = 0;
void UnitreeMotor_Ctrl(UnitreeMotor *_motor)
{	
//   vTaskSuspendAll();
//	xSemaphoreTake(uart_mutex, portMAX_DELAY);
	
//  HAL_UARTEx_ReceiveToIdle_IT(_motor->huart, (uint8_t *)&(_motor -> motor_recv.ServoData), sizeof(_motor->motor_recv.ServoData)); 
	
	UnitreeMotor_SendData(_motor);
//	HAL_GPIO_WritePin(_motor -> p_port_, _motor -> pin_, GPIO_PIN_SET);
	
	
//	HAL_NVIC_DisableIRQ(USART3_IRQn);
//	HAL_NVIC_DisableIRQ(USART2_IRQn); 
	
	HAL_UART_AbortReceive(_motor->huart);
	__HAL_UART_CLEAR_FLAG(_motor->huart, 
	UART_FLAG_RXNE | UART_FLAG_TC | UART_FLAG_FE | 
	UART_FLAG_ORE | UART_FLAG_IDLE | UART_FLAG_PE);
  _motor->huart->ErrorCode = HAL_UART_ERROR_NONE; 
	__HAL_UART_CLEAR_OREFLAG(_motor->huart); 	
	
  HAL_UARTEx_ReceiveToIdle(_motor->huart, (uint8_t *)&(_motor -> motor_recv.ServoData), sizeof(_motor->motor_recv.ServoData), &(_motor->rx_len), 5); 
//  HAL_UARTEx_ReceiveToIdle_IT(_motor->huart, (uint8_t *)&(_motor -> motor_recv.ServoData), sizeof(_motor->motor_recv.ServoData)); 

	HAL_UART_Transmit(_motor->huart, (uint8_t *)&_motor->motor_send.ComData, sizeof(_motor->motor_send.ComData), 5);
//  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);
//	HAL_UART_Receive_DMA(_motor->huart, (uint8_t *)&_motor->motor_recv.ServoData, sizeof(_motor->motor_recv.ServoData));
//  HAL_UARTEx_ReceiveToIdle_IT(_motor->huart, (uint8_t *)&(_motor -> motor_recv.ServoData), sizeof(_motor->motor_recv.ServoData)); 
//  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);
//  HAL_UARTEx_ReceiveToIdle(_motor->huart, (uint8_t *)&(_motor -> motor_recv.ServoData), sizeof(_motor->motor_recv.ServoData), &(_motor->rx_len), 10); 

	uint8_t *rp = (uint8_t *)&_motor->motor_recv.ServoData;
	if (rp[0] == 0xFE && rp[1] == 0xEE)
	{
		UnitreeMotor_Update(_motor, (uint8_t *)&_motor->motor_recv.ServoData);		
	}
//	xTaskResumeAll();
//	xSemaphoreGive(uart_mutex);
}


void UnitreeMotor_SetMotorT(UnitreeMotor *_motor, float _T)
{
//    UnitreeMotor_SetMotorData(_motor, 0, AbsLimit(_T, 30.f) / 9.1f, 0, 0, 0.8f);
	
	  UnitreeMotor_SetMotorData(_motor, 0, AbsLimit(_T, 30.f) / 9.1f, 0, 0, 0);
	  
}

void UnitreeMotor_SetMotorPos(UnitreeMotor *_motor, float Target_Pos_Rad, float Target_Kp, float Target_Kw, float Target_w)
{
	UnitreeMotor_SetMotorData(_motor, Target_Pos_Rad, 0, Target_w, Target_Kp, Target_Kw);
}

void UnitreeMotor_SetMotorW(UnitreeMotor *_motor, float Target_W, float K_W)
{
	UnitreeMotor_SetMotorData(_motor, 0, 0, Target_W, 0, K_W);
}


void A1_BOW_SHUTDOWN(void)
{
	UnitreeMotor_SetMotorT(&motor_BOW, 0);
}

void A1_YAW_SHUTDOWN(void)
{
	UnitreeMotor_SetMotorT(&motor_YAW, 0);
}



float last = 0;
uint32_t bow_first_time = 0;
extern uint8_t start_flag;
double BOW_Target = 0;
extern double last_angle;
uint32_t BOW_lastWakeTime = 0;

void A1_BOW_Ctrl(void *pvParameters)
{
	BOW_lastWakeTime = osKernelSysTick();
  Pid_SetMotor(&motor_BOW.pid, 1, 0, 0, 0.1, 0, 0.05);
  Pid_SetMotorLimit(&motor_BOW.pid, 0, 0, 10, 0, 0, 0.12);
	Kalman_Set(&kalman_Bow);
	for(;;)
	{
//  	uint32_t BOW_lastWakeTime = osKernelSysTick();
		
		
    
		if(P_stRemoteData_Recv.ch3 > 300 && P_stRemoteData_Recv.ch3 < 700)
		{
			motor_BOW.Target_angle -= 0.02f;
			
		}
	
		if(P_stRemoteData_Recv.ch3 < -300 && P_stRemoteData_Recv.ch3 > -700)
		{
			motor_BOW.Target_angle += 0.02f;			
		}
			
		
		if(motor_BOW.motor_recv.Pos == 0.0f && bow_first_time == 0)
		{ 
			UnitreeMotor_SetMotorW(&motor_BOW, 0, 3.0f);     	
		}
		
		else
		{
			if(bow_first_time == 0)
			{
        motor_BOW.Target_angle = motor_BOW.motor_recv.Pos;			
				bow_first_time ++;
				start_flag ++;
			}
			
			else
			{
				UnitreeMotor_SetMotorPos(&motor_BOW, motor_BOW.Target_angle, 0.05f, 1.5f, 0);
			}
		}
		
		
//		if(last_angle != motor_BOW.motor_recv.Pos)
//		{
//			counter ++;
//		}		
//		last_angle = motor_BOW.motor_recv.Pos;
		
    UnitreeMotor_Ctrl(&motor_BOW);		
    
//		Kalman_Update(&kalman_Bow, motor_BOW.motor_recv.Pos);
        
		osDelayUntil(&BOW_lastWakeTime, 1);
//		osDelay(1);		
	}
}









/************************     H-RM26      **********************/
extern uint8_t flag;
extern uint8_t start_flag;
extern uint8_t times;
extern float flag_angle;
uint8_t bow_fullauto_first_time = 0;

const float mark1 = 48.990465;  
const float mark2 = 49.500465;
const float mark3 = 48.6065;
const float mark4 = 48.850465;       //51.500


float Ctrl_Yaw_Angle = 6.298f;         
float Ctrl_Yaw_Angle_2 = 6.09f;          
float Ctrl_Yaw_Angle_3 = 6.2499f;
float Ctrl_Yaw_Angle_4 = 6.1301f; 

uint8_t temp_switch_flag = 0;

float shoot_angle = 0;
uint8_t total_times = 0;
uint8_t timer_flag = 0;
extern uint8_t exti_cmd;
uint8_t q = 0;

uint8_t MANUAL_AUTO = 0;
uint8_t exti_cmd_Light_door = 0;
uint8_t timer_flag_temp  = 0;
uint8_t first_time_in = 0;

uint8_t yaw_clock_first_time = 0;
int hz1,hz2;
float yaw_first_time = 0;
float YAW_Target = 0;

SAFETY_enum BOW_SAFETY = {SAFE};
bool fire_permission = 0;
UNSAFE_enum UNSAFE_Type = {TOTAL_SAFE};
 
uint8_t yaw_counter = 0; 

float unsafe_flag_angle;
uint8_t hatch_closed_times = 1;

bool target_locked_flag = 0;
bool hatch_closed_progFINISHED_flag = 1;
where_is_prog_enum where_is_prog = {NOWHERE};

uint32_t safe_counter = 0;
uint8_t switch_times = 1;
uint8_t sudden_main_switch_flag = 0;

uint16_t safe_stop_flag = 0;
bool down_road_has_already_wait_flag = 0;
extern uint8_t who_trigger_the_timer;
uint8_t sudden_timer_flag = 0;

extern uint8_t target_acquired_flag;
float vis_target = 0;
extern uint8_t minipc_receData[10];
float vis_kp;

uint8_t remote = 0;

uint16_t locked_times = 0;

float yaw_speed = 0;
uint8_t stage = 0;
uint8_t direct = 0;     /* 1(left) 2(right) */
uint8_t yaw_swing_first_time = 0;
uint8_t first_time_locked_flag = 0;

uint16_t times15_bug_counter = 0;
extern bool init_flag;
bool first_aimlocked_flag = 0;
float yaw_flag_angle = 0;
uint16_t locked_counter = 0;
bool first_aim_counter_flag = 0;
float aim_now_time = 0;
float aim_flag_time = 0;
extern uint8_t aiming_permission;
uint16_t waiting_3507_counter = 0;
uint8_t only_one_time_flag_plus = 0;

uint8_t lost_aimging_flag_first_counter = 0;
float aiming_time_flag_counter = 0;
float waiting_time = 0;
float yaw_aiming_now_time = 0;
uint8_t cant_locked_flag = 0;
float cant_locked_flag_counter = 0;
float yaw_locking_time;

void BOW_FullAuto(void *pvParameters)
{
	uint32_t BOW_FullAuto_lastWakeTime = osKernelSysTick();
	shoot_angle = mark2;
	for(;;)
	{		
//		if(MiniPc_ReceiveData.target_status == 0)
//			target_locked_flag = 0;
//		target_locked_flag = 1;
		
		/*** H-hatch state select ***/
//		 switch((P_stRemoteData_Recv.ch6))
//		 {
//			 case 353:
//			 {
//				 fire_permission = 1;
//				 break;
//			 }
//			 
//			 default:
//			 {
//				 fire_permission = 0;
//				 break;
//			 }
//		 }
		 /*** E-hatch state select ***/
		
		 if(init_flag == 0)
			 fire_permission = 0;
		 
		 
		/*** H-manual_fullauto mode select   ***/
		switch(P_stRemoteData_Recv.ch8)
		{
			case 353:  // up:MANUAL
			{
				break;
			}
			
			case 1694:
			{
				BOW_SAFETY = UNSAFE;
				UNSAFE_Type = UNSAFE_MANUAL;
				break;
			}
		}
		/*** E-manual_fullauto mode select   ***/
			
		
		
		/***   H-bow_unitree_motor init	 ***/
		if(motor_BOW.motor_recv.Pos == 0.0f && bow_fullauto_first_time == 0)
		{ 
			UnitreeMotor_SetMotorW(&motor_BOW, 0, 0.0f); 
      UnitreeMotor_Ctrl(&motor_BOW);    	
		}
		
		else
		{
			if(bow_fullauto_first_time == 0)
			{
        motor_BOW.Target_angle = motor_BOW.motor_recv.Pos;			
				bow_fullauto_first_time ++;
				start_flag ++;
//				times ++;
				if(timer_flag == 0)
				{
					clock_on(1);
					timer_flag ++;
				}
			}			
	 /***   E-bow_unitree_motor init	  ***/
			
					
			
			switch(BOW_SAFETY)
			{
				
			 /***    H-safe condition prog     ***/
			 case SAFE:
			 {
			 /***   H-fullauto (main function)   ***/
				if(bow_fullauto_first_time != 0 && fire_permission == 1 && target_locked_flag == 1 && hatch_closed_progFINISHED_flag == 1)
				{
					if(sudden_main_switch_flag == 1)
					{
						times = switch_times;
						sudden_main_switch_flag = 0;
						timer_flag = 0;
					}
					where_is_prog = MAIN_PROG; 
					hatch_closed_times = 1;
					switch(times)
					{
						case 1:
						{     
							times ++;
							break;
						}
						
						case 2:
						{
							times ++;
							break;
						}
						
						case 3:
						{
							
							motor_BOW.Target_angle += speed;
							
							/*** safety check ***/
							if(HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_14) == 1)
							{
								BOW_SAFETY = UNSAFE;
								UNSAFE_Type = UNSAFE_BACK;
								unsafe_flag_angle = motor_BOW.Target_angle;
							}
							/***************************/
							
							break;
						}
						
						case 4: //  first bullet till the end and shoot
						{
							if(motor_BOW.Target_angle < (flag_angle + mark1))
							{
								motor_BOW.Target_angle += speed;
							}
							else
							{
								motor_BOW.Target_angle = flag_angle + mark1;
							}
							if(fabs(motor_BOW.motor_recv.W) < 0.05f)
							{							
								
								if(timer_flag == 0)
								{
									timer_flag ++;
									clock_on(1);               								
								}								              				
							}
							break;
						}
						
						case 5:
						{
							engage();
							if(timer_flag_temp == 0)
							{
								clock_on(1);  
								timer_flag_temp ++;
							}
							break;
					
						}
						
						case 6:
						{
							dis_engage();
							times ++;
							timer_flag = 0;
							break;
						}
						
						/***   H-yaw angle adjust  ***/
						case 7:    
						{
						  dis_engage();
							times ++;
							break;
						}
						/***   E-yaw angle adjust  ***/
						
						case 8:      /* 2-grab */
						{
							
							dis_engage();
							timer_flag = 0;
							motor_BOW.Target_angle -= speed;
														
							break;
						}
						
						case 9:     
						{							
							safe_counter = 0;
							dis_engage();
							if(motor_BOW.Target_angle > (flag_angle - grab_angle))
							{
								motor_BOW.Target_angle -= speed;
							}							
							else
							{
								motor_BOW.Target_angle = flag_angle - grab_angle;
							}
							
							if(fabs(motor_BOW.motor_recv.Pos - (flag_angle - grab_angle)) < 0.55f)
							{							
								times ++;
							}
							break;						
						}
						
						case 10:
						{
							dis_engage();
							motor_BOW.Target_angle += speed;
							
							/*** safety check ***/
							if(HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_14) == 1)
							{
								BOW_SAFETY = UNSAFE;
								UNSAFE_Type = UNSAFE_BACK;
								unsafe_flag_angle = motor_BOW.Target_angle;
							}
							/***************************/
							
							break;
						}
						
						case 11:
						{
							dis_engage();
							if(motor_BOW.Target_angle < (flag_angle + safety_angle))
							{
								motor_BOW.Target_angle += speed;
							}
							else
							{
								motor_BOW.Target_angle = flag_angle + safety_angle;
							}
							if(fabs(motor_BOW.motor_recv.W) < 0.02f)
							{
								if(timer_flag == 0)
								{
									down_road_has_already_wait_flag = 1;
									timer_flag ++;
									clock_on(1);
									flag ++;
								}
							}
							break;						
						}
						
						case 12:
						{
							down_road_has_already_wait_flag = 0;
							dis_engage();
							timer_flag = 0;
							motor_BOW.Target_angle -= speed;	
              waiting_3507_counter ++;
							if(waiting_3507_counter > 1900 && only_one_time_flag_plus == 0)
							{
								only_one_time_flag_plus = 1;
								flag ++;
							}
							break;
						}
						
						case 13:        //still forward
						{
							waiting_3507_counter = 0;
							only_one_time_flag_plus = 0;
							if(timer_flag == 0)
							{
								locked_counter = 0;
								target_locked_flag = 0;
								timer_flag ++;
							}
							
							if(q == 0)
							{
								q ++;
							}
							
							if(motor_BOW.Target_angle > (flag_angle - grab_angle))
							{
								motor_BOW.Target_angle -= speed;
							}
							else
							{
								motor_BOW.Target_angle = flag_angle - grab_angle;
							}
							
							if(fabs(motor_BOW.motor_recv.Pos - (flag_angle - grab_angle)) < 0.55f)
							{
								times ++;
							}
							break;						
						}
						
						case 14:
						{	
							timer_flag = 0;
							
							motor_BOW.Target_angle += speed;
							timer_flag = 0;
							/*** safety check ***/
							if(HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_14) == 1)
							{
								BOW_SAFETY = UNSAFE;
								UNSAFE_Type = UNSAFE_BACK;
								unsafe_flag_angle = motor_BOW.Target_angle;
							}
							/***************************/
							
							break;
						}
						
						case 15:
						{													
							if(motor_BOW.Target_angle < (flag_angle + shoot_angle))
							{
								motor_BOW.Target_angle += speed;
							}
							else
							{
								motor_BOW.Target_angle = flag_angle + shoot_angle;
							}
							if(fabs(motor_BOW.motor_recv.W) < 0.05f)
							{
								if(timer_flag == 0)
								{								
									clock_on(1);
									timer_flag ++;														
								}							
								
							}
							break;						
						}
						
						case 16:
						{
							engage();
							if(timer_flag == 0)
							{
							 clock_on(1);
							 timer_flag ++;
							}
							break;
						}
						
						case 17:
						{
							
							q = 0;
							timer_flag = 0;
							total_times ++;
							if(total_times <= 2)
							{
								times = 7;
								if(total_times == 1)
									shoot_angle = mark3;
								if(total_times == 2)
									shoot_angle = mark4;
							}
							
							else
							{							
								times = 50;
							}
							break; 
						}
					}				
					UnitreeMotor_SetMotorPos(&motor_BOW, motor_BOW.Target_angle, 0.08f, 1.5f, 0);
					UnitreeMotor_Ctrl(&motor_BOW);
				}
			 /***  E-fullauto (main function)   ***/			

				
			 /***  H-sudden stop function  ***/
				if(((bow_fullauto_first_time != 0 && fire_permission == 0) || hatch_closed_progFINISHED_flag == 0) && aiming_permission == 0)
				{
					target_locked_flag = 0;
					if(sudden_main_switch_flag == 0)
					{
						sudden_main_switch_flag = 1;
						timer_flag = 0;
					}
					
					where_is_prog = SUDDEN_PROG; 
					switch(times)
					{
						case 1:
						case 2:
						case 3:  //while first dart going down
						{
							UnitreeMotor_SetMotorPos(&motor_BOW, motor_BOW.Target_angle, 0.08f, 1.5f, 0);
							hatch_closed_progFINISHED_flag = 1;
							break;
						}
						
						case 4:  //while first dart has not shot yet still moving
						{
							switch(hatch_closed_times)
							{
								switch_times = 3;
								case 1:
								{
									motor_BOW.Target_angle += speed;									
									times15_bug_counter ++;
									if(times15_bug_counter > 300)
										hatch_closed_times ++;
									break;
									
								}
								case 2:
								{							
                  									
									motor_BOW.Target_angle -= speed;
									times15_bug_counter = 0;												
									break;										
								}
								
								case 3:
								{
									if(motor_BOW.Target_angle > flag_angle - grab_angle)
									{
										motor_BOW.Target_angle -= speed;
									}							
									else
									{
										motor_BOW.Target_angle = flag_angle - grab_angle;
									}
									
									if(fabs(motor_BOW.motor_recv.Pos - (flag_angle - grab_angle)) < 0.45f)
									{							
										hatch_closed_times ++;
									}
									break;											
								}
								
								case 4:
								{
									NULL;
									break;										
								}									
							}
							if(hatch_closed_times != 4)
								hatch_closed_progFINISHED_flag = 0;
							else
								hatch_closed_progFINISHED_flag = 1;
							
							break;
						}
						
						case 5:  //first dart about to and going to shoot 
						case 6:
						case 7:
						{
							switch_times = 14;
							switch(hatch_closed_times)
							{								
								case 1:
								{
									engage();
									if(sudden_timer_flag == 0)
									{									
										clock_on(0);  
										sudden_timer_flag ++;
									}
									break;													
								}
								
								case 2:
								{
									dis_engage();
									hatch_closed_times ++;
									sudden_timer_flag = 0;
									break;													
								}
								
								case 3:
								{
									dis_engage();
																						
									motor_BOW.Target_angle -= speed;
																		
									break;													
								}
								
								case 4:
								{
									dis_engage();
									if(motor_BOW.Target_angle > (flag_angle - grab_angle))
									{
										motor_BOW.Target_angle -= speed;
									}							
									else
									{
										motor_BOW.Target_angle = flag_angle - grab_angle;
									}
									
									if(fabs(motor_BOW.motor_recv.Pos - (flag_angle - grab_angle)) < 0.55f)
									{							
										hatch_closed_times ++;
									}
									break;																			
								}
								
								case 5:
								{
									dis_engage();
									motor_BOW.Target_angle += speed;
									
									/*** safety check ***/
									if(HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_14) == 1)
									{
										BOW_SAFETY = UNSAFE;
										UNSAFE_Type = UNSAFE_BACK;
										unsafe_flag_angle = motor_BOW.Target_angle;
									}
									/***************************/
									
									break;													
								}
								
								case 6:
								{
									dis_engage();
									if(motor_BOW.Target_angle < (flag_angle + safety_angle))
									{
										motor_BOW.Target_angle += speed;
									}
									else
									{
										motor_BOW.Target_angle = flag_angle + safety_angle;
									}
									if(fabs(motor_BOW.motor_recv.W) < 0.02f)
									{
										if((timer_flag == 0 && down_road_has_already_wait_flag == 0) || (fire_permission == 1 && timer_flag == 0))
										{
											timer_flag ++;
											clock_on(0);
											if(flag != 1 && flag != 3 && flag != 5)
											 flag ++;
										}
										if(down_road_has_already_wait_flag == 1)
										{
											who_trigger_the_timer = 0;
										}
										
									}
									break;																			
								}
								
								case 7:
								{
									dis_engage();
									sudden_timer_flag = 0;
									motor_BOW.Target_angle -= speed;
																		
									break;												
								}
								
								case 8:
								{
									if(q == 0)
									{
										flag ++;
										q ++;
									}
									
									if(motor_BOW.Target_angle > (flag_angle - grab_angle))
									{
										motor_BOW.Target_angle -= speed;
									}
									else
									{
										motor_BOW.Target_angle = flag_angle - grab_angle;
									}
									
									if(fabs(motor_BOW.motor_recv.Pos - (flag_angle - grab_angle)) < 0.55f)
									{
										hatch_closed_times ++;
									}
									
									break;																			
								}
								
								case 9:
								{
									NULL;
									break;
								}
							}
							if(hatch_closed_times != 9)
								hatch_closed_progFINISHED_flag = 0;
							else
								hatch_closed_progFINISHED_flag = 1;
							break;
						}
												
						case 8:   // second dart going up
						{
							if(hatch_closed_times == 7)
							{
								hatch_closed_progFINISHED_flag = 1;
							}
							else
							{
								hatch_closed_progFINISHED_flag = 0;
							}
							switch_times = 14;
							switch(hatch_closed_times)
							{								
								case 1:
								{
									dis_engage();
									
									timer_flag = 0;
									motor_BOW.Target_angle -= speed;
									
									break;													
								}
								
								case 2:
								{
									dis_engage();
									if(motor_BOW.Target_angle > (flag_angle - grab_angle))
									{
										motor_BOW.Target_angle -= speed;
									}							
									else
									{
										motor_BOW.Target_angle = flag_angle - grab_angle;
									}
									
									if(fabs(motor_BOW.motor_recv.Pos - (flag_angle - grab_angle)) < 0.55f)
									{							
										hatch_closed_times ++;
									}
									break;																			
								}
								
								case 3:
								{
									dis_engage();
									motor_BOW.Target_angle += speed;
									
									/*** safety check ***/
									if(HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_14) == 1)
									{
										BOW_SAFETY = UNSAFE;
										UNSAFE_Type = UNSAFE_BACK;
										unsafe_flag_angle = motor_BOW.Target_angle;
									}
									/***************************/
									
									break;													
								}
								
								case 4:
								{
									dis_engage();
									if(motor_BOW.Target_angle < (flag_angle + safety_angle))
									{
										motor_BOW.Target_angle += speed;
									}
									else
									{
										motor_BOW.Target_angle = flag_angle + safety_angle;
									}
									if(fabs(motor_BOW.motor_recv.W) < 0.02f)
									{
										if((timer_flag == 0 && down_road_has_already_wait_flag == 0) || (fire_permission == 1 && timer_flag == 0))
										{
											timer_flag ++;
											clock_on(0);
											if(flag != 1 && flag != 3 && flag != 5)
											 flag ++;
										}
										if(down_road_has_already_wait_flag == 1)
										{
											who_trigger_the_timer = 0;
										}
										
									}
									break;																			
								}
								
								case 5:
								{
									dis_engage();
									timer_flag = 0;
									motor_BOW.Target_angle -= speed;
																		
									break;													
								}
								
								case 6:
								{
									if(q == 0)
									{
										flag ++;
										q ++;
									}
									
									if(motor_BOW.Target_angle > (flag_angle - grab_angle))
									{
										motor_BOW.Target_angle -= speed;
									}
									else
									{
										motor_BOW.Target_angle = flag_angle - grab_angle;
									}
									
									if(fabs(motor_BOW.motor_recv.Pos - (flag_angle - grab_angle)) < 0.55f)
									{
										hatch_closed_times ++;
									}
									
									break;																			
								}
								
								case 7:
								{
									NULL;
									break;
								}
										
							}								
						 break;
						}
						
						case 9:   // second dart grabbing
						{
							switch_times = 14;
							switch(hatch_closed_times)
							{									
								case 1:
								{
									dis_engage();
									if(motor_BOW.Target_angle > (flag_angle - grab_angle))
									{
										motor_BOW.Target_angle -= speed;
									}							
									else
									{
										motor_BOW.Target_angle = flag_angle - grab_angle;
									}
									
									if(fabs(motor_BOW.motor_recv.Pos - (flag_angle - grab_angle)) < 0.55f)
									{							
										hatch_closed_times ++;
									}
									break;																			
								}
								
								case 2:
								{
									dis_engage();
									motor_BOW.Target_angle += speed;
									
									/*** safety check ***/
									if(HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_14) == 1)
									{
										BOW_SAFETY = UNSAFE;
										UNSAFE_Type = UNSAFE_BACK;
										unsafe_flag_angle = motor_BOW.Target_angle;
									}
									/***************************/
									
									break;													
								}
								
								case 3:
								{
									dis_engage();
									if(motor_BOW.Target_angle < (flag_angle + safety_angle))
									{
										motor_BOW.Target_angle += speed;
									}
									else
									{
										motor_BOW.Target_angle = flag_angle + safety_angle;
									}
									if(fabs(motor_BOW.motor_recv.W) < 0.02f)
									{
										if((timer_flag == 0 && down_road_has_already_wait_flag == 0) || (fire_permission == 1 && timer_flag == 0))
										{
											timer_flag ++;
											clock_on(0);
											if(flag != 1 && flag != 3 && flag != 5)
											 flag ++;
										}
										if(down_road_has_already_wait_flag == 1)
										{
											who_trigger_the_timer = 0;
										}
										
									}
									break;																			
								}
								
								case 4:
								{
									dis_engage();
									timer_flag = 0;
									motor_BOW.Target_angle -= speed;
																		
									break;													
								}
								
								case 5:
								{
									if(q == 0)
									{
										flag ++;
										q ++;
									}
									
									if(motor_BOW.Target_angle > (flag_angle - grab_angle))
									{
										motor_BOW.Target_angle -= speed;
									}
									else
									{
										motor_BOW.Target_angle = flag_angle - grab_angle;
									}
									
									if(fabs(motor_BOW.motor_recv.Pos - (flag_angle - grab_angle)) < 0.55f)
									{
										hatch_closed_times ++;
									}
									
									break;																			
								}
								case 6:
								{
									NULL;
									break;
								}
							}
							if(hatch_closed_times != 6)
								hatch_closed_progFINISHED_flag = 0;
							else 
								hatch_closed_progFINISHED_flag = 1;
							break;										
						}
					
						case 10:  // second dart going down for reloading
						{
							switch_times = 14;
							switch(hatch_closed_times)
							{																		
								case 1:
								{
									dis_engage();
									motor_BOW.Target_angle += speed;
									
									/*** safety check ***/
									if(HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_14) == 1)
									{
										BOW_SAFETY = UNSAFE;
										UNSAFE_Type = UNSAFE_BACK;
										unsafe_flag_angle = motor_BOW.Target_angle;
									}
									/***************************/
									
									break;													
								}
								
								case 2:
								{
									dis_engage();
									if(motor_BOW.Target_angle < (flag_angle + safety_angle))
									{
										motor_BOW.Target_angle += speed;
									}
									else
									{
										motor_BOW.Target_angle = flag_angle + safety_angle;
									}
									if(fabs(motor_BOW.motor_recv.W) < 0.02f)
									{
										if((timer_flag == 0 && down_road_has_already_wait_flag == 0) || (fire_permission == 1 && timer_flag == 0))
										{
											timer_flag ++;
											clock_on(0);
											if(flag != 1 && flag != 3 && flag != 5)
											 flag ++;
										}
										if(down_road_has_already_wait_flag == 1)
										{
											who_trigger_the_timer = 0;
										}
										
									}
									break;																			
								}
								
								case 3:
								{
									dis_engage();
									timer_flag = 0;
									motor_BOW.Target_angle -= speed;
									
									
									break;													
								}
								
								case 4:
								{
									if(q == 0)
									{
										flag ++;
										q ++;
									}
									
									if(motor_BOW.Target_angle > (flag_angle - grab_angle))
									{
										motor_BOW.Target_angle -= speed;
									}
									else
									{
										motor_BOW.Target_angle = flag_angle - grab_angle;
									}
									
									if(fabs(motor_BOW.motor_recv.Pos - (flag_angle - grab_angle)) < 0.55f)
									{
										hatch_closed_times ++;
									}
									
									break;																			
								}
								
								case 5:
								{
									NULL;
									break;
								}
							}
							if(hatch_closed_times != 5)
								hatch_closed_progFINISHED_flag = 0;
							else
								hatch_closed_progFINISHED_flag = 1;								
						 break;																				
						}
					
					
						case 11:  // second dart going down for reloading
						{
							switch_times = 14;
							switch(hatch_closed_times)
							{																											
								case 1:
								{
									dis_engage();
									if(motor_BOW.Target_angle < (flag_angle + safety_angle))
									{
										motor_BOW.Target_angle += speed;
									}
									else
									{
										motor_BOW.Target_angle = flag_angle + safety_angle;
									}
									if(fabs(motor_BOW.motor_recv.W) < 0.02f)
									{
										if((timer_flag == 0 && down_road_has_already_wait_flag == 0) || (fire_permission == 1 && timer_flag == 0))
										{
											timer_flag ++;
											clock_on(0);
											if(flag != 1 && flag != 3 && flag != 5)
											 flag ++;
										}
										if(down_road_has_already_wait_flag == 1)
										{
											who_trigger_the_timer = 0;
										}
										
									}
									break;																			
								}
								
								case 2:
								{
									dis_engage();
									timer_flag = 0;
									motor_BOW.Target_angle -= speed;
									
									
									break;													
								}
								
								case 3:
								{
									down_road_has_already_wait_flag = 0;
									if(q == 0)
									{
										flag ++;
										q ++;
									}
									
									if(motor_BOW.Target_angle > (flag_angle - grab_angle))
									{
										motor_BOW.Target_angle -= speed;
									}
									else
									{
										motor_BOW.Target_angle = flag_angle - grab_angle;
									}
									
									if(fabs(motor_BOW.motor_recv.Pos - (flag_angle - grab_angle)) < 0.55f)
									{
										hatch_closed_times ++;
									}
									
									break;																			
								}
								
								case 4:
								{
									NULL;
									break;
								}
							}
							if(hatch_closed_times != 4)
								hatch_closed_progFINISHED_flag = 0;
							else
								hatch_closed_progFINISHED_flag = 1;								
						 break;																	
						}	
						
						case 12:  // second dart going up for relocating
						{							
							switch_times = 14;
							switch(hatch_closed_times)
							{																											
								case 1:
								{
									dis_engage();
									timer_flag = 0;
									motor_BOW.Target_angle -= speed;																	
									break;													
								}
								
								case 2:
								{
									if(q == 0)
									{
										if(only_one_time_flag_plus == 0)
										 flag ++;
										q ++;
									}
									
									if(motor_BOW.Target_angle > (flag_angle - grab_angle))
									{
										motor_BOW.Target_angle -= speed;
									}
									else
									{
										motor_BOW.Target_angle = flag_angle - grab_angle;
									}
									
									if(fabs(motor_BOW.motor_recv.Pos - (flag_angle - grab_angle)) < 0.55f)
									{
										hatch_closed_times ++;
									}
									
									break;																			
								}
								
								case 3:
								{
									waiting_3507_counter = 0;
							    only_one_time_flag_plus = 0;
									break;
								}
							}
							if(hatch_closed_times != 3)
								hatch_closed_progFINISHED_flag = 0;
							else
								hatch_closed_progFINISHED_flag = 1;								
						 break;																									
						}
						case 13:  // passed the light door ready for down
						{
							waiting_3507_counter = 0;
							only_one_time_flag_plus = 0;
							
							switch_times = 14;
							switch(hatch_closed_times)
							{																																			
								case 1:
								{
									if(q == 0)
									{
										q ++;
									}
									
									if(motor_BOW.Target_angle > (flag_angle - grab_angle))
									{
										motor_BOW.Target_angle -= speed;
									}
									else
									{
										motor_BOW.Target_angle = flag_angle - grab_angle;
									}
									
									if(fabs(motor_BOW.motor_recv.Pos - (flag_angle - grab_angle)) < 0.55f)
									{
										hatch_closed_times ++;
									}
									
									break;																			
								}
								
								case 2:
								{
									NULL;
									break;
								}
							}
							if(hatch_closed_times != 2)
								hatch_closed_progFINISHED_flag = 0;
							else
								hatch_closed_progFINISHED_flag = 1;								
						 break;																																
						}
			
					
					
						case 14:  // while second dart going down
						{
							UnitreeMotor_SetMotorPos(&motor_BOW, motor_BOW.Target_angle, 0.08f, 1.5f, 0);
							hatch_closed_progFINISHED_flag = 1;
							break;							
						}
			
					
					  case 15:  // while second dart has not shot yet still moving
						{
							switch_times = 14;
							switch(hatch_closed_times)
							{
								case 1:
								{
									motor_BOW.Target_angle += speed;
									times15_bug_counter ++;
									if(times15_bug_counter > 300)
										hatch_closed_times ++;
                  break;
									
								}
								case 2:
								{							
                  times15_bug_counter = 0;									
									motor_BOW.Target_angle -= speed;																
									break;										
								}
								case 3:
								{
									if(motor_BOW.Target_angle > (flag_angle - grab_angle))
									{
										motor_BOW.Target_angle -= speed;
									}							
									else
									{
										motor_BOW.Target_angle = flag_angle - grab_angle;
									}
									
									if(fabs(motor_BOW.motor_recv.Pos - (flag_angle - grab_angle)) < 0.55f)
									{							
										hatch_closed_times ++;
									}
									break;											
							 }
								case 4:
								{
									NULL;
									break;							
								}

							}
							if(hatch_closed_times != 4)
								hatch_closed_progFINISHED_flag = 0;
							else
								hatch_closed_progFINISHED_flag = 1;															
							break;
						}
						case 16:	// shoot 					
						case 17:  // sum & reloading
						{
						  switch(hatch_closed_times)
							{
								case 1:
								{
									engage();
									if(sudden_timer_flag == 0)
									{
									 clock_on(0);
									 sudden_timer_flag ++;
									}
									break;													
								}
								
								case 2:
								{
									dis_engage();
									hatch_closed_times ++;
									sudden_timer_flag = 0;
									break;													
								}
								
								case 3:
								{
									
									q = 0;
									timer_flag = 0;
									sudden_timer_flag = 0;
									total_times ++;
									if(total_times <= 2)
									{
										switch_times = 14;
										if(total_times == 1)
											shoot_angle = mark3;
										if(total_times == 2)
											shoot_angle = mark4;
									}
									
									else
										times = 50;
									hatch_closed_times ++;
					       break;
								}

                case 4:
								{
									NULL;
									break;
								}
 							}
							
							if(hatch_closed_times >= 4 && times != 50)
							{
								switch(hatch_closed_times)
								{
									case 4:
									{
										dis_engage();
										hatch_closed_times ++;
										timer_flag = 0;
										break;													
									}
									
									case 5:
									{
										dis_engage();
																							
										motor_BOW.Target_angle -= speed;
										
										
										break;													
									}
									
									case 6:
									{
										dis_engage();
										if(motor_BOW.Target_angle > (flag_angle - grab_angle))
										{
											motor_BOW.Target_angle -= speed;
										}							
										else
										{
											motor_BOW.Target_angle = flag_angle - grab_angle;
										}
										
										if(fabs(motor_BOW.motor_recv.Pos - (flag_angle - grab_angle)) < 0.55f)
										{							
											hatch_closed_times ++;
										}
										break;																			
									}
									
									case 7:
									{
										dis_engage();
										motor_BOW.Target_angle += speed;
										
										/*** safety check ***/
										if(HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_14) == 1)
										{
											BOW_SAFETY = UNSAFE;
											UNSAFE_Type = UNSAFE_BACK;
											unsafe_flag_angle = motor_BOW.Target_angle;
										}
										/***************************/
										
										break;													
									}
									
									case 8:
									{
										dis_engage();
										if(motor_BOW.Target_angle < (flag_angle + safety_angle))
										{
											motor_BOW.Target_angle += speed;
										}
										else
										{
											motor_BOW.Target_angle = flag_angle + safety_angle;
										}
										if(fabs(motor_BOW.motor_recv.W) < 0.02f)
										{
											if((timer_flag == 0 && down_road_has_already_wait_flag == 0) || (fire_permission == 1 && timer_flag == 0))
											{
												timer_flag ++;
												clock_on(0);
												if(flag != 1 && flag != 3 && flag != 5)
												 flag ++;
											}
											if(down_road_has_already_wait_flag == 1)
											{
												who_trigger_the_timer = 0;
											}
											
										}
										break;																			
									}
										
									case 9:
									{
										dis_engage();
										timer_flag = 0;
										motor_BOW.Target_angle -= speed;
										
										
										break;												
									}
									
									case 10:
									{
										if(q == 0)
										{
											flag ++;
											q ++;
										}
										
										if(motor_BOW.Target_angle > (flag_angle - grab_angle))
										{
											motor_BOW.Target_angle -= speed;
										}
										else
										{
											motor_BOW.Target_angle = flag_angle - grab_angle;
										}
										
										if(fabs(motor_BOW.motor_recv.Pos - (flag_angle - grab_angle)) < 0.55f)
										{
											hatch_closed_times ++;
										}
										
										break;																			
									}
									
									case 11:
									{
										NULL;
										break;
									}
								}
							
						  }
						if(hatch_closed_times != 11)
              hatch_closed_progFINISHED_flag = 0;
           	else
              hatch_closed_progFINISHED_flag = 1;	
           
            if(times == 50)
            {
				     FDCAN_Motor2.Data[2] = 0;
			       FDCAN_Motor2.Data[3] = 0;										
						}							
					  break;
					}
				}
				 UnitreeMotor_SetMotorPos(&motor_BOW, motor_BOW.Target_angle, 0.08f, 1.5f, 0);
		 	   UnitreeMotor_Ctrl(&motor_BOW);
		   }
			 /***  E-sudden stop function  ***/			 
			 
			 
			 /***  H-yaw aiming prog   ***/
			 
				if((fire_permission == 1 && target_locked_flag == 0 && hatch_closed_progFINISHED_flag == 1) || aiming_permission == 1)
				{			
					dis_engage();							
					
					if(MiniPc_ReceiveData.target_status == 0)
						target_acquired_flag = 0;
					else
						target_acquired_flag = 1;
				
					if(first_aimlocked_flag == 0)
					{						
							
						if(motor_YAW.motor_recv.Pos == 0.0f && yaw_swing_first_time == 0)
						{ 
							UnitreeMotor_SetMotorW(&motor_YAW, 0, 0.0f);    
							UnitreeMotor_Ctrl(&motor_YAW);						
						}
						
						else
						{
							if(yaw_swing_first_time == 0)
							{
								motor_YAW.Target_angle = motor_YAW.motor_recv.Pos;			
								yaw_swing_first_time ++;																			
							}
							
							else
							{								
								
								/*************/
								if(lost_aimging_flag_first_counter == 0 && target_acquired_flag == 0)
								{
									lost_aimging_flag_first_counter ++;
									aiming_time_flag_counter = DWT_GetTimeline_s();	
									if(aiming_permission == 1)
										waiting_time = 7.f;
									else
										waiting_time = 2.f;
								}
								
								
								if(target_acquired_flag == 0)
								{
									yaw_aiming_now_time = DWT_GetTimeline_s();	
								}
														
								
								if(fabsf(yaw_aiming_now_time - aiming_time_flag_counter) > waiting_time && target_acquired_flag == 0)
								{
									target_locked_flag = 1;
									lost_aimging_flag_first_counter = 0;
									cant_locked_flag = 0;
								}
								/*************/						
								
								if(cant_locked_flag == 0 && target_acquired_flag == 1 && target_locked_flag == 0)
								{
									cant_locked_flag ++;
									cant_locked_flag_counter = DWT_GetTimeline_s();	
								}
								
								if(target_acquired_flag == 1 && target_locked_flag == 0)
								{
									yaw_locking_time = DWT_GetTimeline_s();	
								}
								
								if(fabsf(cant_locked_flag_counter - yaw_locking_time) > 6.5f && target_acquired_flag == 1 && target_locked_flag == 0)
								{
									target_locked_flag = 1;
									cant_locked_flag = 0;
									lost_aimging_flag_first_counter = 0;
								}
								/*************/														
										
								
								
								if(target_acquired_flag == 0)
								{			
									where_is_prog = YAW_SWING_PROG;                
									
									if(motor_YAW.Target_angle < yaw_left_limit || motor_YAW.Target_angle > yaw_right_limit)
									{
										if(motor_YAW.Target_angle < yaw_left_limit)motor_YAW.Target_angle += yaw_swing_speed;
										if(motor_YAW.Target_angle > yaw_right_limit)motor_YAW.Target_angle -= yaw_swing_speed;									
									}
									
									else
									{									
										if(motor_YAW.Target_angle < yaw_pre_angle)motor_YAW.Target_angle += yaw_swing_speed;
										if(motor_YAW.Target_angle > yaw_pre_angle)motor_YAW.Target_angle -= yaw_swing_speed;									
									}
									
								 UnitreeMotor_SetMotorPos(&motor_YAW, motor_YAW.Target_angle, 6.3f, 10.5f, 0.0f);
								 UnitreeMotor_Ctrl(&motor_YAW);																	
								}
	
								
							 else if(target_acquired_flag == 1 && target_locked_flag == 0)
							 {
								where_is_prog = YAW_AIMING_PROG;
								if(fabs(MiniPc_ReceiveData.yaw_error) > 100.f)
								{
									vis_kp = 3.904f;
									stage = 1;
								}
								
								else if(fabs(MiniPc_ReceiveData.yaw_error) > 40.f)
								{
									vis_kp = 3.904f;
									stage = 2;
								}
								
								else if(fabs(MiniPc_ReceiveData.yaw_error) > 20.f)
								{
									vis_kp = 3.9448;
									stage = 3;
								}
								
								else if(fabs(MiniPc_ReceiveData.yaw_error) > 7.7f && fabs(MiniPc_ReceiveData.yaw_error) < 20.f)
								{
									vis_kp = 5.735155;
									stage = 4;
								}
								
								else if(fabs(MiniPc_ReceiveData.yaw_error) < 7.7f && fabs(MiniPc_ReceiveData.yaw_error) > 0)
								{
									vis_kp = 6.278055;
									stage = 5;
									
								}
								switch(stage)
								{
									case 1:
									{
										yaw_speed = 0.000475;
										break;
									}
									case 2:
									{
										yaw_speed = 0.0001775f;
										break;
									}
									case 3:
									{
										yaw_speed = 0.0001175f;
										break;
									}
									case 4:
									{
										yaw_speed = 0.0000995f;
										break;
									}
									case 5:
									{
										yaw_speed = 0.00008600f;
										break;
									}
								}
								
									vis_target = motor_YAW.motor_recv.Pos - (MiniPc_ReceiveData.yaw_error + 0.0f) * vis_kp;
									
									if(vis_target < yaw_left_limit)
										vis_target = yaw_left_limit;
									if(vis_target > yaw_right_limit)
										vis_target = yaw_right_limit;				
									
									if(vis_target < motor_YAW.Target_angle)
										motor_YAW.Target_angle -= yaw_speed;
									if(vis_target > motor_YAW.Target_angle)
										motor_YAW.Target_angle += yaw_speed;
									
									if(motor_YAW.Target_angle < yaw_left_limit)motor_YAW.Target_angle += yaw_swing_speed;
									if(motor_YAW.Target_angle > yaw_right_limit)motor_YAW.Target_angle -= yaw_swing_speed;
									
									UnitreeMotor_SetMotorPos(&motor_YAW, motor_YAW.Target_angle, 6.3f, 10.5f, 0.0f);
									UnitreeMotor_Ctrl(&motor_YAW);								
								}
								
							if(fabsf(MiniPc_ReceiveData.yaw_error) < locked_area && MiniPc_ReceiveData.yaw_error != 0.0f)
							{
								locked_times ++;
								if(locked_times >= 0)
								{
									target_locked_flag = 1;
									yaw_flag_angle = motor_YAW.motor_recv.Pos;
									locked_times = 0;
									
									lost_aimging_flag_first_counter = 0;
									cant_locked_flag = 0;
								}								 
							}
						}	
					 }						
				 }
						
					if(first_aimlocked_flag == 1)
					{
						dis_engage();
						where_is_prog = YAW_AIMING_PROG;
						Ctrl_Yaw_Angle = yaw_flag_angle;
						
						if(Ctrl_Yaw_Angle <= yaw_left_limit)Ctrl_Yaw_Angle = yaw_left_limit;
						else if(Ctrl_Yaw_Angle >= yaw_right_limit)Ctrl_Yaw_Angle = yaw_right_limit;
						
						if(Ctrl_Yaw_Angle > motor_YAW.motor_recv.Pos && motor_YAW.motor_recv.Pos != 0)
						{
							motor_YAW.Target_angle += 0.0004;
							if(motor_YAW.Target_angle >= Ctrl_Yaw_Angle)motor_YAW.Target_angle = Ctrl_Yaw_Angle;
						}
						
						if(Ctrl_Yaw_Angle < motor_YAW.motor_recv.Pos && motor_YAW.motor_recv.Pos != 0)
						{
							motor_YAW.Target_angle -= 0.0004;
							if(motor_YAW.Target_angle <= Ctrl_Yaw_Angle)motor_YAW.Target_angle = Ctrl_Yaw_Angle;
						}
						
						if(motor_YAW.Target_angle <= yaw_left_limit && motor_YAW.motor_recv.Pos != 0)motor_YAW.Target_angle = yaw_left_limit;
						if(motor_YAW.Target_angle >= yaw_right_limit && motor_YAW.motor_recv.Pos != 0)motor_YAW.Target_angle = yaw_right_limit;
						
						
						if((motor_YAW.motor_recv.Pos == 0.0f && yaw_first_time == 0) || init_flag == 0)
						{ 
							UnitreeMotor_SetMotorW(&motor_YAW, 0, 0.0f);     	
						}
						
						else
						{
							if(yaw_first_time == 0)
							{
								motor_YAW.Target_angle = motor_YAW.motor_recv.Pos;						
								yaw_first_time ++;
							}
							
							else
							{         					
								UnitreeMotor_SetMotorPos(&motor_YAW, motor_YAW.Target_angle, 6.4f, 10.5f, 0.0f);							
							}
						}					
							UnitreeMotor_Ctrl(&motor_YAW);	
						
							if(fabs(motor_YAW.motor_recv.W) < 0.05 && fabsf(motor_YAW.motor_recv.Pos - Ctrl_Yaw_Angle) < 0.0001f)
							{
								locked_counter ++;
								if(locked_counter > 3000)
								{
									target_locked_flag = 1;
								  locked_counter = 0;
								}
								
							}
							
					}
				}		 
			 /***  E-yaw aiming prog   ***/ 					 
		     break;
		    }/***    E-safe condition prog     ***/	
			 
			 case UNSAFE:
			 {
				where_is_prog = UNSAFE_PROG; 
				switch(UNSAFE_Type)
				{
					FDCAN_Motor2.Data[2] = 0;
					FDCAN_Motor2.Data[3] = 0;		  				 	 		
								
					case UNSAFE_BACK:
   				{		
				    FDCAN_Motor2.Data[2] = 0;
			      FDCAN_Motor2.Data[3] = 0;				
  
						
//						if(motor_BOW.Target_angle > (unsafe_flag_angle - retreat_safety_angle))
//						{
//							motor_BOW.Target_angle -= speed;
//						}
//						else
//						{
//							motor_BOW.Target_angle = unsafe_flag_angle - retreat_safety_angle;
//						}
						
//						UnitreeMotor_SetMotorPos(&motor_BOW, motor_BOW.Target_angle, 0.05f, 1.5f, 0);
//						if(fabs(motor_BOW.motor_recv.W) < 0.5f && safe_stop_flag > 2000)
//							UnitreeMotor_SetMotorW(&motor_BOW, 0, 0.0f); 
						UnitreeMotor_SetMotorW(&motor_BOW, 0, 3.0f); 
						break;						
					}
					
					case UNSAFE_FRONT:
					{
				    FDCAN_Motor2.Data[2] = 0;
			      FDCAN_Motor2.Data[3] = 0;				
						
//						if(motor_BOW.Target_angle < (unsafe_flag_angle + grab_angle))
//						{
//							motor_BOW.Target_angle += speed;
//						}
//						else
//						{
//							motor_BOW.Target_angle = unsafe_flag_angle + grab_angle;
//						}
						
//						UnitreeMotor_SetMotorPos(&motor_BOW, motor_BOW.Target_angle, 0.05f, 1.5f, 0);
// 						if(fabs(motor_BOW.motor_recv.W) < 0.5f && safe_stop_flag > 2000)
//							UnitreeMotor_SetMotorW(&motor_BOW, 0, 0.0f); 
            UnitreeMotor_SetMotorW(&motor_BOW, 0, 3.0f); 
						break;
					}
					
					case UNSAFE_MANUAL:
						{
						UnitreeMotor_SetMotorW(&motor_BOW, 0, 3.0f); 
						break;
					}						

					
					default:
					{
						break;
					}
				}
				UnitreeMotor_Ctrl(&motor_BOW);
			  }		
		
	    }			
		
	   }/***  init finished  ***/		
     	
	 osDelayUntil(&BOW_FullAuto_lastWakeTime, 1);

	}
}

/************************     E-RM26      **********************/




uint32_t YAW_lastWakeTime = 0;

void A1_YAW_Ctrl(void *pvParameters)
{
//	A1_BOW_SHUTDOWN();
	Pid_SetMotor(&motor_YAW.pid, 400.0, 0.0, 0.0, 0.0, 0.0, 0.0);
	YAW_Pid_SetMotorLimit(&motor_YAW.pid, 0.10, 7.0, 12.9, 7.0, 0.0, 0.0, 0.0);
	YAW_lastWakeTime = osKernelSysTick();
	for(;;)
	{	
		if(Ctrl_Yaw_Angle <= yaw_left_limit)Ctrl_Yaw_Angle = yaw_left_limit;
		else if(Ctrl_Yaw_Angle >= yaw_right_limit)Ctrl_Yaw_Angle = yaw_right_limit;
		
		if(Ctrl_Yaw_Angle > motor_YAW.motor_recv.Pos && motor_YAW.motor_recv.Pos != 0)
		{
			motor_YAW.Target_angle += 0.0004;
			if(motor_YAW.Target_angle >= Ctrl_Yaw_Angle)motor_YAW.Target_angle = Ctrl_Yaw_Angle;
		}
		
		if(Ctrl_Yaw_Angle < motor_YAW.motor_recv.Pos && motor_YAW.motor_recv.Pos != 0)
		{
			motor_YAW.Target_angle -= 0.0004;
			if(motor_YAW.Target_angle <= Ctrl_Yaw_Angle)motor_YAW.Target_angle = Ctrl_Yaw_Angle;
		}
		
		if(motor_YAW.Target_angle <= yaw_left_limit && motor_YAW.motor_recv.Pos != 0)motor_YAW.Target_angle = yaw_left_limit;
		if(motor_YAW.Target_angle >= yaw_right_limit && motor_YAW.motor_recv.Pos != 0)motor_YAW.Target_angle = yaw_right_limit;
		
		
		if(motor_YAW.motor_recv.Pos == 0.0f && yaw_first_time == 0)
		{ 
			UnitreeMotor_SetMotorW(&motor_YAW, 0, 0.0f);     	
		}
		
		else
		{
			if(yaw_first_time == 0)
			{
        motor_YAW.Target_angle = motor_YAW.motor_recv.Pos;						
				yaw_first_time ++;
			}
			
			else
			{         					

				UnitreeMotor_SetMotorPos(&motor_YAW, motor_YAW.Target_angle, 6.5f, 10.5f, 0.0f);
			}

			
			}
      UnitreeMotor_Ctrl(&motor_YAW);		
			
      osDelayUntil(&YAW_lastWakeTime, 1);
			
		} ///////mark
}







void YAW_Swing(void *pvParameters)
{
	uint32_t YAW_Swing_lastWakeTime = osKernelSysTick();
	for(;;)
	{
		if(motor_YAW.motor_recv.Pos == 0.0f && yaw_swing_first_time == 0)
		{ 
			UnitreeMotor_SetMotorW(&motor_YAW, 0, 0.0f);     	
		}
		
		else
		{
			if(yaw_swing_first_time == 0)
			{
        motor_YAW.Target_angle = motor_YAW.motor_recv.Pos;			
				yaw_swing_first_time ++;
				
				if(fabs(motor_YAW.motor_recv.Pos - 3.886) > fabs(motor_YAW.motor_recv.Pos - 6.159))
					direct = 2;
				else
					direct = 1;
			}
			
			else
			{
				switch(direct)
				{
					case 1:
					{
						motor_YAW.Target_angle -= 0.0004f;
						if(motor_YAW.Target_angle < yaw_left_limit)motor_YAW.Target_angle = yaw_left_limit;
            if(motor_YAW.motor_recv.Pos < (yaw_left_limit + 0.07))
							direct = 2;
						break;
					}
					case 2:
					{
						motor_YAW.Target_angle += 0.0004f;
						if(motor_YAW.Target_angle > yaw_right_limit)motor_YAW.Target_angle = yaw_right_limit;
						if(motor_YAW.motor_recv.Pos > (yaw_right_limit - 0.05))
							direct = 1;
						break;
					}					
				}
								
				UnitreeMotor_SetMotorPos(&motor_YAW, motor_YAW.Target_angle, 6.5f, 10.5f, 0.0f);
//				UnitreeMotor_SetMotorPos(&motor_YAW, motor_YAW.Target_angle, 150.0f, 10.5f, 0.0f);
				
			}
			
		}		
      UnitreeMotor_Ctrl(&motor_YAW);
      osDelayUntil(&YAW_Swing_lastWakeTime, 1);			
	
	}
}



void Yaw_AimLock(void *pvParameters)
{
	uint32_t YAW_AimLock_lastWakeTime = osKernelSysTick();
	for(;;)
	{	
		if(MiniPc_ReceiveData.target_status == 0)
			target_acquired_flag = 0;
		else
			target_acquired_flag = 1;
		if(motor_YAW.motor_recv.Pos == 0.0f && yaw_swing_first_time == 0)
		{ 
			UnitreeMotor_SetMotorW(&motor_YAW, 0, 0.0f);     	
		}
		
		else
		{
			if(yaw_swing_first_time == 0)
			{
				motor_YAW.Target_angle = motor_YAW.motor_recv.Pos;			
				yaw_swing_first_time ++;
				
				if(fabs(motor_YAW.motor_recv.Pos - yaw_left_limit) > fabs(motor_YAW.motor_recv.Pos - yaw_right_limit))
					direct = 2;
				else
					direct = 1;
			}
			
			else
			{
				if(target_acquired_flag == 0)
			  {						
					switch(direct)
					{
						case 1:
						{
							motor_YAW.Target_angle -= 0.0004f;
							if(motor_YAW.Target_angle < yaw_left_limit)motor_YAW.Target_angle = yaw_left_limit;
							if(fabsf(motor_YAW.motor_recv.Pos - yaw_left_limit) < 0.1f && fabsf(motor_YAW.motor_recv.W) < 0.1f)
								direct = 2;
							break;
						}
						case 2:
						{
							motor_YAW.Target_angle += 0.0004f;
							if(motor_YAW.Target_angle > yaw_right_limit)motor_YAW.Target_angle = yaw_right_limit;
							if(fabsf(motor_YAW.motor_recv.Pos - yaw_right_limit) < 0.1f && fabsf(motor_YAW.motor_recv.W) < 0.1f)
								direct = 1;
							break;
						}					
					}
				}
			
			else if(target_acquired_flag == 1 && target_locked_flag == 0)
			{
				if(fabs(MiniPc_ReceiveData.yaw_error) > 100.f)
				{
					vis_kp = 0.004f;
					stage = 1;
				}
				
				else if(fabs(MiniPc_ReceiveData.yaw_error) > 20.f)
				{
					vis_kp = 0.002f;
					stage = 2;
				}
				
				else if(fabs(MiniPc_ReceiveData.yaw_error) > 14.f)
				{
					vis_kp = 0.0015;
					stage = 3;
				}
				
				else if(fabs(MiniPc_ReceiveData.yaw_error) > 0 && fabs(MiniPc_ReceiveData.yaw_error) < 14.f)
				{
					vis_kp = 0.00075;
					stage = 4;
				}
				
				switch(stage)
				{
					case 1:
					{
						yaw_speed = 0.0003;
						break;
					}
					case 2:
					{
						yaw_speed = 0.0001;
						break;
					}
					case 3:
					{
						yaw_speed = 0.00007f;
						break;
					}
					case 4:
					{
						yaw_speed = 0.000025f;
						break;
					}
				}
				
				vis_target = motor_YAW.motor_recv.Pos - (MiniPc_ReceiveData.yaw_error + 0.0f) * vis_kp;
				
				if(vis_target < yaw_left_limit)
					vis_target = yaw_left_limit;
				if(vis_target > yaw_right_limit)
					vis_target = yaw_right_limit;				
				
				if(vis_target < motor_YAW.Target_angle)
					motor_YAW.Target_angle -= yaw_speed;
				if(vis_target > motor_YAW.Target_angle)
					motor_YAW.Target_angle += yaw_speed;
				
				if(motor_YAW.Target_angle < yaw_left_limit)motor_YAW.Target_angle = yaw_left_limit;
				if(motor_YAW.Target_angle > yaw_right_limit)motor_YAW.Target_angle = yaw_right_limit;
				
			}
				
			if(fabsf(MiniPc_ReceiveData.yaw_error) < locked_area && MiniPc_ReceiveData.yaw_error != 0.0f)
			{
				locked_times ++;
				if(locked_times >= 30)
				 target_locked_flag = 1;
			}
			  if(remote == 1)
				 UnitreeMotor_SetMotorPos(&motor_YAW, motor_YAW.Target_angle, 6.5f, 10.5f, 0.0f);	
				if(remote == 0)
         UnitreeMotor_SetMotorW(&motor_YAW, 0, 0.0f);  			
		}	
	 }
		
      UnitreeMotor_Ctrl(&motor_YAW);
      osDelayUntil(&YAW_AimLock_lastWakeTime, 1);			
	 
	}
}


extern TaskHandle_t xBOWTaskHandle;
extern TaskHandle_t xYAWTaskHandle;
extern TaskHandle_t xFullAUtoTaskHandle;
uint8_t first_switch_time = 0;
uint8_t another_first_switch_time = 0;

void ALL_Ctrl(void *pvParameters)
{
	uint32_t ALL_Ctrl_lastWakeTime = osKernelSysTick();
	for(;;)
	{
		if(P_stRemoteData_Recv.ch5 == 353)
		{
			vTaskSuspend(xYAWTaskHandle);
			vTaskResume(xFullAUtoTaskHandle);
			vTaskSuspend(xYAWTaskHandle);
//			YAW_lastWakeTime = osKernelSysTick();
//			if(another_first_switch_time == 0)
//			{
//				BOW_lastWakeTime = osKernelSysTick();
//				another_first_switch_time ++;
//			}
		}
		
		if(P_stRemoteData_Recv.ch5 == 1694)
		{
			vTaskSuspend(xFullAUtoTaskHandle);
			vTaskResume(xYAWTaskHandle);
			vTaskSuspend(xFullAUtoTaskHandle);		
//			if(first_switch_time == 0)
//			{
//				BOW_lastWakeTime = osKernelSysTick();		
//				first_switch_time ++;
//			}
				
		}
		osDelayUntil(&ALL_Ctrl_lastWakeTime, 1);
	}
}


