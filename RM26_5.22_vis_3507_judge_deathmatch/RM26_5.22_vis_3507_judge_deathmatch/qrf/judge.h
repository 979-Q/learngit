#ifndef __JUDGE_H__
#define __JUDGE_H__

#include "main.h"
#include "struct_typedef.h"
#include <string.h>
#include <stdbool.h>
#include "ArrayList.h"
#include "crc8_crc16.h"
//#include "board_control.h"
#include "FreeRTOS.h"
#include "cmsis_os.h"

#define JUDGE_RX_BUF_LENGHT    512
#define JUDGE_FIFO_BUF_LENGTH   1024



#define RM_Judge_CRC8Check      verify_CRC8_check_sum     //CRC8校验函数
#define RM_Judge_CRC16Check     verify_CRC16_check_sum  //CRC16校验函数
#define RM_Judge_CRC8Append     append_CRC8_check_sum    //CRC8校验码附加函数函数
#define RM_Judge_CRC16Append    append_CRC16_check_sum   //CRC16校验码附加函数函数


#define JUDGE_GAME_STATE_DATA_LENGTH         20 //比赛状态信息 0x0001
#define JUDGE_GAME_RESULT_LENGTH             10//比赛结果数据 0x0002
#define JUDGE_GAME_ROBOT_HP_LENGTH           25//比赛机器人血量数据 0x0003
#define JUDGE_EVENT_DATA_LENGTH              13//场地事件数据，事件改编后发送 0x0101
#define JUDGE_REFEREE_WARNING_LENGTH         12//裁判系统警告数据 0x0104
#define JUDGE_DART_STATUS_LENGTH             12//飞镖发射状态 0x0105
#define JUDGE_ROBOT_STAUS_LENGTH             22//机器人状态数据 0x0201
#define JUDGE_POWER_DATA_LENGTH              23//实时功率热量数据** 0x0202
#define JUDGE_ROBOT_POS_LENGTH               25//机器人位置数据  0x0203
#define JUDGE_ROBOT_BUFF_LENGTH              17//机器人增益和底盘能量数据 0x0204
#define JUDGE_ROBOT_HURT_LENGTH              10//伤害状态数据 0x0206
#define JUDGE_SHOOT_DATA_LENGTH              16//实时射击数据 0x0207
#define JUDGE_BULLET_REMAINING_LENGTH        15//允许发弹量 0x0208
#define JUDGE_RFID_STATUS_LENGTH             14//机器人RFID状态 0x0209
#define JUDGE_DART_CMD_LENGTH                15//飞镖机器人客户端指令 0x020A
#define JUDGE_LOCATION_LENGTH				 49//机器人位置数据 0x020B
#define JUDGE_MARK_LENGTH					 11//雷达标记进度 0x20C
#define JUDGE_SENTRY_DATA_LENGTH_AUTOCHOOSE					 15//哨兵自主决策信息同步 0x020D
#define JUDGE_RADAR_DATA_LENGTH_AUTOCHOOSE			 10//雷达自主决策信息同步 0x020E
#define JUDGE_ROBOT_DATA_SENDOTHER_LENGTH			 136//机器人交互数据 0x0301
#define JUDGE_REMOTEW_DATA_LENGTH			 39//自定义控制器与机器人交互数据 0x0302
#define JUDGE_MAP_DATA_LENGTH			     24//选手端小地图交互数据 0x0303
#define JUDGE_REMOTE_DATA_LENGTH			 21	//键鼠遥控数据 0x0304
#define JUDGE_LIDARMAP_DATA_LENGTH			 33 //选手端小地图接收雷达数据 0x0305
#define JUDGE_REMOTEW_SEND_DATA_LENGTH			 17 //自定义控制器与选手端交互数据 0x0306
#define JUDGE_SENTRY_SEND_DATA_LENGTH			 112 //选手端小地图接收哨兵或对应半自动控制机器人的路径信息 0x0307
#define JUDGE_MAPRECEIVE_DATA_LENGTH			 43 //选手端小地图接收机器人数据 0x0308
#define JUDGE_REMOTEW_RECV_LENGTH           39  //自定义控制器接收机器人数据 0x0309
#define JUDGE_ROBOT_SEND_CUSTOM_DATA_LENGTH  159  //机器人发送给自定义客户端的数据 0x310

//裁判系统数据结构
typedef struct __packed 
{
	uint8_t SOF;          //数据起始字节，固定为0xA5          
	uint16_t DataLength;  //数据长度
	uint8_t Seq;          //包序号
	uint8_t CRC8;         //帧头CRC校验
}tFrameHeader;//帧头

typedef enum 
{
  GAME_STATE_DATA=0X0001,               //0X0001 比赛状态数据
	GAME_RESULT_DATA,                     //0x0002 比赛结果数据
	ROBOT_HP_DATA,                        //0x0003   
	SITE_EVENT_DATA=0X0101,               //0x0101   
	SITE_GET_DATA,                        //0x0102   
	JUDGE_WARNING_DATA=0X0104,            //0x0104   
	DARTS_SHOOT_DATA,                     //0x0105   
	ROBOT_STATE_DATA=0X0201,              //0x0201   
	REALTIME_POWER_DATA,                  //0x0202   
	ROBOT_STIE_DATA,                      //0x0203      
	ROBOT_BUFF_DATA,                      //0x0204   
	SKY_ROBOT_POWER_DATA,                 //0x0205   
	SHOOT_HURT_DATA,                      //0x0206   
	SHOOT_DATA,                           //0x0207    
	BULLET_DATA,                          //0x0208  
	RFID_DATA,                            //0x0209  
	DARTS_CR_DATA,                        //0x020A     
	ROBOT_TO_ROBOT_DATA=0X0301,           //0X0301   
	ROBOT_CUSTOM_DATA,                     //0X0302  
	MAP_DATA,                             //0X0303    
	KEY_DATA,                             //0X0304     
	PC_RE_DATA,                           //0X0305
    CUSTOM_CLIENT_DATA,                  //0x0306
    MAP_DATA_R,                             //0x0307
    CUSTOM_INFO,                          //0x0308
    CUSTOM_ROBOT_DATA,                  //0x0309
    
}tCmdID;

//比赛状态数据：0x0001
typedef struct __packed 
{
	uint8_t game_type : 4;
  uint8_t game_progress : 4;
  uint16_t stage_remain_time;
  uint64_t SyncTimeStamp;
} ext_game_status_t;

//比赛结果数据：0x0002
typedef struct __packed 
{
uint8_t winner;
} ext_game_result_t;

//机器人血量数据：0x0003。
typedef struct __packed 
{
	  uint16_t ally_1_robot_HP;   //己方英雄血量
    uint16_t ally_2_robot_HP;  
    uint16_t ally_3_robot_HP;  
    uint16_t ally_4_robot_HP;  
    uint16_t reserved;  
    uint16_t ally_7_robot_HP;  
    uint16_t ally_outpost_HP;  
    uint16_t ally_base_HP; 
}ext_game_robot_HP_t;
    
	//场地事件数据：0x0101
typedef struct __packed 
{
	uint32_t event_data;
}ext_event_data_t;

//裁判警告信息：cmd_id (0x0104)。
typedef struct __packed 
{
	uint8_t level;
	uint8_t offending_robot_id;
	uint8_t count;
} ext_referee_warning_t;

//飞镖发射相关数据：cmd_id (0x0105)。
typedef struct __packed 
{
	uint8_t dart_remaining_time;
	uint16_t dart_info;
} ext_dart_remaining_time_t;

//机器人性能体系数据：0x0201
typedef struct __packed 
{
    uint8_t robot_id;    //本机器人ID
    uint8_t robot_level; 
    uint16_t current_HP;     //机器人当前血量
    uint16_t maximum_HP;     //血量上限
    uint16_t shooter_barrel_cooling_value; 
    uint16_t shooter_barrel_heat_limit; 
    uint16_t chassis_power_limit;  
    uint8_t power_management_gimbal_output : 1; 
    uint8_t power_management_chassis_output : 1;  
    uint8_t power_management_shooter_output : 1; 
}ext_game_robot_status_t;

//实时底盘缓冲能量和射击热量数据：0x0202
typedef struct __packed 
{
	  uint16_t reserved1; //電壓
    uint16_t reserved2; //電流
    float    reserved3; //實時功率
    uint16_t buffer_energy;    //缓冲能量
    uint16_t shooter_17mm_1_barrel_heat;    //17mm发射机构的射击热量 
    uint16_t shooter_42mm_barrel_heat; 
} ext_power_heat_data_t;

//机器人位置数据：0x0203。
typedef struct __packed 
{
	float x;
	float y;
	float angle;   //测速模块的朝向
} ext_game_robot_pos_t;

//机器人增益和底盘能量数据：0x0204。
typedef struct __packed 
{
	uint8_t recovery_buff;  
    uint16_t cooling_buff;  
    uint8_t defence_buff;  
    uint8_t vulnerability_buff; 
    uint16_t attack_buff; 
    uint8_t remaining_energy;
}ext_buff_t;

//伤害状态数据：0x0206
typedef struct __packed 
{
	uint8_t armor_id : 4;
	uint8_t HP_deduction_reason : 4;
}ext_robot_hurt_t;

//实时射击信息：0x0207
typedef struct __packed 
{
	uint8_t bullet_type;
	uint8_t shooter_number;
	uint8_t launching_frequency;   //射频
	float initial_speed;    //射击初速度
} ext_shoot_data_t;

//允许发弹量：0x0208
typedef struct __packed 
{
    uint16_t projectile_allowance_17mm; 
    uint16_t projectile_allowance_42mm;  
    uint16_t remaining_gold_coin;     //剩余金币数
    uint16_t projectile_allowance_fortress;
}ext_projectile_allowance_t;

//机器人RFID状态：0x0209
typedef struct __packed 
{
	uint32_t rfid_status;  
  uint8_t rfid_status_2;
} ext_rfid_status_t;

//飞镖选手端指令数据：0x020A。
typedef struct __packed 
{
	  uint8_t dart_launch_opening_status;  
    uint8_t reserved;  
    uint16_t target_change_time;   
    uint16_t latest_launch_cmd_time; 
} ext_dart_client_cmd_t;

//地面机器人位置数据：0x020B。  场地围挡在红方补给站附近的交点为坐标原点，沿场地长边向蓝方为X轴正方向，
                              //沿场地短边向红方停机坪为Y轴正方向。
typedef struct __packed 
{
	float hero_x;
	float hero_y;
	float engineer_x;
	float engineer_y;
	float standard_3_x;
	float standard_3_y;
	float standard_4_x;
	float standard_4_y;
	float reserved1;
	float reserved2;
} ext_ground_robot_position_t;

//雷达标记进度数据：0x020C。
typedef struct __packed 
{
    uint16_t mark_progress;
}ext_radar_mark_data_t;

//哨兵自主决策信息同步 0x020D 
typedef struct __packed 
{
    uint32_t sentry_info;
    uint16_t sentry_info2;
}sentry_info_t;

//0x020E雷达自主决策信息同步
typedef struct __packed 
{
    uint8_t radar_info;
}ext_radar_info_t;

//0x0301机器人交互数据
typedef struct __packed 
{
	uint16_t data_cmd_id;
	uint16_t sender_id;
	uint16_t receiver_id;
	uint8_t user_data[112];
}robot_interaction_data_t;

//0x0302 自定义控制器通过图传链路向对应机器人发送数据
typedef struct __packed 
{
	uint8_t data[30];
}custom_robot_data_t;

//0x0303选手端小地图交互数据
typedef struct __packed 
{
	float target_position_x; 
    float target_position_y; 
    uint8_t cmd_keyboard; 
    uint8_t target_robot_id; 
    uint16_t cmd_source;
}map_command_t;

//0x0304键鼠遥控数据
typedef struct __packed 
{
	int16_t mouse_x; 
    int16_t mouse_y; 
    int16_t mouse_z; 
    int8_t left_button_down; 
    int8_t right_button_down; 
    uint16_t keyboard_value; 
    uint16_t reserved;
}remote_control_t;

//0x0305  选手端小地图接收雷达数据
typedef struct __packed 
{
	uint16_t hero_position_x; 
    uint16_t hero_position_y; 
    uint16_t engineer_position_x; 
    uint16_t engineer_position_y; 
    uint16_t infantry_3_position_x; 
    uint16_t infantry_3_position_y; 
    uint16_t infantry_4_position_x; 
    uint16_t infantry_4_position_y; 
    uint16_t infantry_5_position_x; 
    uint16_t infantry_5_position_y; 
    uint16_t sentry_position_x; 
    uint16_t sentry_position_y;
}map_robot_data_t;

//0x0306 自定义控制器模拟键鼠操作选手端
typedef struct __packed 
{
	uint16_t key_value;
    uint16_t x_position:12;
    uint16_t mouse_left:4;
    uint16_t y_position:12;
    uint16_t mouse_right:4;
    uint16_t reserved;
}custom_client_data_t;

//0x0307选手端小地图接收哨兵数据
typedef struct __packed 
{
	uint8_t intention; 
    uint16_t start_position_x; 
    uint16_t start_position_y; 
    int8_t delta_x[49]; 
    int8_t delta_y[49]; 
    uint16_t sender_id;
}map_data_t;

//0x0308选手端小地图接收机器人数据
typedef struct __packed 
{
	uint16_t sender_id;
	uint16_t receiver_id;
	uint8_t user_data[30];
}custom_info_t;

//0x0309 机器人通过图传链路向对应操作手选手端的自定义控制器发送数据(RMUL不适用)
typedef struct __packed 
{
	uint8_t data[30];
}robot_custom_data_t;

//0x0310 机器人发送给自定义客户端的数据
typedef struct __packed  
{  
    uint8_t data[150];  
}robot_custom_data_2_t;



//0x0001比赛状态数据
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	ext_game_status_t game_status;
}fn_game_status_t;

//0x0002比赛结果数据
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	ext_game_result_t game_result;
}fn_game_result_t;

//0x0003机器人血量数据	
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	ext_game_robot_HP_t game_robot_HP;
}fn_game_robot_HP_t;

//0x0101场地事件数据
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	ext_event_data_t event_data;
}fn_event_data_t;

//0x0104裁判警告数据
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	ext_referee_warning_t referee_warning;
}fn_referee_warning_t;

//0x0105飞镖发射相关数据
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	ext_dart_remaining_time_t dart_remaining_time;
}fn_dart_remaining_time_t;

//0x0201机器人性能体系数据
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	ext_game_robot_status_t game_robot_status;
}fn_game_robot_status_t;

//0x0202实时底盘功率和枪口热量数据
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	ext_power_heat_data_t power_heat_data;
}fn_power_heat_data_t;

//0x0203机器人位置数据
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	ext_game_robot_pos_t game_robot_pos;
}fn_game_robot_pos_t;

//0x0204机器人增益数据
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	ext_buff_t buff;
}fn_buff_t;

//0x0206伤害状态数据
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	ext_robot_hurt_t robot_hurt;
}fn_robot_hurt_t;

//0x0207实时射击数据
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	ext_shoot_data_t shoot_data;
}fn_shoot_data_t;

//0x0208允许发弹量
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	ext_projectile_allowance_t projectile_allowance;
}fn_projectile_allowance_t;

//0x0209机器人 RFID 模块状态
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	ext_rfid_status_t rfid_status;
}fn_rfid_status_t;

//0x020A飞镖选手端指令数据
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	ext_dart_client_cmd_t dart_client_cmd;
}fn_dart_client_cmd_t;

//0x020B地面机器人位置数据
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	ext_ground_robot_position_t ground_robot_position;
}fn_ground_robot_position_t;

//0x020C雷达标记进度数据
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	ext_radar_mark_data_t radar_mark_data;
}fn_radar_mark_data_t;
//哨兵自主决策信息同步 0x020D 
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	sentry_info_t Sentry_Data;
}fn_Sentry_Data_t;

//雷达自主决策信息同步 0x020E 
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	ext_radar_info_t radar_info;
}fn_radar_info_t;

//0x0303选手端小地图交互数据
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	map_command_t map_command;
}fn_map_command_t;

//0x0301机器人交互数据
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	robot_interaction_data_t robot_interaction;
}fn_robot_interaction_data_t;

//0x0302 自定义控制器与机器人交互数据
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	custom_robot_data_t custom_robot_data;
}fn_custom_robot_data_t;

//0x0305  选手端小地图接收雷达数据
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	map_robot_data_t map_robot;
}fn_map_robot_data_t;

//0x0306  自定义控制器与选手端交互数据
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	custom_client_data_t custom_client_data; 
}fn_custom_client_data_t;

//0x0307选手端小地图接收哨兵数据
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	map_data_t map_data;
}fn_map_data_t;
//0x0304键鼠遥控数据
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	remote_control_t remote_control;
}fn_remote_control_t;

//0x0308选手端小地图接收机器人数据
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	custom_info_t custom_info;
}fn_custom_info_t;

//0x0309 自定义控制器接收机器人数据
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	robot_custom_data_t robot_custom_data;
}fn_robot_custom_data_t;

//0x310 
typedef struct __packed 
{
	tFrameHeader FrameHeader;
	uint16_t cmd_id;
	robot_custom_data_2_t robot_custom_data_2;
}fn_robot_custom_data_2_t;


//全数据存储数组
typedef struct __packed 
{
	fn_game_status_t game_status;//0x0001比赛状态数据
	fn_game_result_t game_result;//0x0002比赛结果数据
	fn_game_robot_HP_t game_robot_HP;//0x0003机器人血量数据
	fn_event_data_t event_data;//0x0101场地事件数据
	fn_referee_warning_t referee_warning;//0x0104裁判警告信息
	fn_dart_remaining_time_t dart_remaining_time;//0x0105飞镖发射口倒计时
	fn_game_robot_status_t game_robot_status;//0x0201比赛机器人状态
	fn_power_heat_data_t power_heat_data;//0x0202实时功率热量数据
	fn_game_robot_pos_t game_robot_pos;//0x0203机器人位置数据
	fn_buff_t buff;//0x0204机器人增益
	fn_robot_hurt_t robot_hurt;//0x0206伤害状态
	fn_shoot_data_t shoot_data;//0x0207实时射击信息
	fn_projectile_allowance_t projectile_allowance;//0x0208子弹剩余发射数
	fn_rfid_status_t rfid_status;//0x0209机器人RFID状态
	fn_dart_client_cmd_t dart_client_cmd;//0x020A飞镖机器人客户端数据
	fn_ground_robot_position_t ground_robot_position;//0x020B机器人位置数据
	fn_radar_mark_data_t radar_mark_data;//0x020C敌方机器人被雷达标记进度
	fn_Sentry_Data_t Sentry_Data;//哨兵自主决策信息同步 0x020D 
    fn_radar_info_t radar_info;//雷达自主决策信息同步 0x020E
    fn_robot_interaction_data_t robot_interaction_data; //机器人交互数据 0x0301
    fn_custom_robot_data_t custom_robot_data; //自定义控制器与机器人交互数据 0x0302
	fn_map_robot_data_t map_robot;//0x0305	选手端小地图接收雷达数据
	fn_map_data_t map_data;//0x0307选手端小地图接收哨兵数据
	fn_remote_control_t remote_control;//0x0304键鼠遥控数据
	fn_robot_interaction_data_t robot_interaction;//0x0301机器人交互数据
	fn_map_command_t map_command;//0x0303选手端小地图交互数据
    fn_custom_client_data_t custom_client_data;//自定义控制器与选手端交互数据 0x0306
    fn_custom_info_t custom_info; //选手端小地图接收机器人数据 0x0308
    fn_robot_custom_data_t robot_custom_data; //自定义控制器接收机器人数据 0x0309
	fn_robot_custom_data_2_t robot_custom_data_2;  //机器人发送给自定义客户端的数据 0x310
}fn_P_stgamestatus;
 
extern fn_P_stgamestatus P_stgamestatus;
extern uint8_t P_ucJudgeDataBuffer[JUDGE_RX_BUF_LENGHT],P_ucJudgeDataBuffer_temp[JUDGE_RX_BUF_LENGHT]	;  	  
extern struct ArrayList P_stJudgeDataArrayListBuff;//裁判系统串口接受数据缓冲 //用于解决粘包，半包等问题
void Task_JudgeDataSend(void *Parameters);
void RM_Judge_DataDecodeByBuff(uint8_t *pDecodeData);
bool RM_Judge_FindFrame(struct ArrayList * arrlist);
int RM_Judge_DataLength(struct ArrayList * arrlist);
void RM_Judge_DataDequeue(uint8_t* buffer, struct ArrayList * array, int offset, int size);
void RM_Judge_DataEnqueue(unsigned char* buffer, struct ArrayList * array, int len);
void Judge_Task(void *pvParameters);


extern osSemaphoreId JudgeDecode_BinaryHandle;
#endif

