#include "judge.h"
#include "bsp_dwt.h"

uint8_t P_ucJudgeDataBuffer[JUDGE_RX_BUF_LENGHT],P_ucJudgeDataBuffer_temp[JUDGE_RX_BUF_LENGHT]	;  					//Judge数据缓存数组
struct ArrayList P_stJudgeDataArrayListBuff;//裁判系统串口接受数据缓冲 //用于解决粘包，半包等问题
uint8_t Send_Data_Lidar[3];
fn_P_stgamestatus P_stgamestatus;
fn_P_stgamestatus ALL_DATA_LAST;
fn_game_robot_pos_t fn_game_robot_pos;
uint16_t x_c;
uint8_t asd = 9;
void RM_Judge_DataDecodeByBuff(uint8_t *pDecodeData)
{
  static uint8_t nTempData[256] = { 0 };
	
	while(RM_Judge_FindFrame(&P_stJudgeDataArrayListBuff))	//查找完整数据帧
	{
		int nDataLenth=RM_Judge_DataLength(&P_stJudgeDataArrayListBuff);  //获取完整帧数据长度
		RM_Judge_DataDequeue(nTempData,&P_stJudgeDataArrayListBuff,0,nDataLenth);  //拷贝P_stJudgeDataArrayListBuff数组里的数据到nTempData数组里
		x_c=(uint16_t)(nTempData[6]<<8|nTempData[5]);

		switch(x_c)//
		{
			case 0x0001:
			{
				memcpy(&P_stgamestatus.game_status,nTempData,JUDGE_GAME_STATE_DATA_LENGTH);    //拷贝比赛状态数据
			};break;
			case 0x0002:
			{
				memcpy(&P_stgamestatus.game_result,nTempData,JUDGE_GAME_RESULT_LENGTH);    //拷贝比赛结果数据**
			};break;
			case 0x0003:
			{
				memcpy(&P_stgamestatus.game_robot_HP,nTempData,JUDGE_GAME_ROBOT_HP_LENGTH);    //拷贝实时机器人血量数据
			}break;
			case 0x0101:
			{
				memcpy(&P_stgamestatus.event_data,nTempData,JUDGE_EVENT_DATA_LENGTH);    //拷贝场地事件数据
			}break;
			case 0x0104:
			{
				memcpy(&P_stgamestatus.referee_warning,nTempData,JUDGE_REFEREE_WARNING_LENGTH);    //拷贝场地事件数据**
			}break;
			case 0x0105:
			{
				memcpy(&P_stgamestatus.dart_remaining_time,nTempData,JUDGE_DART_STATUS_LENGTH);    //拷贝场地事件数据
			}break;
			case 0x0201:
			{
				memcpy(&P_stgamestatus.game_robot_status,nTempData,JUDGE_ROBOT_STAUS_LENGTH);    //拷贝场地事件数据
			}break;
			case 0x0202:
			{
				memcpy(&P_stgamestatus.power_heat_data,nTempData,JUDGE_POWER_DATA_LENGTH);    //拷贝场地事件数据
			}break;
			case 0x0203:
			{
				memcpy(&P_stgamestatus.game_robot_pos,nTempData,JUDGE_ROBOT_POS_LENGTH);    //拷贝场地事件数据
			}break;
			case 0x0204:
			{
				memcpy(&P_stgamestatus.buff,nTempData,JUDGE_ROBOT_BUFF_LENGTH);    //拷贝场地事件数据
			}break;
			case 0x0206:  
			{
				memcpy(&P_stgamestatus.robot_hurt,nTempData,JUDGE_ROBOT_HURT_LENGTH);    //拷贝场地事件数据**
			}break;
			case 0x0207:  
			{
				memcpy(&P_stgamestatus.shoot_data,nTempData,JUDGE_SHOOT_DATA_LENGTH);    //拷贝场地事件数据**
			}break;
			case 0x0208:
			{
				memcpy(&P_stgamestatus.projectile_allowance,nTempData,JUDGE_BULLET_REMAINING_LENGTH);    //拷贝场地事件数据
			}break;
			case 0x0209:
			{
				memcpy(&P_stgamestatus.rfid_status,nTempData,JUDGE_RFID_STATUS_LENGTH);    //拷贝场地事件数据
			}break;
			case 0x020A:
			{
				memcpy(&P_stgamestatus.dart_client_cmd,nTempData,JUDGE_DART_CMD_LENGTH);    //拷贝场地事件数据**
			}break;
			case 0x020B:
			{
				memcpy(&P_stgamestatus.ground_robot_position,nTempData,JUDGE_LOCATION_LENGTH);
			}break;
			case 0x020C:
			{
				memcpy(&P_stgamestatus.radar_mark_data,nTempData,JUDGE_MARK_LENGTH);
			}break;
			case 0x020D:
			{
				memcpy(&P_stgamestatus.Sentry_Data,nTempData,JUDGE_SENTRY_DATA_LENGTH_AUTOCHOOSE);
			}break;
            case 0x020E:
			{
				memcpy(&P_stgamestatus.radar_info,nTempData,JUDGE_RADAR_DATA_LENGTH_AUTOCHOOSE);
			}break;
			case 0x0301:
			{
				memcpy(&P_stgamestatus.robot_interaction,nTempData,JUDGE_ROBOT_DATA_SENDOTHER_LENGTH);
			}break;
            case 0x0302:
			{
				memcpy(&P_stgamestatus.custom_robot_data,nTempData,JUDGE_REMOTEW_DATA_LENGTH);
			}break;
			case 0x0303:
			{
				memcpy(&P_stgamestatus.map_command,nTempData,JUDGE_MAP_DATA_LENGTH);
			}break;
			case 0x0304:
			{
				memcpy(&P_stgamestatus.remote_control,nTempData,JUDGE_REMOTE_DATA_LENGTH);
			}break;
			case 0x0305:
			{
				memcpy(&P_stgamestatus.map_robot,nTempData,JUDGE_LIDARMAP_DATA_LENGTH);
			}break;
            case 0x0306:
			{
				memcpy(&P_stgamestatus.custom_client_data,nTempData,JUDGE_REMOTEW_SEND_DATA_LENGTH);
			}break;
            case 0x0307:
			{
				memcpy(&P_stgamestatus.map_data,nTempData,JUDGE_SENTRY_SEND_DATA_LENGTH);
			}break;
            case 0x0308:
			{
				memcpy(&P_stgamestatus.custom_info,nTempData,JUDGE_MAPRECEIVE_DATA_LENGTH);
			}break;
            case 0x0309:
			{
				memcpy(&P_stgamestatus.robot_custom_data,nTempData,JUDGE_REMOTEW_RECV_LENGTH);
			}break;
			case 0x0310:
			{
				memcpy(&P_stgamestatus.robot_custom_data_2,nTempData,JUDGE_ROBOT_SEND_CUSTOM_DATA_LENGTH);
			}break;
            
			default:
			{};break;
		}

	}	
}

bool RM_Judge_FindFrame(struct ArrayList * arrlist)
{
	int HeadIndex=0,length=0;
	if (RM_ArrayList_GetArrayLength(arrlist) == 0)	//长度为零则返回
	{
		return false;
	}
	HeadIndex = findValue(arrlist, 0xA5);	//查找帧头
	if (HeadIndex == -1)	//没找到帧头就删除所有缓冲区所有数据
	{
		deleteAllValue(arrlist);	
		return false;
	}
	else if (HeadIndex != 0)
	{
		if (HeadIndex > 1) //移除帧头前的所有数据
		{
			deleteRangeValue(arrlist, 0, HeadIndex-1);	
		}
	}
	if ((arrlist->total) < 5)	//帧头接收数据不完整，返回
	{
		return false;
	}
    length = RM_Judge_DataLength(arrlist);	//获取裁判系统数据长度 
	if(length == -1)
	{
		deleteAllValue(arrlist);
		return false;
	}
	if(!RM_Judge_CRC8Check((unsigned char *)(arrlist->qarr),5))	//帧头数据校验
	{
		deleteAllValue(arrlist);
		return false;
	}
	if ((arrlist->total) < length)	//数据不完整，可能出现了半包情况所以列表数据不清空，
	{
		return false;
	}
	if(!RM_Judge_CRC16Check((unsigned char *)(arrlist->qarr),length))	//全帧校验  出错可能是因为出现多帧粘包，并且上一帧数据不完整，需剔除
	{
		int lastHeadIndex=HeadIndex;
		HeadIndex=findValue(arrlist+lastHeadIndex,0xA5); //查找下一个帧头
		if (HeadIndex == -1)	//没找到帧头就删除所有缓冲区所有数据
		{
			deleteAllValue(arrlist);	
			return false;
		}
		else if (HeadIndex != 0)
		{
			if (HeadIndex > lastHeadIndex) //移除第一个帧头前的所有数据
			{
				deleteRangeValue(arrlist, lastHeadIndex, HeadIndex-1);	
			}
			
		}
		RM_ArrayList_DeleteAllValue(arrlist);
		return false;	
	}
	return true;
}

int RM_Judge_DataLength(struct ArrayList * arrlist)
{
	uint16_t len=0;
	uint16_t cmd=0;
	cmd=(uint16_t)(arrlist->qarr[6] << 8 | arrlist->qarr[5]);	//获取长度
	len = (uint16_t)(arrlist->qarr[2] << 8 | arrlist->qarr[1]);	//获取长度
    switch (cmd) //第三字节为序号  
	{
		case 0x0001: //比赛机器人状态
		{
			if(len==(JUDGE_GAME_STATE_DATA_LENGTH-9))
			{
				return JUDGE_GAME_STATE_DATA_LENGTH;
			}
		}
		case 0x0002: //伤害数据
		{
			if(len==(JUDGE_GAME_RESULT_LENGTH-9))
			{
				return JUDGE_GAME_RESULT_LENGTH;
			}
		}
		case 0x0003: //实时射击数据
		{
			if(len==(JUDGE_GAME_ROBOT_HP_LENGTH-9))
			{
				return JUDGE_GAME_ROBOT_HP_LENGTH;
			}
		}
		
//		case 0x0004: //实时功率和热量数据
//		{
//			if(len==(JUDGE_DART_STATUS_LENGTH-9))
//			{
//				return JUDGE_DART_STATUS_LENGTH;
//			}
//		}

		case 0x0101: //比赛结果数据 比赛结束时发送一次
		{
			if(len==(JUDGE_EVENT_DATA_LENGTH-9))
			{
				return JUDGE_EVENT_DATA_LENGTH;
			}
		}
		case 0x0104: //机器人位置和枪口朝向数据 
		{
			if(len==(JUDGE_REFEREE_WARNING_LENGTH-9))
			{
				return JUDGE_REFEREE_WARNING_LENGTH;
			}
		}
		case 0x0105: //0x0105飞镖发射口倒计时
		{
			if(len==(JUDGE_DART_STATUS_LENGTH-9))
			{
				return JUDGE_DART_STATUS_LENGTH;
			}
		}
		case 0x0201: //0x0201比赛机器人状态
		{
			if(len==(JUDGE_ROBOT_STAUS_LENGTH-9))
			{
				return JUDGE_ROBOT_STAUS_LENGTH;
			}
		}
		case 0x0202: //0x0202实时功率热量数据
		{
			if(len==(JUDGE_POWER_DATA_LENGTH-9))
			{
				return JUDGE_POWER_DATA_LENGTH;
			}
		}
		case 0x0203: //0x0203机器人位置数据
		{
			if(len==(JUDGE_ROBOT_POS_LENGTH-9))
			{
				return JUDGE_ROBOT_POS_LENGTH;
			}
		}
		case 0x0204://0x0204机器人增益
		{
			if(len==(JUDGE_ROBOT_BUFF_LENGTH-9))
			{
				return JUDGE_ROBOT_BUFF_LENGTH;
			}
		}
		case 0x0206: //0x0206伤害状态
		{
			if(len==(JUDGE_ROBOT_HURT_LENGTH-9))
			{
				return JUDGE_ROBOT_HURT_LENGTH;
			}
		}
		case 0x0207://0x0207实时射击信息
		{
			if(len==(JUDGE_SHOOT_DATA_LENGTH-9))
			{
				return JUDGE_SHOOT_DATA_LENGTH;
			}
		}
		case 0x0208://0x0208子弹剩余发射数
		{
			if(len==(JUDGE_BULLET_REMAINING_LENGTH-9))
			{
				return JUDGE_BULLET_REMAINING_LENGTH;
			}
		}
		case 0x0209: //0x0209机器人RFID状态
		{
			if(len==(JUDGE_RFID_STATUS_LENGTH-9))
			{
				return JUDGE_RFID_STATUS_LENGTH;
			}
		}
		case 0x020A: //0x020A飞镖机器人客户端数据
		{
			if(len==(JUDGE_DART_CMD_LENGTH-9))
			{
				return JUDGE_DART_CMD_LENGTH;
			}
		}
		case 0x020B://0x020B机器人位置数据
		{
			if(len==(JUDGE_LOCATION_LENGTH-9))
			{
				return JUDGE_LOCATION_LENGTH;
			}
		}
		case 0x020C://0x020C敌方机器人被雷达标记进度
		{
			if(len==(JUDGE_MARK_LENGTH-9))
			{
				return JUDGE_MARK_LENGTH;
			}
		}
		case 0x020D://哨兵自主决策信息同步 0x020D
		{
			if(len==(JUDGE_SENTRY_DATA_LENGTH_AUTOCHOOSE-9))
			{
				return JUDGE_SENTRY_DATA_LENGTH_AUTOCHOOSE;
			}
		}
		case 0x020E:
		{
			if(len==(JUDGE_RADAR_DATA_LENGTH_AUTOCHOOSE-9))
			{
				return JUDGE_RADAR_DATA_LENGTH_AUTOCHOOSE;
			}
		}
			case 0x0301://0x0301机器人交互数据
		{
			if(len==(JUDGE_ROBOT_DATA_SENDOTHER_LENGTH-9))
			{
				return JUDGE_ROBOT_DATA_SENDOTHER_LENGTH;
			}
		}
			case 0x0302:
		{
			if(len==(JUDGE_REMOTEW_DATA_LENGTH-9))
			{
				return JUDGE_REMOTEW_DATA_LENGTH;
			}
		}
			case 0x0303://0x0303选手端小地图交互数据
		{
			if(len==(JUDGE_MAP_DATA_LENGTH-9))
			{
				return JUDGE_MAP_DATA_LENGTH;
			}
		}
			case 0x0304://0x0304键鼠遥控数据
		{
			if(len==(JUDGE_REMOTE_DATA_LENGTH-9))
			{
				return JUDGE_REMOTE_DATA_LENGTH;
			}
		}				
			case 0x0305://0x0305	选手端小地图接收雷达数据
		{
			if(len==(JUDGE_LIDARMAP_DATA_LENGTH-9))
			{
				return JUDGE_LIDARMAP_DATA_LENGTH;
			}
		}
			case 0x0306://0x0306	自定义控制器与选手端交互数据
		{
			if(len==(JUDGE_REMOTEW_SEND_DATA_LENGTH-9))
			{
				return JUDGE_REMOTEW_SEND_DATA_LENGTH;
			}
		}
			case 0x0307://0x0307	选手端小地图接收哨兵或对应半自动控制机器人的路径信息
		{
			if(len==(JUDGE_SENTRY_SEND_DATA_LENGTH-9))
			{
				return JUDGE_SENTRY_SEND_DATA_LENGTH;
			}
		}
        	case 0x0308://0x0308	选手端小地图接收机器人数据
		{
			if(len==(JUDGE_MAPRECEIVE_DATA_LENGTH-9))
			{
				return JUDGE_MAPRECEIVE_DATA_LENGTH;
			}
		}

        	case 0x0309://0x0309	自定义控制器接收机器人数据
		{
			if(len==(JUDGE_REMOTEW_RECV_LENGTH-9))
			{
				return JUDGE_REMOTEW_RECV_LENGTH;
			}
		}
		default:
			break;
	}
	return -1;
}

void RM_Judge_DataDequeue(uint8_t* buffer, struct ArrayList * array, int offset, int size)
{
	int j = 0;
	for (int i = offset; i < offset + size; i++)	//拷贝数据
	{
		getValue(array,i ,buffer+j);
		j++;
	}
	deleteRangeValue(array, offset, offset+size);	//移除拷贝后的数据
}

void RM_Judge_DataEnqueue(unsigned char* buffer, struct ArrayList * array, int len)
{
	for (int i = 0; i < len; i++)
	{
		appendValue(array, buffer[i]);
	}
}

uint8_t opened_times = 0;
extern uint8_t fire_permission;
uint16_t this_time_count;
uint16_t last_time_count;
uint16_t diff_time_count;
uint16_t fire_flag_count = 0;
uint8_t aiming_permission = 0;
uint8_t aiming_count_flag =0;
uint8_t open_times = 0;
bool first_time_flag = 0;
uint8_t last_state = 1;
uint8_t current_state = 1;
extern bool init_flag;
void Judge_Task(void *pvParameters)
{
	uint32_t Judge_Task_lastwaketime = osKernelSysTick();
	for(;;)
	{
	  RM_Judge_DataDecodeByBuff(P_ucJudgeDataBuffer);
		
		this_time_count = DWT_GetTimeline_s();
		if(P_stgamestatus.game_status.game_status.game_progress == 4)
		{
			if(P_stgamestatus.dart_client_cmd.dart_client_cmd.dart_launch_opening_status == 0)
			{
				if((this_time_count - last_time_count) > 5)
					fire_flag_count = this_time_count;
				last_time_count = this_time_count;
				fire_permission = 1;
			}
			else
			{
				fire_permission = 0;
			}
				
		}
		
		else
		{
			fire_permission = 0;
		}
		
		
		diff_time_count = this_time_count - fire_flag_count;
		if(diff_time_count > 31)
			fire_permission = 0;
		
		
		
		
		/***    aiming permission   ***/
		if(init_flag == 1 && P_stgamestatus.game_status.game_status.game_progress == 4)
		{
			current_state = P_stgamestatus.dart_client_cmd.dart_client_cmd.dart_launch_opening_status;
			if(current_state != last_state)
				open_times ++;
			last_state = current_state;
		}
		if(P_stgamestatus.game_status.game_status.game_progress == 4)
		{
			if(P_stgamestatus.dart_client_cmd.dart_client_cmd.dart_launch_opening_status == 2)
			{
			  if(open_times == 1 || open_times == 5)
					aiming_permission = 1;
				else
					aiming_permission = 0;
			}
			else
				aiming_permission = 0;
		}
		
		if(fire_permission == 1)
			aiming_permission = 0;
		
		osDelayUntil(&Judge_Task_lastwaketime, 10);
	}
}


