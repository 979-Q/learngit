/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "motor_msg.h"
#include "motor.h"
#include "miniPC.h"
#include "judge.h"
#include "3507.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
uint8_t pin = 2;

TaskHandle_t xBOWTaskHandle = NULL;
TaskHandle_t xYAWTaskHandle = NULL;
TaskHandle_t xFullAUtoTaskHandle = NULL;

extern uint8_t times;
extern uint8_t flag;
uint8_t rtos_first_flag = 0;
float rtos_flag_angle = 0;

extern double target_angle;
extern uint8_t order;

extern UNSAFE_enum UNSAFE_Type;
extern SAFETY_enum BOW_SAFETY;
extern float unsafe_flag_angle;
bool init_flag = 0;
uint16_t init_counter = 0;
extern Motor_3507_Typedef Motor_3507;
uint8_t pin_E09_state = 9;
extern uint16_t motor_2006_dead_counter;

/* USER CODE END Variables */
osThreadId defaultTaskHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void const * argument);

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* Hook prototypes */
void vApplicationIdleHook(void);

/* USER CODE BEGIN 2 */
__weak void vApplicationIdleHook( void )
{
   /* vApplicationIdleHook() will only be called if configUSE_IDLE_HOOK is set
   to 1 in FreeRTOSConfig.h. It will be called on each iteration of the idle
   task. It is essential that code added to this hook function never attempts
   to block in any way (for example, call xQueueReceive() with a block time
   specified, or call vTaskDelay()). If the application makes use of the
   vTaskDelete() API function (as this demo application does) then it is also
   important that vApplicationIdleHook() is permitted to return to its calling
   function, because it is the responsibility of the idle task to clean up
   memory allocated by the kernel to any task that has since been deleted. */
	 
}
/* USER CODE END 2 */

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 128);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */


	xTaskCreate(	
	BOW_FullAuto,
	"BOW_FullAuto",
	1024,
	NULL,
	2,
	&xFullAUtoTaskHandle	
	);

//	xTaskCreate(	
//	A1_BOW_Ctrl,
//	"A1_BOW_Ctrl",
//	1024,
//	NULL,
//	2,
//	NULL	
//	);

//	xTaskCreate(	
//	Yaw_AimLock,
//	"Yaw_AimLock",
//	1024,
//	NULL,
//	2,
//	&xFullAUtoTaskHandle	
//	);
  
	xTaskCreate(
	Judge_Task,
	"Judge_Task",
	1024,
	NULL,
	2,
	NULL
	);


	xTaskCreate(
	Motor_3507_ChangeMagzine,
	"Motor_3507_ChangeMagzine",
	1024,
	NULL,
	2,
	NULL
	);
	
//	xTaskCreate(
//	Motor_3507_TestPidPramater,
//	"Motor_3507_TestPidPramater",
//	1024,
//	NULL,
//	2,
//	NULL
//	);

  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN StartDefaultTask */
	
  /* Infinite loop */
  for(;;)
  { 
		motor_2006_dead_counter ++;
		pin_E09_state = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_9);
		osDelay(1);
		if(init_flag == 0)
		{
			if(Motor_3507.Motor_3507_ReceData.state == 0)
			  Motor_3507_Init();
			init_counter ++;
			if(init_counter > 10000)
				init_flag = 1;
		}
 		  
    miniPC_send_data();	
	}
  
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
/* USER CODE END Application */
