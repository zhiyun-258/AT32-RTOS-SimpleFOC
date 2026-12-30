/* add user code begin Header */
/**
 ******************************************************************************
 * File Name          : freertos_app.c
 * Description        : Code for freertos applications
 */
/* add user code end Header */

/* Includes ------------------------------------------------------------------*/
#include "freertos_app.h"

/* private includes ----------------------------------------------------------*/
/* add user code begin private includes */
#include "my_led.h"
#include "my_usart.h"
#include "motor_app.h"
#include "my_key.h"
/* add user code end private includes */

/* private typedef -----------------------------------------------------------*/
/* add user code begin private typedef */

/* add user code end private typedef */

/* private define ------------------------------------------------------------*/
/* add user code begin private define */

/* add user code end private define */

/* private macro -------------------------------------------------------------*/
/* add user code begin private macro */

/* add user code end private macro */

/* private variables ---------------------------------------------------------*/
/* add user code begin private variables */

/* add user code end private variables */

/* private function prototypes --------------------------------------------*/
/* add user code begin function prototypes */

/* add user code end function prototypes */

/* private user code ---------------------------------------------------------*/
/* add user code begin 0 */

/* add user code end 0 */

/* task handler */
TaskHandle_t my_task01_handle;

/* Idle task control block and stack */
static StackType_t idle_task_stack[configMINIMAL_STACK_SIZE];
static StackType_t timer_task_stack[configTIMER_TASK_STACK_DEPTH];

static StaticTask_t idle_task_tcb;
static StaticTask_t timer_task_tcb;

/* External Idle and Timer task static memory allocation functions */
extern void vApplicationGetIdleTaskMemory( StaticTask_t ** ppxIdleTaskTCBBuffer, StackType_t ** ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );
extern void vApplicationGetTimerTaskMemory( StaticTask_t ** ppxTimerTaskTCBBuffer, StackType_t ** ppxTimerTaskStackBuffer, uint32_t * pulTimerTaskStackSize );

/*
  vApplicationGetIdleTaskMemory gets called when configSUPPORT_STATIC_ALLOCATION
  equals to 1 and is required for static memory allocation support.
*/
void vApplicationGetIdleTaskMemory( StaticTask_t ** ppxIdleTaskTCBBuffer, StackType_t ** ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &idle_task_tcb;
  *ppxIdleTaskStackBuffer = &idle_task_stack[0];
  *pulIdleTaskStackSize = (uint32_t)configMINIMAL_STACK_SIZE;
}
/*
  vApplicationGetTimerTaskMemory gets called when configSUPPORT_STATIC_ALLOCATION
  equals to 1 and is required for static memory allocation support.
*/
void vApplicationGetTimerTaskMemory( StaticTask_t ** ppxTimerTaskTCBBuffer, StackType_t ** ppxTimerTaskStackBuffer, uint32_t * pulTimerTaskStackSize )
{
  *ppxTimerTaskTCBBuffer = &timer_task_tcb;
  *ppxTimerTaskStackBuffer = &timer_task_stack[0];
  *pulTimerTaskStackSize = (uint32_t)configTIMER_TASK_STACK_DEPTH;
}

/* add user code begin 1 */
extern void usart1_rx_task(void *argument);
extern void Motor_control_task(void *argument);
extern void Motor_vofa_task(void *argument);
extern void usart1_tx_task(void *argument);
extern void Watchdog_Task(void *argument);

TaskHandle_t usart1_rx_task_handle;
TaskHandle_t usart1_tx_task_handle;
TaskHandle_t Motor_control_task_handle;
TaskHandle_t Motor_vofa_task_handle;
TaskHandle_t Watchdog_Task_handle;

/* add user code end 1 */

/**
  * @brief  initializes all task.
  * @param  none
  * @retval none
  */
void freertos_task_create(void)
{
  /* create my_task01 task */
  xTaskCreate(my_task01_func,
              "my_task01",
              128,
              NULL,
              0,
              &my_task01_handle);
}

/**
  * @brief  freertos init and begin run.
  * @param  none
  * @retval none
  */
void wk_freertos_init(void)
{
  /* add user code begin freertos_init 0 */

  /* add user code end freertos_init 0 */

  /* enter critical */
  taskENTER_CRITICAL();

  freertos_task_create();
	
  /* add user code begin freertos_init 1 */
  usart_queue_semaphero_init();
  Motor_OS_init();
  key_start();
  if (xTaskCreate(usart1_rx_task, "usart1_rx_task", 256, NULL, 1, &usart1_rx_task_handle) != pdPASS)
  {
    while (1)
      ;
  }
  if (xTaskCreate(usart1_tx_task, "usart1_tx_task", 256, NULL, 1, &usart1_tx_task_handle) != pdPASS)
  {
    while (1)
      ;
  }
  if (xTaskCreate(Motor_control_task, "Motor_control_task", 256, NULL, 1, &Motor_control_task_handle) != pdPASS)
  {
    while (1)
      ;
  }
  if (xTaskCreate(Motor_vofa_task, "Motor_vofa_task", 256, NULL, 1, &Motor_vofa_task_handle) != pdPASS)
  {
    while (1)
      ;
  }
  if (xTaskCreate(Watchdog_Task, " Watchdog_Task", 256, NULL, 1, &Watchdog_Task_handle) != pdPASS)
  {
    while (1)
      ;
  }
  /* add user code end freertos_init 1 */

  /* exit critical */
  taskEXIT_CRITICAL();

  /* start scheduler */
  vTaskStartScheduler();
}

/**
  * @brief my_task01 function.
  * @param  none
  * @retval none
  */
void my_task01_func(void *pvParameters)
{
  /* add user code begin my_task01_func 0 */

  /* add user code end my_task01_func 0 */

  /* add user code begin my_task01_func 2 */

  /* add user code end my_task01_func 2 */

  /* Infinite loop */
  while(1)
  {
  /* add user code begin my_task01_func 1 */
    // led_toggle();
    extern QueueHandle_t key_event_queue;
    KeyEvent_t event;
    // 按键消费者
    if (key_event_queue != NULL && xQueueReceive(key_event_queue, &event, portMAX_DELAY) == pdPASS)
    {
      if (event.id == KEY_ID_1 && event.type == KEY_EVENT_PRESS)
      {
        led_toggle();
      }
      else if (event.id == KEY_ID_2 && event.type == KEY_EVENT_PRESS)
      {
        led_toggle();
      }
    }
    /* add user code begin 3 */
    vTaskDelay(500);

    /* add user code end my_task01_func 1 */
  }
}


/* add user code begin 2 */

/* add user code end 2 */

