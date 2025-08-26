/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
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
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SERVO_PERIOD 20000   // 20ms period (us)
#define SERVO_MIN_PULSE 500  // pulse width for angle 0 (us)
#define SERVO_MAX_PULSE 2500 // pulse width for angle 180 (us)

// 校准参数
#define YAW_ROTATE_SPEED 2000     // 正向旋转速度
#define YAW_ROTATE_SPEED_NEG 1000 // 反向旋转速度
#define YAW_STOP 1500             // 停止状态

// 校准参数（需要根据实际测试调整）
static float yaw_degrees_per_second = 130.0f; // 每秒旋转角度（示例值）
static uint16_t current_yaw_angle = 180;      // 当前角度

#define ID_YAW 0  // PA0: 360 yaw
#define ID_ARM1 1 // PA1: 180 shoulder
#define ID_ARM2 2 // PA2: 180 elbow
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
uint8_t rx_byte;
uint8_t rx_buf[64];
uint16_t rx_head = 0, rx_tail = 0;
volatile uint8_t rx_flag;

// 添加舵机角度跟踪变量
static uint16_t current_arm1_angle = 90;  // 大臂当前角度
static uint16_t current_arm2_angle = 90; // 小臂当前角度

// 添加Yaw控制状态变量
volatile uint8_t yaw_control_active = 0; // Yaw控制是否激活
volatile uint32_t yaw_start_time = 0;    // 控制开始时间
volatile uint32_t yaw_target_time = 0;   // 目标完成时间
volatile uint16_t yaw_target_angle = 0;  // 目标角度
volatile int16_t yaw_angle_diff = 0;     // 角度差值
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// 检查系统时钟函数
void CheckSystemClock(void)
{
  char msg[100];
  uint32_t sys_clk = HAL_RCC_GetSysClockFreq();
  uint32_t hclk = HAL_RCC_GetHCLKFreq();
  uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
  uint32_t pclk2 = HAL_RCC_GetPCLK2Freq();

  sprintf(msg, "SYS_CLK: %lu, HCLK: %lu, PCLK1: %lu, PCLK2: %lu\r\n",
          sys_clk, hclk, pclk1, pclk2);
  HAL_UART_Transmit(&huart1, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
}

// 检查TIM2配置
void CheckTIM2Config(void) {
    char msg[100];
    
    sprintf(msg, "TIM2 State: %lu\r\n", (uint32_t)htim2.State);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
    
    sprintf(msg, "TIM2 CH1 CCR: %lu\r\n", __HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_1));
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
    
    sprintf(msg, "TIM2 CH2 CCR: %lu\r\n", __HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_2));
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
    
    sprintf(msg, "TIM2 CH3 CCR: %lu\r\n", __HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_3));
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
    
    sprintf(msg, "TIM2 ARR: %lu\r\n", htim2.Instance->ARR);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
}

// 角度到时间转换 - 增强版
uint32_t AngleToTimeMs(uint16_t angle)
{
  // 添加输入验证
  if (angle > 360)
    angle = 360;

  // 时间(ms) = 角度 / (角度/秒) * 1000
  float time_ms = (float)angle / yaw_degrees_per_second * 1000.0f;

  // 添加范围检查
  if (time_ms < 0)
    time_ms = 0;
  if (time_ms > 60000)
    time_ms = 60000; // 最大1分钟

  return (uint32_t)time_ms;
}

// 启动Yaw角度控制（非阻塞）
void StartYawAngleControl(uint16_t target_angle)
{
  char debug_msg[100];

  sprintf(debug_msg, "Start Yaw Control: target=%d, current=%d\r\n",
          target_angle, current_yaw_angle);
  HAL_UART_Transmit(&huart1, (uint8_t *)debug_msg, strlen(debug_msg), HAL_MAX_DELAY);

  if (target_angle > 360)
    target_angle = 360;

  yaw_target_angle = target_angle;
  yaw_angle_diff = (int16_t)target_angle - (int16_t)current_yaw_angle;

  if (yaw_angle_diff == 0)
  {
    char msg[] = "No movement needed\r\n";
    HAL_UART_Transmit(&huart1, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
    return;
  }

  uint32_t delay_time;
  if (yaw_angle_diff > 0)
  {
    // 正向旋转
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, YAW_ROTATE_SPEED);
    char msg[] = "Yaw: Positive rotation\r\n";
    HAL_UART_Transmit(&huart1, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
    delay_time = AngleToTimeMs(yaw_angle_diff);
  }
  else
  {
    // 反向旋转
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, YAW_ROTATE_SPEED_NEG);
    char msg[] = "Yaw: Negative rotation\r\n";
    HAL_UART_Transmit(&huart1, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
    delay_time = AngleToTimeMs(-yaw_angle_diff);
  }

  // 限制最大延时时间
  if (delay_time > 10000)
    delay_time = 10000;

  // 设置控制参数
  yaw_start_time = HAL_GetTick();
  yaw_target_time = yaw_start_time + delay_time;
  yaw_control_active = 1; // 激活控制

  sprintf(debug_msg, "Control activated: delay=%lu ms, target_time=%lu\r\n",
          delay_time, yaw_target_time);
  HAL_UART_Transmit(&huart1, (uint8_t *)debug_msg, strlen(debug_msg), HAL_MAX_DELAY);
}

// 在主循环中检查并完成Yaw控制
void CheckYawControlComplete(void)
{
  if (yaw_control_active)
  {
    uint32_t current_time = HAL_GetTick();

    // 检查是否到达目标时间
    if (current_time >= yaw_target_time ||
        // 处理计时器溢出情况
        (yaw_target_time < yaw_start_time && current_time < yaw_start_time))
    {

      char msg[] = "Stopping Yaw motor...\r\n";
      HAL_UART_Transmit(&huart1, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);

      // 停止舵机
      __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, YAW_STOP);

      // 短暂延时确保停止
      HAL_Delay(50);

      // 更新当前角度
      current_yaw_angle = yaw_target_angle;

      // 清除控制状态
      yaw_control_active = 0;

      char complete_msg[] = "*** Yaw movement COMPLETE ***\r\n";
      HAL_UART_Transmit(&huart1, (uint8_t *)complete_msg, strlen(complete_msg), HAL_MAX_DELAY);
    }
    else
    {
      // 可选：输出进度信息（不要太频繁）
      static uint32_t last_progress_time = 0;
      if (current_time - last_progress_time > 500)
      { // 每500ms输出一次
        char progress_msg[60];
        sprintf(progress_msg, "Yaw progress: %lu/%lu ms\r\n",
                current_time - yaw_start_time, yaw_target_time - yaw_start_time);
        HAL_UART_Transmit(&huart1, (uint8_t *)progress_msg, strlen(progress_msg), HAL_MAX_DELAY);
        last_progress_time = current_time;
      }
    }
  }
}
/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  // 初始化设置
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, YAW_STOP); // Yaw轴初始化为停止状态
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 1500);     // 大臂初始化为90度
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 1500);     // 小臂初始化为90度

  // 启动PWM
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);

  // 串口接收初始化
  HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
  CheckSystemClock(); // 检查时钟
  CheckTIM2Config();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  uint32_t last_heartbeat = 0;
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    // 检查Yaw控制是否完成
    CheckYawControlComplete();

    // 心跳检测 - 显示所有舵机角度
    if (HAL_GetTick() - last_heartbeat > 1000)
    {
      char heartbeat[100];
      sprintf(heartbeat, "System alive | Yaw: %d | Arm1: %d | Arm2: %d\r\n",
              current_yaw_angle, current_arm1_angle, current_arm2_angle);
      HAL_UART_Transmit(&huart1, (uint8_t *)heartbeat, strlen(heartbeat), HAL_MAX_DELAY);
      last_heartbeat = HAL_GetTick();
    }

    // 短暂延时，让出CPU时间
    HAL_Delay(10);
  }
  /* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
   * in the RCC_OscInitTypeDef structure.
   */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

// 脉冲宽度转换函数
uint32_t AngleToPulse(uint16_t angle) {
    if(angle > 180) angle = 180;
    return SERVO_MIN_PULSE + (angle * (SERVO_MAX_PULSE - SERVO_MIN_PULSE)) / 180;
}

// 指令处理函数
void ProcessCommand(char* cmd) {
    uint8_t id;
    int16_t value;
    
    if (sscanf(cmd, "%hhu %hd", &id, &value) == 2) {
        switch(id) {
            case ID_YAW:
                if (value >= 0 && value <= 360) {
                    // 如果已经有控制在进行，先停止
                    if(yaw_control_active) {
                        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, YAW_STOP);
                        yaw_control_active = 0;
                        char msg[] = "Previous Yaw control cancelled\r\n";
                        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
                    }
                    StartYawAngleControl(value);
                } else {
                    char msg[] = "Invalid YAW angle (0-360)\r\n";
                    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
                }
                break;
                
            case ID_ARM1:
                if (value >= 0 && value <= 180) {
                    uint32_t pulse = AngleToPulse(value);
                    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pulse);
                    current_arm1_angle = value;  // 更新角度跟踪
                    
                    // 添加调试信息
                    char msg[80];
                    sprintf(msg, "ARM1: %d degrees, PWM: %lu\r\n", value, pulse);
                    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
                } else {
                    char msg[] = "Invalid ARM1 angle (0-180)\r\n";
                    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
                }
                break;
                
            case ID_ARM2:
                if (value >= 0 && value <= 180) {
                    uint32_t pulse = AngleToPulse(value);
                    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, pulse);
                    current_arm2_angle = value;  // 更新角度跟踪
                    
                    // 添加调试信息
                    char msg[80];
                    sprintf(msg, "ARM2: %d degrees, PWM: %lu\r\n", value, pulse);
                    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
                } else {
                    char msg[] = "Invalid ARM2 angle (0-180)\r\n";
                    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
                }
                break;
                
            default:
                char msg[] = "Invalid ID\r\n";
                HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
                break;
        }
    } else {
        char msg[] = "Invalid command format\r\n";
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
    }
}

// 串口接收完成回调
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    static char cmd_buffer[32];
    static uint8_t cmd_len = 0;
    
    if (huart == &huart1) {
        if (rx_byte == '\n' || rx_byte == '\r') {
            cmd_buffer[cmd_len] = '\0';  // 字符串结束
            
            if (cmd_len > 0) {
                ProcessCommand(cmd_buffer);  // 处理命令
            }
            
            cmd_len = 0;  // 重置缓冲区
        } else if (cmd_len < sizeof(cmd_buffer) - 1) {
            cmd_buffer[cmd_len++] = rx_byte;  // 存储字符
        }
        
        // 重新开启接收
        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    }
}
/* USER CODE END 4 */

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
/**
 * @brief  Reports the name of the source file and the source line number
 *         where the assert_param error has occurred.
 * @param  file: pointer to the source file name
 * @param  line: assert_param error line source number
 * @retval None
 */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */