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
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "oled.h"
#include "tb6612.h"
#include <stdio.h>
#include <stdlib.h>
#include <sys/_intsup.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

#define CMD_MOTOR_START "MSTART"
#define CMD_MOTOR_STOP "MSTOP"
#define CMD_MOTOR_SPEED "MSPEED"
#define CMD_MOTOR_DIR "MDIR"
#define CMD_MOTOR_GROUP_SPEED "MGSPEED"
#define CMD_GET_STATUS "GETSTATUS"

#define CMD_SET_MODE "AT+CWMODE=1\r\n"
#define CMD_JOIN_AP "AT+CWJAP=\"Anyya\",\"maojipeng1016\"\r\n"
#define CMD_SET_MUX "AT+CIPMUX=0\r\n"
#define CMD_START_CONN "AT+CIPSTART=\"TCP\",\"10.79.32.25\",3456\r\n"
#define CMD_SET_TOUCHUAN "AT+CIPMODE=1\r\n"
#define CMD_SET_TOUCH_START "AT+CIPSEND\r\n"

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
QuadMotor_TypeDef quad_motor;
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
uint8_t receiveData[32];
char commandBuffer[100];
uint8_t bufferIndex = 0;
uint8_t commandReceived = 0;
uint8_t receiveDataSize = sizeof(receiveData);
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
uint8_t ParseCommand(char *cmd);
void SendAck(const char *msg);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/**
 * @brief 解析WiFi接收到的命令
 * @param cmd 接收到的命令字符串
 * @return 解析结果
 */
uint8_t ParseCommand(char *cmd) {
  if (strncmp(cmd, CMD_MOTOR_START, strlen(CMD_MOTOR_START)) == 0) {
    // 启动所有电机
    TB6612_SetQuadSpeed(&quad_motor, 500, 500, 500, 500);
    return 1;
  } else if (strncmp(cmd, CMD_MOTOR_STOP, strlen(CMD_MOTOR_STOP)) == 0) {
    // 停止所有电机
    TB6612_StopAll(&quad_motor);
    return 1;
  } else if (strncmp(cmd, CMD_MOTOR_SPEED, 6) == 0) {
    // 设置各电机速度
    int speed_a, speed_b, speed_c, speed_d;
    if (sscanf(cmd, "MSPEED,%d,%d,%d,%d", &speed_a, &speed_b, &speed_c,
               &speed_d) == 4) {
      // 限制速度范围
      speed_a = (speed_a > 1000) ? 1000 : (speed_a < -1000) ? -1000 : speed_a;
      speed_b = (speed_b > 1000) ? 1000 : (speed_b < -1000) ? -1000 : speed_b;
      speed_c = (speed_c > 1000) ? 1000 : (speed_c < -1000) ? -1000 : speed_c;
      speed_d = (speed_d > 1000) ? 1000 : (speed_d < -1000) ? -1000 : speed_d;

      TB6612_SetQuadSpeed(&quad_motor, speed_a, speed_b, speed_c, speed_d);
      return 1;
    }
  } else if (strncmp(cmd, CMD_MOTOR_DIR, 4) == 0) {
    // 设置电机方向
    int dir_a, dir_b, dir_c, dir_d;
    if (sscanf(cmd, "MDIR,%d,%d,%d,%d", &dir_a, &dir_b, &dir_c, &dir_d) == 4) {
      // 获取当前速度，然后根据方向设置正负
      int current_a = TB6612_GetCurrentSpeed(&quad_motor.motor[MOTOR_A]);
      int current_b = TB6612_GetCurrentSpeed(&quad_motor.motor[MOTOR_B]);
      int current_c = TB6612_GetCurrentSpeed(&quad_motor.motor[MOTOR_C]);
      int current_d = TB6612_GetCurrentSpeed(&quad_motor.motor[MOTOR_D]);

      // 根据方向设置速度的正负
      int speed_a = (dir_a == 1) ? abs(current_a) : -abs(current_a);
      int speed_b = (dir_b == 1) ? abs(current_b) : -abs(current_b);
      int speed_c = (dir_c == 1) ? abs(current_c) : -abs(current_c);
      int speed_d = (dir_d == 1) ? abs(current_d) : -abs(current_d);

      TB6612_SetQuadSpeed(&quad_motor, speed_a, speed_b, speed_c, speed_d);
      return 1;
    }
  } else if (strncmp(cmd, CMD_MOTOR_GROUP_SPEED, 7) == 0) {
    // 设置组速度
    int group, speed;
    if (sscanf(cmd, "MGSPEED,%d,%d", &group, &speed) == 2) {
      // 限制速度范围
      speed = (speed > 1000) ? 1000 : (speed < -1000) ? -1000 : speed;
      TB6612_SetGroupSyncSpeed(&quad_motor, group, speed);
      return 1;
    }
  } else if (strncmp(cmd, CMD_GET_STATUS, strlen(CMD_GET_STATUS)) == 0) {
    // 发送状态信息
    char status_msg[100];
    sprintf(status_msg, "STATUS,A:%d,B:%d,C:%d,D:%d\r\n",
            TB6612_GetCurrentSpeed(&quad_motor.motor[MOTOR_A]),
            TB6612_GetCurrentSpeed(&quad_motor.motor[MOTOR_B]),
            TB6612_GetCurrentSpeed(&quad_motor.motor[MOTOR_C]),
            TB6612_GetCurrentSpeed(&quad_motor.motor[MOTOR_D]));
    HAL_UART_Transmit(&huart1, (uint8_t *)status_msg, strlen(status_msg),
                      10000);
    return 1;
  }
  HAL_UART_Transmit(&huart1, (uint8_t *)"ParseCommand Error", 18,
                    HAL_MAX_DELAY);
  return 0;
}

/**
 * @brief UART接收完成回调函数
 * @param huart UART句柄
 */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);

/**
 * @brief 发送确认信息
 */
void SendAck(const char *msg) {
  char ack[50];
  snprintf(ack, sizeof(ack), "ACK:%s\r\n", msg);
  HAL_UART_Transmit(&huart1, (uint8_t *)ack, strlen(ack), HAL_MAX_DELAY);
}

void init_wifi_connection(void) {
  // 设置模式
  HAL_UART_Transmit(&huart1, (uint8_t *)CMD_SET_MODE, strlen(CMD_SET_MODE),
                    10000);
  HAL_Delay(2000);

  // 连接AP
  HAL_UART_Transmit(&huart1, (uint8_t *)CMD_JOIN_AP, strlen(CMD_JOIN_AP),
                    10000);
  HAL_Delay(5000); // 增加等待时间

  // 设置多路连接模式
  HAL_UART_Transmit(&huart1, (uint8_t *)CMD_SET_MUX, strlen(CMD_SET_MUX),
                    10000);
  HAL_Delay(1000);

  // 设置透传模式
  HAL_UART_Transmit(&huart1, (uint8_t *)CMD_SET_TOUCHUAN,
                    strlen(CMD_SET_TOUCHUAN), 10000);
  HAL_Delay(1000);

  // 连接服务器
  HAL_UART_Transmit_IT(&huart1, (uint8_t *)CMD_START_CONN,
                       strlen(CMD_START_CONN));
  HAL_Delay(10000); // 增加等待时间

  // 启动透传
  HAL_UART_Transmit(&huart1, (uint8_t *)CMD_SET_TOUCH_START,
                    strlen(CMD_SET_TOUCH_START), HAL_MAX_DELAY);
  HAL_Delay(1000);
  HAL_UART_Receive_IT(&huart1, receiveData, sizeof(receiveData));
  HAL_Delay(1000);
  HAL_UART_Transmit(&huart1, (uint8_t *)"System Ready", strlen("System Ready"),
                    HAL_MAX_DELAY);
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
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

  OLED_Init();

  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);

  TB6612_Init(&quad_motor);

  TB6612_MotorInit(&quad_motor.motor[MOTOR_A], GPIOA, GPIO_PIN_4, GPIOA,
                   GPIO_PIN_5, &htim2, TIM_CHANNEL_1);

  TB6612_MotorInit(&quad_motor.motor[MOTOR_B], GPIOA, GPIO_PIN_6, GPIOA,
                   GPIO_PIN_7, &htim2, TIM_CHANNEL_2);

  TB6612_MotorInit(&quad_motor.motor[MOTOR_C], GPIOB, GPIO_PIN_0, GPIOB,
                   GPIO_PIN_1, &htim2, TIM_CHANNEL_3);

  TB6612_MotorInit(&quad_motor.motor[MOTOR_D], GPIOB, GPIO_PIN_10, GPIOB,
                   GPIO_PIN_11, &htim2, TIM_CHANNEL_4);

  HAL_Delay(1000);

  init_wifi_connection();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1) {

    if (commandReceived) {
      HAL_UART_Transmit_IT(&huart1, (uint8_t *)"StartParse",
                           strlen(CMD_SET_TOUCH_START));
      commandReceived = 0;
      if (ParseCommand(commandBuffer)) {
        SendAck("OK");
      } else {
        SendAck("ERROR");
      }
    }

    HAL_Delay(10);

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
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

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART1) {
    HAL_UART_Transmit_IT(&huart1, (uint8_t *)"Successfully Callback",
                         strlen("Successfully Callback"));
    // 处理接收到的所有字节
    for (int i = 0; i < receiveDataSize; i++) {
      // 只有在接收到换行符或回车符时才处理命令
      if (receiveData[i] == '\n' || receiveData[i] == '\r') {
        if (bufferIndex > 0) { 
          commandBuffer[bufferIndex] = '\0'; // 添加字符串结束符
          commandReceived = 1;
          bufferIndex = 0;
          HAL_UART_Transmit_IT(&huart1, (uint8_t *)"Received Command",
                               strlen("Received Command"));
        }
      } else {
        // 添加到缓冲区
        HAL_UART_Transmit_IT(&huart1, (uint8_t *)"S", strlen("S"));
        if (bufferIndex < sizeof(commandBuffer) - 1) {
          commandBuffer[bufferIndex++] = receiveData[i];
        }
      }
    }

    // 重新启动接收
    HAL_UART_Receive_IT(&huart1, receiveData, receiveDataSize);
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
  while (1) {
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
  /* User can add his own implementation to report the file name and line
     number, ex: printf("Wrong parameters value: file %s on line %d\r\n", file,
     line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
