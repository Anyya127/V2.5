#ifndef __TB6612_H
#define __TB6612_H

#include "stm32f1xx_hal.h"
#include <stdbool.h>

/* 电机编号定义 */
#define MOTOR_A 0
#define MOTOR_B 1
#define MOTOR_C 2
#define MOTOR_D 3
#define MOTOR_NUM 4

/* 电机运行模式定义 */
#define MOTOR_MODE_STOP 0
#define MOTOR_MODE_FORWARD 1
#define MOTOR_MODE_BACKWARD 2
#define MOTOR_MODE_COAST 3

/* PWM参数定义 */
#define PWM_MAX_DUTY 1000
#define PWM_MIN_DUTY 0

/* 电机结构体 */
typedef struct {
  GPIO_TypeDef *AIN1_Port;
  uint16_t AIN1_Pin;
  GPIO_TypeDef *AIN2_Port;
  uint16_t AIN2_Pin;
  TIM_HandleTypeDef *PWM_Timer;
  uint32_t PWM_Channel;

  int16_t current_speed;
  int16_t target_speed;
  uint8_t current_mode;
  uint8_t enabled;
  int16_t max_speed;
  int16_t min_speed;
  uint8_t brake_strength;
} Motor_TypeDef;

/* 四电机控制结构体 */
typedef struct {
  Motor_TypeDef motor[MOTOR_NUM];
  int16_t speed_difference_ab;
  int16_t speed_difference_cd;
  uint8_t sync_enabled_ab;
  uint8_t sync_enabled_cd;
} QuadMotor_TypeDef;

/* 初始化函数 */
void TB6612_Init(QuadMotor_TypeDef *quad_motor);
void TB6612_MotorInit(Motor_TypeDef *motor, GPIO_TypeDef *ain1_port,
                      uint16_t ain1_pin, GPIO_TypeDef *ain2_port,
                      uint16_t ain2_pin, TIM_HandleTypeDef *pwm_tim,
                      uint32_t pwm_channel);

/* 基础控制函数 */
void TB6612_SetMotorSpeed(Motor_TypeDef *motor, int16_t speed);
void TB6612_SetMotorMode(Motor_TypeDef *motor, uint8_t mode);
void TB6612_StopMotor(Motor_TypeDef *motor);
void TB6612_BrakeMotor(Motor_TypeDef *motor);
void TB6612_CoastMotor(Motor_TypeDef *motor);
void TB6612_EnableMotor(Motor_TypeDef *motor, uint8_t enable);

/* 四电机控制函数 */
void TB6612_SetQuadSpeed(QuadMotor_TypeDef *quad_motor, int16_t speed_a,
                         int16_t speed_b, int16_t speed_c, int16_t speed_d);
void TB6612_SetGroupSyncSpeed(QuadMotor_TypeDef *quad_motor, uint8_t group,
                              int16_t speed);
void TB6612_SetGroupSpeedDiff(QuadMotor_TypeDef *quad_motor, uint8_t group,
                              int16_t diff);
void TB6612_StopAll(QuadMotor_TypeDef *quad_motor);
void TB6612_BrakeAll(QuadMotor_TypeDef *quad_motor);

/* 配置函数 */
void TB6612_SetSpeedLimit(Motor_TypeDef *motor, int16_t min_speed,
                          int16_t max_speed);
void TB6612_SetBrakeStrength(Motor_TypeDef *motor, uint8_t strength);
void TB6612_SetDeadZone(Motor_TypeDef *motor, uint16_t deadzone);

/* 状态获取函数 */
int16_t TB6612_GetCurrentSpeed(Motor_TypeDef *motor);
uint8_t TB6612_GetCurrentMode(Motor_TypeDef *motor);
bool TB6612_IsMotorEnabled(Motor_TypeDef *motor);

#endif /* __TB6612_DRIVER_H */
