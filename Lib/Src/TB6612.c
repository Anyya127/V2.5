#include "TB6612.h"
#include <stdlib.h>

static uint16_t motor_deadzone = 30;

/* 内部函数：应用速度限制 */
static int16_t _ApplySpeedLimit(Motor_TypeDef *motor, int16_t speed) {
  if (speed > motor->max_speed)
    return motor->max_speed;
  if (speed < -motor->max_speed)
    return -motor->max_speed;
  if (abs(speed) < motor->min_speed)
    return 0;
  return speed;
}

/* 内部函数：设置PWM占空比 */
static void _SetMotorPWM(Motor_TypeDef *motor, uint16_t pwm_value) {
  if (pwm_value > PWM_MAX_DUTY)
    pwm_value = PWM_MAX_DUTY;
  if (pwm_value > 0 && pwm_value < motor_deadzone)
    pwm_value = motor_deadzone;
  __HAL_TIM_SET_COMPARE(motor->PWM_Timer, motor->PWM_Channel, pwm_value);
}

/* 内部函数：设置电机方向 */
static void _SetMotorDirection(Motor_TypeDef *motor, uint8_t direction) {
  switch (direction) {
  case MOTOR_MODE_FORWARD:
    HAL_GPIO_WritePin(motor->AIN1_Port, motor->AIN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(motor->AIN2_Port, motor->AIN2_Pin, GPIO_PIN_RESET);
    break;
  case MOTOR_MODE_BACKWARD:
    HAL_GPIO_WritePin(motor->AIN1_Port, motor->AIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(motor->AIN2_Port, motor->AIN2_Pin, GPIO_PIN_SET);
    break;
  case MOTOR_MODE_STOP:
    HAL_GPIO_WritePin(motor->AIN1_Port, motor->AIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(motor->AIN2_Port, motor->AIN2_Pin, GPIO_PIN_RESET);
    break;
  default:
    break;
  }
}

/* 初始化四电机系统 */
void TB6612_Init(QuadMotor_TypeDef *quad_motor) {
  if (quad_motor == NULL)
    return;

  quad_motor->speed_difference_ab = 0;
  quad_motor->speed_difference_cd = 0;
  quad_motor->sync_enabled_ab = 0;
  quad_motor->sync_enabled_cd = 0;
}

/* 初始化单个电机 */
void TB6612_MotorInit(Motor_TypeDef *motor, GPIO_TypeDef *ain1_port,
                      uint16_t ain1_pin, GPIO_TypeDef *ain2_port,
                      uint16_t ain2_pin, TIM_HandleTypeDef *pwm_tim,
                      uint32_t pwm_channel) {
  if (motor == NULL)
    return;

  motor->AIN1_Port = ain1_port;
  motor->AIN1_Pin = ain1_pin;
  motor->AIN2_Port = ain2_port;
  motor->AIN2_Pin = ain2_pin;
  motor->PWM_Timer = pwm_tim;
  motor->PWM_Channel = pwm_channel;

  motor->current_speed = 0;
  motor->target_speed = 0;
  motor->current_mode = MOTOR_MODE_STOP;
  motor->enabled = 1;
  motor->max_speed = PWM_MAX_DUTY;
  motor->min_speed = 0;
  motor->brake_strength = 100;

  _SetMotorDirection(motor, MOTOR_MODE_STOP);
  _SetMotorPWM(motor, 0);
}

/* 设置电机速度 */
void TB6612_SetMotorSpeed(Motor_TypeDef *motor, int16_t speed) {
  if (motor == NULL || !motor->enabled)
    return;

  motor->target_speed = _ApplySpeedLimit(motor, speed);
  motor->current_speed = motor->target_speed;

  if (motor->current_speed > 0) {
    _SetMotorDirection(motor, MOTOR_MODE_FORWARD);
    _SetMotorPWM(motor, (uint16_t)motor->current_speed);
  } else if (motor->current_speed < 0) {
    _SetMotorDirection(motor, MOTOR_MODE_BACKWARD);
    _SetMotorPWM(motor, (uint16_t)(-motor->current_speed));
  } else {
    if (motor->current_mode == MOTOR_MODE_FORWARD ||
        motor->current_mode == MOTOR_MODE_BACKWARD) {
      TB6612_BrakeMotor(motor);
    } else {
      _SetMotorDirection(motor, MOTOR_MODE_STOP);
      _SetMotorPWM(motor, 0);
    }
  }
}

/* 设置电机模式 */
void TB6612_SetMotorMode(Motor_TypeDef *motor, uint8_t mode) {
  if (motor == NULL || !motor->enabled)
    return;

  switch (mode) {
  case MOTOR_MODE_FORWARD:
    _SetMotorDirection(motor, MOTOR_MODE_FORWARD);
    _SetMotorPWM(motor, (uint16_t)abs(motor->current_speed));
    break;
  case MOTOR_MODE_BACKWARD:
    _SetMotorDirection(motor, MOTOR_MODE_BACKWARD);
    _SetMotorPWM(motor, (uint16_t)abs(motor->current_speed));
    break;
  case MOTOR_MODE_STOP:
    TB6612_BrakeMotor(motor);
    break;
  case MOTOR_MODE_COAST:
    TB6612_CoastMotor(motor);
    break;
  default:
    break;
  }
  motor->current_mode = mode;
}

/* 制动电机 */
void TB6612_BrakeMotor(Motor_TypeDef *motor) {
  if (motor == NULL)
    return;

  _SetMotorDirection(motor, MOTOR_MODE_STOP);
  if (motor->brake_strength > 0) {
    uint16_t brake_pwm = (motor->brake_strength * PWM_MAX_DUTY) / 100;
    _SetMotorPWM(motor, brake_pwm);
  } else {
    _SetMotorPWM(motor, 0);
  }

  motor->current_speed = 0;
  motor->target_speed = 0;
  motor->current_mode = MOTOR_MODE_STOP;
}

/* 惯性滑行 */
void TB6612_CoastMotor(Motor_TypeDef *motor) {
  if (motor == NULL)
    return;

  _SetMotorPWM(motor, 0);
  motor->current_speed = 0;
  motor->target_speed = 0;
  motor->current_mode = MOTOR_MODE_COAST;
}

/* 使能/禁用电机 */
void TB6612_EnableMotor(Motor_TypeDef *motor, uint8_t enable) {
  if (motor == NULL)
    return;

  motor->enabled = enable;
  if (!enable) {
    TB6612_BrakeMotor(motor);
  }
}

/* 设置四电机速度 */
void TB6612_SetQuadSpeed(QuadMotor_TypeDef *quad_motor, int16_t speed_a,
                         int16_t speed_b, int16_t speed_c, int16_t speed_d) {
  if (quad_motor == NULL)
    return;

  TB6612_SetMotorSpeed(&quad_motor->motor[MOTOR_A], speed_a);
  TB6612_SetMotorSpeed(&quad_motor->motor[MOTOR_B], speed_b);
  TB6612_SetMotorSpeed(&quad_motor->motor[MOTOR_C], speed_c);
  TB6612_SetMotorSpeed(&quad_motor->motor[MOTOR_D], speed_d);

  quad_motor->speed_difference_ab = speed_a - speed_b;
  quad_motor->speed_difference_cd = speed_c - speed_d;
}

/* 设置组同步速度 */
void TB6612_SetGroupSyncSpeed(QuadMotor_TypeDef *quad_motor, uint8_t group,
                              int16_t speed) {
  if (quad_motor == NULL)
    return;

  if (group == 0) { // AB组
    quad_motor->sync_enabled_ab = 1;
    TB6612_SetMotorSpeed(&quad_motor->motor[MOTOR_A], speed);
    TB6612_SetMotorSpeed(&quad_motor->motor[MOTOR_B], speed);
    quad_motor->speed_difference_ab = 0;
  } else { // CD组
    quad_motor->sync_enabled_cd = 1;
    TB6612_SetMotorSpeed(&quad_motor->motor[MOTOR_C], speed);
    TB6612_SetMotorSpeed(&quad_motor->motor[MOTOR_D], speed);
    quad_motor->speed_difference_cd = 0;
  }
}

/* 设置组内转速差 */
void TB6612_SetGroupSpeedDiff(QuadMotor_TypeDef *quad_motor, uint8_t group,
                              int16_t diff) {
  if (quad_motor == NULL)
    return;

  if (group == 0) { // AB组
    quad_motor->speed_difference_ab = diff;
    if (quad_motor->sync_enabled_ab) {
      int16_t avg_speed = (quad_motor->motor[MOTOR_A].current_speed +
                           quad_motor->motor[MOTOR_B].current_speed) /
                          2;
      int16_t speed_a = avg_speed + diff / 2;
      int16_t speed_b = avg_speed - diff / 2;
      TB6612_SetMotorSpeed(&quad_motor->motor[MOTOR_A], speed_a);
      TB6612_SetMotorSpeed(&quad_motor->motor[MOTOR_B], speed_b);
    }
  } else { // CD组
    quad_motor->speed_difference_cd = diff;
    if (quad_motor->sync_enabled_cd) {
      int16_t avg_speed = (quad_motor->motor[MOTOR_C].current_speed +
                           quad_motor->motor[MOTOR_D].current_speed) /
                          2;
      int16_t speed_c = avg_speed + diff / 2;
      int16_t speed_d = avg_speed - diff / 2;
      TB6612_SetMotorSpeed(&quad_motor->motor[MOTOR_C], speed_c);
      TB6612_SetMotorSpeed(&quad_motor->motor[MOTOR_D], speed_d);
    }
  }
}

/* 停止所有电机 */
void TB6612_StopAll(QuadMotor_TypeDef *quad_motor) {
  if (quad_motor == NULL)
    return;

  for (int i = 0; i < MOTOR_NUM; i++) {
    TB6612_BrakeMotor(&quad_motor->motor[i]);
  }
}

/* 制动所有电机 */
void TB6612_BrakeAll(QuadMotor_TypeDef *quad_motor) {
  TB6612_StopAll(quad_motor);
}

/* 设置速度限制 */
void TB6612_SetSpeedLimit(Motor_TypeDef *motor, int16_t min_speed,
                          int16_t max_speed) {
  if (motor == NULL)
    return;

  if (min_speed <= max_speed) {
    motor->min_speed = min_speed;
    motor->max_speed = max_speed;
  }
}

/* 设置制动强度 */
void TB6612_SetBrakeStrength(Motor_TypeDef *motor, uint8_t strength) {
  if (motor == NULL)
    return;

  if (strength > 100)
    strength = 100;
  motor->brake_strength = strength;
}

/* 设置死区 */
void TB6612_SetDeadZone(Motor_TypeDef *motor, uint16_t deadzone) {
  if (deadzone > 100)
    deadzone = 100;
  motor_deadzone = deadzone;
}

/* 获取当前速度 */
int16_t TB6612_GetCurrentSpeed(Motor_TypeDef *motor) {
  if (motor == NULL)
    return 0;
  return motor->current_speed;
}

/* 获取当前模式 */
uint8_t TB6612_GetCurrentMode(Motor_TypeDef *motor) {
  if (motor == NULL)
    return MOTOR_MODE_STOP;
  return motor->current_mode;
}

/* 检查电机是否使能 */
bool TB6612_IsMotorEnabled(Motor_TypeDef *motor) {
  if (motor == NULL)
    return false;
  return (motor->enabled == 1);
}
