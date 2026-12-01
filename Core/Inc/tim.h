/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : tim.h
  * Description        : TIM8 配置 (PI6 CH2 PWM, 50Hz, 驱动5V舵机)
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __TIM_H__
#define __TIM_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern TIM_HandleTypeDef htim8;

void MX_TIM8_Init(void);
void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

#ifdef __cplusplus
}
#endif

#endif /* __TIM_H__ */
