/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : spi.h
  * Description        : SPI5 驱动头文件 (MPU6500/IST8310 IMU)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __SPI_H__
#define __SPI_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

extern SPI_HandleTypeDef hspi5;

void MX_SPI5_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __SPI_H__ */

