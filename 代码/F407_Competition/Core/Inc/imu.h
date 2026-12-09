#ifndef IMU_H
#define IMU_H

#include "stm32f4xx_hal.h"

typedef struct {
  int32_t yaw_mdeg, rate_mdps;
  uint32_t at, seq;
} ImuSample;

void Imu_Init(I2C_HandleTypeDef *i2c, uint8_t ready);
void Imu_Poll(uint8_t can_reset_bus);
void Imu_SetEnabled(uint8_t enabled);
uint8_t Imu_IsEnabled(void);
uint8_t Imu_GetSample(ImuSample *sample);
uint8_t Imu_ConfigReady(void);
uint8_t Imu_ErrorPending(void);
uint32_t Imu_SampleErrors(void);
uint32_t Imu_Continuity(void);
void Imu_Report(void);

#endif
