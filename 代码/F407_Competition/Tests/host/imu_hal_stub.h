#ifndef IMU_HAL_STUB_H
#define IMU_HAL_STUB_H

#include "stm32f4xx_hal.h"

extern I2C_HandleTypeDef imu_test_bus;
extern int32_t imu_test_yaw_mdeg,imu_test_rate_mdps;
extern uint8_t imu_test_busy,imu_test_missing,imu_test_bad_config,imu_test_delayed;
extern unsigned imu_test_reads,imu_test_resets;

void ImuTest_Reset(void);
void ImuTest_Complete(void);

#endif
