#include "imu_hal_stub.h"
#include "heading_config.h"
#include <assert.h>
#include <string.h>

I2C_HandleTypeDef imu_test_bus={1};
int32_t imu_test_yaw_mdeg,imu_test_rate_mdps;
uint8_t imu_test_busy,imu_test_missing,imu_test_bad_config,imu_test_delayed;
unsigned imu_test_reads,imu_test_resets;
static uint8_t pending;

void ImuTest_Reset(void) {
  imu_test_yaw_mdeg=imu_test_rate_mdps=0;
  imu_test_busy=imu_test_missing=imu_test_bad_config=imu_test_delayed=pending=0U;
  imu_test_reads=imu_test_resets=0U;
}

uint8_t ImuTest_BusBusy(I2C_HandleTypeDef *bus) {
  assert(bus==&imu_test_bus);
  return imu_test_busy;
}
uint32_t HAL_I2C_GetState(I2C_HandleTypeDef *bus) {
  assert(bus==&imu_test_bus);
  return pending!=0U;
}
HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *bus) {
  assert(bus==&imu_test_bus);
  ++imu_test_resets;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *bus) {
  assert(bus==&imu_test_bus);
  pending=0U;
  return HAL_OK;
}
void ImuTest_Complete(void) {
  if (!pending) return;
  pending=0U;
  HAL_I2C_MemRxCpltCallback(&imu_test_bus);
}
static void Put(uint8_t *buffer,int32_t raw) {
  uint16_t bits=(uint16_t)raw;
  buffer[0]=(uint8_t)bits;
  buffer[1]=(uint8_t)(bits>>8);
}
HAL_StatusTypeDef HAL_I2C_Mem_Read_IT(I2C_HandleTypeDef *bus,uint16_t addr,uint16_t reg,
                                    uint16_t address_size,uint8_t *buffer,uint16_t size) {
  assert(bus==&imu_test_bus && addr==(IMU_ADDRESS_7BIT<<1) && address_size==I2C_MEMADD_SIZE_8BIT);
  assert(!pending && !imu_test_busy);
  ++imu_test_reads;
  if (imu_test_missing) { HAL_I2C_ErrorCallback(bus); return HAL_OK; }
  memset(buffer,0,size);
  if (reg==0x39U) {
    assert(size==14U);
    Put(buffer,(int32_t)((int64_t)imu_test_rate_mdps*32768*IMU_RIGHT_TURN_SIGN/2000000));
    Put(buffer+12,(int32_t)((int64_t)imu_test_yaw_mdeg*32768*IMU_RIGHT_TURN_SIGN/180000));
  } else {
    assert(size==2U && (reg==0x24U || reg==0x03U));
    buffer[0]=(uint8_t)(reg==0x24U?(imu_test_bad_config?0U:IMU_ALGORITHM_6_AXIS):IMU_RATE_100_HZ);
  }
  pending=1U;
  if (!imu_test_delayed) ImuTest_Complete();
  return HAL_OK;
}
