#include "imu.h"
#include "app_console.h"
#include "heading_config.h"
#include <string.h>

enum { REG_RATE=0x03, REG_ALGORITHM=0x24, REG_GZ=0x39, REG_YAW=0x3F };
typedef enum { IDLE, RECEIVING, RECEIVED, ERROR_REPLY, RESET_REQUIRED } Transfer;
typedef enum { SAMPLE, ALGORITHM, RATE } Request;
static I2C_HandleTypeDef *bus;
static volatile Transfer transfer;
static volatile uint32_t received_at;
static uint8_t buffer[2U*(REG_YAW-REG_GZ+1U)];
static Request request;
static ImuSample latest;
static uint32_t errors, sample_errors, continuity, sample_count, request_since, next_sample;
static uint32_t next_config, next_reset, boot_at, first_ms, retry_ms, resets, hal_error;
static uint32_t busy_errors, timeout_errors;
static uint16_t algorithm, rate;
static uint8_t enabled, valid, continuous, have_algorithm, have_rate;
static uint8_t waiting_for_bus, read_rate, config_slot, discard_reply;
static const char *last_error, *recovery;
#if defined(I2C1)
typedef enum { CLEAR_IDLE, CLOCK_LOW, CLOCK_RELEASE, STOP_LOW, STOP_CLOCK, STOP_DATA } ClearPhase;
static ClearPhase clear_phase;
static uint8_t clear_pulses;
static uint32_t clear_at;
#endif

static int Due(uint32_t now,uint32_t deadline) { return (int32_t)(now-deadline)>=0; }

static int32_t Abs(int32_t n) { return n<0?-n:n; }

static uint16_t Word(unsigned i) {
  return (uint16_t)((uint16_t)buffer[i] | ((uint16_t)buffer[i+1U]<<8));
}

static int32_t Scale(uint16_t word,int32_t full_scale) {
  int32_t value=word<32768U?(int32_t)word:(int32_t)word-65536;
  int64_t scaled=(int64_t)value*full_scale*IMU_RIGHT_TURN_SIGN;
  return (int32_t)((scaled+(scaled<0?-16384:16384))/32768);
}

static void Invalidate(void) {
  valid=0U;
  if (continuous) ++continuity;
  continuous=0U;
}

void Imu_Init(I2C_HandleTypeDef *i2c,uint8_t ready) {
  bus=i2c;
  enabled=1U;
  valid=continuous=have_algorithm=have_rate=read_rate=waiting_for_bus=config_slot=discard_reply=0U;
  algorithm=rate=0U;
  errors=sample_errors=continuity=sample_count=first_ms=resets=hal_error=busy_errors=timeout_errors=0U;
  retry_ms=IMU_RETRY_MS;
  last_error=recovery="none";
  memset(&latest,0,sizeof(latest));
  transfer=ready?IDLE:RESET_REQUIRED;
  request=SAMPLE;
  boot_at=next_reset=next_config=next_sample=HAL_GetTick();
#if defined(I2C1)
  clear_phase=CLEAR_IDLE;
#endif
}

void Imu_SetEnabled(uint8_t on) {
  if (enabled==on) return;
  enabled=on;
  Invalidate();
  discard_reply=1U;
  config_slot=waiting_for_bus=0U;
  retry_ms=IMU_RETRY_MS;
  next_sample=next_config=HAL_GetTick();
}

uint8_t Imu_IsEnabled(void) { return enabled; }

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *i2c) {
  if (i2c==bus && transfer==RECEIVING) {
    received_at=HAL_GetTick();
    __DMB();
    transfer=RECEIVED;
  }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *i2c) {
  if (i2c==bus && (transfer==RECEIVING || transfer==RECEIVED)) transfer=ERROR_REPLY;
}

static void TransferError(uint32_t now,const char *reason,uint8_t needs_reset) {
  ++errors;
  last_error=reason;
#if defined(I2C1)
  hal_error=HAL_I2C_GetError(bus);
#endif
  transfer=needs_reset?RESET_REQUIRED:IDLE;
  waiting_for_bus=config_slot=0U;
  if (request==SAMPLE) {
    ++sample_errors;
    next_sample=now+retry_ms;
    if (retry_ms<IMU_RETRY_MAX_MS/2U) retry_ms*=2U;
    else retry_ms=IMU_RETRY_MAX_MS;
  } else {
    have_algorithm=have_rate=read_rate=0U;
    next_config=now+1000U;
  }
  if (needs_reset) {
    Invalidate();
    have_algorithm=have_rate=0U;
    next_reset=now+IMU_RETRY_MS;
  }
}

static void Publish(uint32_t at) {
  if (request==SAMPLE) {
    int32_t yaw=Scale(Word(2U*(REG_YAW-REG_GZ)),180000);
    int32_t z_rate=Scale(Word(0),2000000);
    if (valid) {
      int32_t change=Abs(yaw-latest.yaw_mdeg);
      if (change>180000) change=360000-change;
      int32_t rate_bound=Abs(z_rate)+Abs(latest.rate_mdps)+30000;
      if (change>8000+rate_bound*(int32_t)(at-latest.at)/1000) {
        Invalidate();
        ++errors;
        ++sample_errors;
        last_error="yaw_jump";
        return;
      }
    }
    if (!sample_count) first_ms=at-boot_at;
    continuous=1U;
    latest=(ImuSample){yaw,z_rate,at,++sample_count};
    valid=config_slot=1U;
    retry_ms=IMU_RETRY_MS;
  } else if (request==ALGORITHM) {
    uint16_t value=Word(0);
    if (have_algorithm && value!=algorithm) Invalidate();
    algorithm=value;
    have_algorithm=1U;
    read_rate=1U;
  } else {
    uint16_t value=Word(0);
    if (have_rate && value!=rate) Invalidate();
    rate=value;
    have_rate=1U;
    read_rate=0U;
    next_config=at+1000U;
  }
}

static void RestoreBus(uint32_t now) {
  next_reset=now+IMU_RETRY_MAX_MS;
  if (HAL_I2C_Init(bus)==HAL_OK) {
    transfer=IDLE;
    read_rate=0U;
    next_sample=next_config=now;
  } else recovery="init_failed";
}

#if defined(I2C1)
/* PB8/PB9 have external pull-ups. Advance one open-drain transition per poll
   so a wedged sensor cannot keep the main loop in a recovery wait. */
#define SCL_PIN GPIO_PIN_8
#define SDA_PIN GPIO_PIN_9

static uint8_t High(uint16_t pin) {
  return HAL_GPIO_ReadPin(GPIOB,pin)==GPIO_PIN_SET;
}

static void ReleaseClear(uint32_t now,const char *reason) {
  HAL_GPIO_WritePin(GPIOB,SCL_PIN | SDA_PIN,GPIO_PIN_SET);
  HAL_GPIO_DeInit(GPIOB,SCL_PIN | SDA_PIN);
  clear_phase=CLEAR_IDLE;
  recovery=reason;
  RestoreBus(now);
}

static void ClockBus(uint32_t now,uint8_t allowed) {
  if (!allowed) { ReleaseClear(now,"deferred"); return; }
  if (!Due(now,clear_at)) return;
  clear_at=now+1U;
  switch (clear_phase) {
    case CLOCK_LOW:
      HAL_GPIO_WritePin(GPIOB,SCL_PIN,GPIO_PIN_SET);
      clear_phase=CLOCK_RELEASE;
      break;
    case CLOCK_RELEASE:
      if (!High(SCL_PIN)) { ReleaseClear(now,"scl_low"); break; }
      if (High(SDA_PIN)) {
        HAL_GPIO_WritePin(GPIOB,SCL_PIN,GPIO_PIN_RESET);
        clear_phase=STOP_LOW;
      } else if (++clear_pulses>=9U) ReleaseClear(now,"sda_low");
      else {
        HAL_GPIO_WritePin(GPIOB,SCL_PIN,GPIO_PIN_RESET);
        clear_phase=CLOCK_LOW;
      }
      break;
    case STOP_LOW:
      HAL_GPIO_WritePin(GPIOB,SDA_PIN,GPIO_PIN_RESET);
      clear_phase=STOP_CLOCK;
      break;
    case STOP_CLOCK:
      HAL_GPIO_WritePin(GPIOB,SCL_PIN,GPIO_PIN_SET);
      clear_phase=STOP_DATA;
      break;
    case STOP_DATA:
      ReleaseClear(now,High(SCL_PIN)?"bus_clear":"scl_low");
      break;
    default: break;
  }
}
#endif

static void Recover(uint32_t now,uint8_t allowed) {
#if defined(I2C1)
  if (clear_phase!=CLEAR_IDLE) { ClockBus(now,allowed); return; }
#endif
  if (!allowed || !Due(now,next_reset)) return;
  next_reset=now+IMU_RETRY_MAX_MS;
  ++resets;
  if (HAL_I2C_DeInit(bus)!=HAL_OK) { recovery="deinit_failed"; return; }
#if defined(I2C1)
  /* Inspect the physical levels after releasing the controller's pins. */
  if (!High(SCL_PIN)) { recovery="scl_low"; return; }
  if (!High(SDA_PIN)) {
    GPIO_InitTypeDef pins={0};
    HAL_GPIO_WritePin(GPIOB,SCL_PIN | SDA_PIN,GPIO_PIN_SET);
    pins.Pin=SCL_PIN | SDA_PIN;
    pins.Mode=GPIO_MODE_OUTPUT_OD;
    pins.Pull=GPIO_NOPULL;
    pins.Speed=GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB,&pins);
    HAL_GPIO_WritePin(GPIOB,SCL_PIN,GPIO_PIN_RESET);
    clear_pulses=0U;
    clear_at=now+1U;
    clear_phase=CLOCK_LOW;
    recovery="clearing";
    return;
  }
#endif
  recovery="reinit";
  RestoreBus(now);
}

void Imu_Poll(uint8_t can_reset_bus) {
  uint32_t now=HAL_GetTick();
  if (!bus) return;
  if (valid && now-latest.at>IMU_FRESH_MS) Invalidate();
  if (transfer==RECEIVING) {
    if (now-request_since>=IMU_TRANSFER_MS) {
      ++timeout_errors;
      TransferError(now,"timeout",1U);
    }
    return;
  }
  if (transfer==RECEIVED) {
    __DMB();
    uint32_t at=received_at;
    transfer=IDLE;
    if (at-request_since>=IMU_TRANSFER_MS) {
      ++timeout_errors;
      TransferError(now,"late_reply",1U);
    } else if (enabled && !discard_reply) Publish(at);
  } else if (transfer==ERROR_REPLY) {
    TransferError(now,"read",HAL_I2C_GetState(bus)!=HAL_I2C_STATE_READY);
  }
  uint8_t can_poll=enabled && !AppConsole_StopPending();
  if (transfer==RESET_REQUIRED) {
    Recover(now,(uint8_t)(can_poll && can_reset_bus));
    return;
  }
  if (!can_poll) return;
  uint8_t read_config=config_slot && Due(now,next_config);
  if (!read_config && !Due(now,next_sample)) return;
  if (__HAL_I2C_GET_FLAG(bus,I2C_FLAG_BUSY) || HAL_I2C_GetState(bus)!=HAL_I2C_STATE_READY) {
    if (!waiting_for_bus) { waiting_for_bus=1U; request_since=now; }
    else if (now-request_since>=IMU_TRANSFER_MS) {
      ++busy_errors;
      request=SAMPLE;
      TransferError(now,"busy",1U);
    }
    return;
  }
  waiting_for_bus=discard_reply=0U;
  uint16_t reg,size;
  if (read_config) {
    config_slot=0U;
    request=read_rate?RATE:ALGORITHM;
    reg=read_rate?REG_RATE:REG_ALGORITHM;
    size=2U;
  } else {
    request=SAMPLE;
    reg=REG_GZ;
    size=sizeof(buffer);
    next_sample=now+IMU_SAMPLE_MS;
  }
  /* Check hardware BUSY before the HAL entry, which also has a bounded wait. */
  request_since=now;
  transfer=RECEIVING;
  if (HAL_I2C_Mem_Read_IT(bus,IMU_ADDRESS_7BIT<<1,reg,I2C_MEMADD_SIZE_8BIT,buffer,size)!=HAL_OK)
    TransferError(HAL_GetTick(),"start",1U);
}

uint8_t Imu_GetSample(ImuSample *sample) {
  if (!enabled || !valid || HAL_GetTick()-latest.at>IMU_FRESH_MS) return 0U;
  *sample=latest;
  return 1U;
}

uint8_t Imu_ConfigReady(void) {
  return have_algorithm && have_rate && algorithm==IMU_ALGORITHM_6_AXIS && rate==IMU_RATE_100_HZ;
}

uint8_t Imu_ErrorPending(void) {
  return transfer==RESET_REQUIRED || (request==SAMPLE &&
         (transfer==ERROR_REPLY || (transfer==RECEIVING && HAL_GetTick()-request_since>=IMU_TRANSFER_MS)));
}
uint32_t Imu_SampleErrors(void) { return sample_errors; }
uint32_t Imu_Continuity(void) { return continuity; }

void Imu_Report(void) {
  ImuSample sample;
  if (Imu_GetSample(&sample)) {
    char alg[6]="null",rate_code[6]="null";
    if (have_algorithm) App_Format(alg,sizeof(alg),"%u",(unsigned)algorithm);
    if (have_rate) App_Format(rate_code,sizeof(rate_code),"%u",(unsigned)rate);
    App_Log("@imu {\"yaw_mdeg\":%ld,\"rate_mdps\":%ld,\"age_ms\":%lu,\"seq\":%lu,\"errors\":%lu,\"alg\":%s,\"rate_code\":%s,\"first_ms\":%lu}\r\n",
      (long)sample.yaw_mdeg,(long)sample.rate_mdps,(unsigned long)(HAL_GetTick()-sample.at),
      (unsigned long)sample.seq,(unsigned long)errors,alg,rate_code,(unsigned long)first_ms);
  } else {
    App_Log("@imu {\"yaw_mdeg\":null,\"rate_mdps\":null,\"errors\":%lu,\"polling\":%u,\"last_seq\":%lu,\"last_error\":\"%s\",\"hal\":%lu,\"busy\":%lu,\"timeouts\":%lu,\"resets\":%lu,\"recovery\":\"%s\"}\r\n",
      (unsigned long)errors,(unsigned)enabled,(unsigned long)latest.seq,last_error,
      (unsigned long)hal_error,(unsigned long)busy_errors,(unsigned long)timeout_errors,
      (unsigned long)resets,recovery);
  }
}
