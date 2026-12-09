#include "light_ws2812.h"
#include "app_console.h"
#include "stm32f4xx_hal.h"
#include <string.h>

#define LED_COUNT 8U
#define RESET_SLOTS 256U /* 320us at 800kHz, including preload margin. */
#define FRAME_SLOTS (2U * RESET_SLOTS + LED_COUNT * 24U)
#define ZERO_TICKS 27U /* 321ns high, 929ns low at 84MHz. */
#define ONE_TICKS 72U  /* 857ns high, 393ns low; verify at actual DIN. */
#define TX_TIMEOUT_MS 20U
#define RETRY_DELAY_MS 50U

static LightStatus state;
static uint32_t frame[FRAME_SLOTS]; /* ordinary SRAM, NOT CCM */
static uint32_t frame_rev, start_tick, report_tick, retry_at;
static uint8_t frame_level, frame_on, pending, ready, active, dirty, retried;
static volatile uint8_t completed, failed;

static void Report(void) {
  App_Log("@light 1 %lu %lu %u %u %d %d %d %u %u %lu\r\n",
    (unsigned long)state.target_rev,(unsigned long)state.sent_rev,
    (unsigned)state.requested_on,(unsigned)state.level,
    (int)state.sent_r,(int)state.sent_g,(int)state.sent_b,
    (unsigned)(pending || active),(unsigned)state.error,(unsigned long)state.tx_count);
  dirty=0U; report_tick=HAL_GetTick();
}
static void Request(void) {
  pending=dirty=1U;
  state.error=retried=0U;
  retry_at=HAL_GetTick();
}
void Light_Init(void) {
  memset(&state,0,sizeof(state));
  state.level=32U; state.target_rev=1U;
  state.sent_r=state.sent_g=state.sent_b=-1;
  ready=active=completed=failed=0U;
  report_tick=HAL_GetTick(); Request();
}
bool Light_RequestEnabled(bool enabled) {
  uint8_t value=(uint8_t)(enabled!=false);
  if (state.requested_on!=value) { state.requested_on=value; ++state.target_rev; }
  Request(); return true;
}
bool Light_RequestLevel(uint8_t level) {
  if (!level) return false;
  if (state.level!=level) { state.level=level; ++state.target_rev; }
  Request(); return true;
}
void Light_GetStatus(LightStatus *out) {
  if (out) { *out=state; out->busy=(uint8_t)(pending || active); }
}
void Light_OnTransferComplete(void) { completed=1U; }
void Light_OnTransferError(void) { failed=1U; }
static void Error(uint8_t code, uint32_t now) {
  Light_PortStop(); active=ready=0U;
  pending=(uint8_t)!retried;
  retried=1U;
  retry_at=now+RETRY_DELAY_MS;
  completed=failed=0U; state.error=code; dirty=1U;
}
void Light_Poll(void) {
  uint32_t now=HAL_GetTick();
  if (active) {
    if (failed) Error(3U,now);
    else if (completed) {
      Light_PortStop(); active=0U; completed=0U;
      state.sent_rev=frame_rev; ++state.tx_count;
      state.sent_r=state.sent_g=state.sent_b=frame_on?(int16_t)frame_level:0;
      state.error=0U;
      dirty=1U;
    } else if (now-start_tick>=TX_TIMEOUT_MS) Error(4U,now);
  }
  if (pending && !active && (int32_t)(now-retry_at)>=0) {
    uint16_t at=RESET_SLOTS; unsigned led,bit; uint8_t value;
    pending=0U;
    if (!ready) ready=(uint8_t)Light_PortInit();
    if (!ready) Error(1U,now);
    else {
      frame_rev=state.target_rev; frame_on=state.requested_on; frame_level=state.level;
      value=frame_on?frame_level:0U;
      memset(frame,0,sizeof(frame));
      for (led=0U;led<LED_COUNT*3U;++led)
        for (bit=0U;bit<8U;++bit)
          frame[at++]=(value & (0x80U>>bit))?ONE_TICKS:ZERO_TICKS;
      completed=failed=0U; active=1U; start_tick=now;
      if (!Light_PortStart(frame,(uint16_t)FRAME_SLOTS)) Error(2U,now);
    }
  }
  /* Coalesce reports. Never print in an IRQ or delay a pending urgent stop. */
  if (!AppConsole_StopPending() && ((dirty && now-report_tick>=200U) ||
      (AppConsole_Telemetry() && now-report_tick>=1000U))) Report();
}
void Light_Command(const char *command) {
  uint32_t value;
  if (!strcmp(command,"status")) {
    App_Print("light capabilities=manual-v1\r\n"); Report();
  } else if (!strcmp(command,"on")) (void)Light_RequestEnabled(true);
  else if (!strcmp(command,"off")) (void)Light_RequestEnabled(false);
  else if (!strncmp(command,"level ",6U) && App_ParseU32(command+6U,1U,255U,&value))
    (void)Light_RequestLevel((uint8_t)value);
  else App_Print("LIGHT ERROR: use light status/on/off/level 1..255.\r\n");
}

#ifndef LIGHT_HOST_TEST
static TIM_HandleTypeDef light_timer;
static DMA_HandleTypeDef light_dma;

void Light_PortStop(void) {
  if (light_timer.Instance==TIM2) {
    __HAL_TIM_DISABLE_DMA(&light_timer,TIM_DMA_CC2);
    /* Tail is already all-zero on completion. On errors force GPIO low. */
    if (light_timer.hdma[TIM_DMA_ID_CC2]) (void)HAL_TIM_PWM_Stop_DMA(&light_timer,TIM_CHANNEL_2);
    else __HAL_TIM_DISABLE(&light_timer);
    TIM2->CCR2=0U; TIM2->EGR=TIM_EGR_UG;
    GPIOA->BSRR=(uint32_t)GPIO_PIN_1<<16U;
    MODIFY_REG(GPIOA->MODER,GPIO_MODER_MODER1,GPIO_MODER_MODER1_0);
  }
}
bool Light_PortInit(void) {
  GPIO_InitTypeDef pin={0}; TIM_OC_InitTypeDef pwm={0};
  uint32_t clock=HAL_RCC_GetPCLK1Freq();
  if ((RCC->CFGR & RCC_CFGR_PPRE1)!=0U) clock*=2U;
  __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_TIM2_CLK_ENABLE(); __HAL_RCC_DMA1_CLK_ENABLE();
  Light_PortStop();
  pin.Pin=GPIO_PIN_1; pin.Mode=GPIO_MODE_OUTPUT_PP; pin.Pull=GPIO_PULLDOWN;
  pin.Speed=GPIO_SPEED_FREQ_HIGH; HAL_GPIO_Init(GPIOA,&pin);
  HAL_GPIO_WritePin(GPIOA,GPIO_PIN_1,GPIO_PIN_RESET);
  if (clock!=84000000U) return false; /* revalidate timings after any clock change */
  HAL_NVIC_DisableIRQ(DMA1_Stream6_IRQn);
  __HAL_RCC_TIM2_FORCE_RESET(); __HAL_RCC_TIM2_RELEASE_RESET();
  memset(&light_timer,0,sizeof(light_timer)); memset(&light_dma,0,sizeof(light_dma));
  light_timer.Instance=TIM2;
  light_timer.Init.Prescaler=0U; light_timer.Init.CounterMode=TIM_COUNTERMODE_UP;
  light_timer.Init.Period=104U; light_timer.Init.ClockDivision=TIM_CLOCKDIVISION_DIV1;
  light_timer.Init.AutoReloadPreload=TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&light_timer)!=HAL_OK) return false;
  pwm.OCMode=TIM_OCMODE_PWM1; pwm.Pulse=0U; pwm.OCPolarity=TIM_OCPOLARITY_HIGH;
  if (HAL_TIM_PWM_ConfigChannel(&light_timer,&pwm,TIM_CHANNEL_2)!=HAL_OK) return false;
  light_dma.Instance=DMA1_Stream6;
  light_dma.Init.Channel=DMA_CHANNEL_3; light_dma.Init.Direction=DMA_MEMORY_TO_PERIPH;
  light_dma.Init.PeriphInc=DMA_PINC_DISABLE; light_dma.Init.MemInc=DMA_MINC_ENABLE;
  light_dma.Init.PeriphDataAlignment=DMA_PDATAALIGN_WORD;
  light_dma.Init.MemDataAlignment=DMA_MDATAALIGN_WORD;
  light_dma.Init.Mode=DMA_NORMAL; light_dma.Init.Priority=DMA_PRIORITY_LOW;
  light_dma.Init.FIFOMode=DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_DeInit(&light_dma)!=HAL_OK || HAL_DMA_Init(&light_dma)!=HAL_OK) return false;
  __HAL_LINKDMA(&light_timer,hdma[TIM_DMA_ID_CC2],light_dma);
  HAL_NVIC_SetPriority(DMA1_Stream6_IRQn,6U,0U);
  HAL_NVIC_ClearPendingIRQ(DMA1_Stream6_IRQn); HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);
  return true;
}
bool Light_PortStart(const uint32_t *words,uint16_t count) {
  GPIO_InitTypeDef pin={0};
  /* Establish a zero first period before attaching AF output. */
  TIM2->CCR2=0U; TIM2->CNT=0U; TIM2->EGR=TIM_EGR_UG; TIM2->SR=0U;
  pin.Pin=GPIO_PIN_1; pin.Mode=GPIO_MODE_AF_PP; pin.Pull=GPIO_PULLDOWN;
  pin.Speed=GPIO_SPEED_FREQ_HIGH; pin.Alternate=GPIO_AF1_TIM2; HAL_GPIO_Init(GPIOA,&pin);
  return HAL_TIM_PWM_Start_DMA(&light_timer,TIM_CHANNEL_2,words,count)==HAL_OK;
}
void Light_DmaIRQ(void) { HAL_DMA_IRQHandler(&light_dma); }
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *timer) {
  if (timer==&light_timer && timer->Channel==HAL_TIM_ACTIVE_CHANNEL_2) Light_OnTransferComplete();
}
void HAL_TIM_ErrorCallback(TIM_HandleTypeDef *timer) {
  if (timer==&light_timer) Light_OnTransferError();
}
#endif
