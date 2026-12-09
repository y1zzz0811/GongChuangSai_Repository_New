#ifndef LIGHT_WS2812_H
#define LIGHT_WS2812_H
#include <stdbool.h>
#include <stdint.h>

typedef struct {
  uint32_t target_rev, sent_rev, tx_count;
  uint8_t requested_on, level, busy, error;
  int16_t sent_r, sent_g, sent_b;
} LightStatus;

void Light_Init(void);
bool Light_RequestEnabled(bool enabled);
bool Light_RequestLevel(uint8_t level);
void Light_Poll(void);
void Light_GetStatus(LightStatus *out);
void Light_Command(const char *command);
void Light_OnTransferComplete(void);
void Light_OnTransferError(void);
void Light_DmaIRQ(void);

/* Hardware boundary; replaced by the host fixture, never by task logic. */
bool Light_PortInit(void);
bool Light_PortStart(const uint32_t *words, uint16_t count);
void Light_PortStop(void);
#endif
