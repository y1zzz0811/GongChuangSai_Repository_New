#ifndef QR_BRIDGE_H
#define QR_BRIDGE_H
#include "stm32f4xx_hal.h"
#define QR_UART_BAUD 115200U
#define HMI_UART_BAUD 115200U
/* Complete-frame protocol only: QR,AAA+BBB+CCC+DDD LF (CRLF accepted).
 * run_states.HMI: page0 has t0/t1; page1 has t2/t3.
 * UART TX success is NOT HMI ACK. */
void QrBridge_Init(UART_HandleTypeDef *pi,UART_HandleTypeDef *hmi);
void QrBridge_OnRx(UART_HandleTypeDef *uart);
void QrBridge_OnError(UART_HandleTypeDef *uart);
void QrBridge_Poll(void);
void QrBridge_Clear(void);
void QrBridge_SetRouteSkip(uint8_t enabled);
void QrBridge_ReportRouteSkip(void);
/* Read at the scan checkpoint only. Debug mode supplies and locks a validated task. */
uint8_t QrBridge_GetRouteCode(char out[16]);
void QrBridge_Resend(void);
/* Display-only requests; result text is a fixed demo value, not a sensor count. */
void QrBridge_ShowTaskPage(void);
void QrBridge_ShowResults(void);
void QrBridge_LockCode(void);
void QrBridge_ShowStatus(void);
/* Returns only a completely validated task; does not start/advance a mission.
 * Caller uses timestamp/sequence to reject stale or already consumed scans. */
uint8_t QrBridge_GetCode(char out[16],uint32_t *timestamp,uint32_t *sequence);
uint8_t QrBridge_RequestRing(uint8_t ring);
uint8_t QrBridge_RequestTop(uint8_t ring);
/* Colour-selective TOP extends both request and CRC-protected reply. */
uint8_t QrBridge_RequestTopColor(uint8_t ring,uint8_t color);
uint8_t QrBridge_RequestRaw(uint8_t color,int16_t forward_mm,int16_t left_mm,uint8_t follow_up);
/* No image-age or request deadline. Returns 0 while waiting, 1 on a valid
 * reply, -1 only when no request remains (for example after cancellation). */
int QrBridge_ReadRing(int32_t *forward,int32_t *left);
void QrBridge_CancelRing(void);
#endif
