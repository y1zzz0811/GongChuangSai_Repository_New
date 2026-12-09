#ifndef HEADING_H
#define HEADING_H

#include "route_library.h"

void Heading_Init(void);
void Heading_Poll(void);
void Heading_ReportTelemetry(void);
uint8_t Heading_IsBusy(void);
void Heading_Help(void);
uint8_t Heading_Command(const char *command, uint8_t idle);
void Heading_StartRun(uint8_t route);
void Heading_EndRun(void);
void Heading_Cancel(const char *reason, uint8_t fault);
void Heading_WheelsMoving(uint8_t turning);
void Heading_WheelsSettling(void);
void Heading_ManualMovement(void);
void Heading_PlannedTurn(uint8_t action, uint16_t degrees);
void Heading_ObserveArrival(RouteStation station, uint8_t batch);
void Heading_RoughApproach(uint8_t batch);
uint8_t Heading_TriggerAllowed(void);
void Heading_TrimTriggered(void);
void Heading_TrimComplete(uint8_t moved);

#endif
