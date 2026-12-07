#ifndef __MOTION_H
#define __MOTION_H

#include <stdint.h>

typedef enum __MOTION_ENUM
{
	MOTION_STOP = 0,
	MOTION_FORWARD,
	MOTION_BACKWARD,
	MOTION_LEFT,
	MOTION_RIGHT,
	MOTION_COUNT
} Motion_t;

void Motion_Init(void);
void Motion_SetSpeed(float *argv);
/* Stop both motors and reset wheel/yaw PID state. A plain release requires clearance. */
void Motion_SetStop(uint8_t stopState);
uint8_t Motion_IsStopped(void);
/* Call on each fresh filtered echo. Returns 1 when a close obstacle triggers a stop. */
uint8_t Motion_UpdateObstacleDistance(uint16_t filteredCm);
/* While an obstacle is close, only straight reverse can run (equal negative RPM,
 * zero yaw target). Returns 0 for a blocked command and keeps the current targets. */
uint8_t Motion_SetTargets(float leftRpm, float rightRpm, float yawDps);

#endif//__MOTION_H
