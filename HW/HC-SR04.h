#ifndef __HC_SR04_UR_H
#define __HC_SR04_UR_H

#include <stdint.h>

/* Call once after CmtSysTim_Init(). TRIG is PB5, ECHO is PB6 (TIM4_CH1).
 * The driver uses TIM4 capture channels 1/2 and supplies EXTI9_5_IRQHandler
 * for EXTI6. The system tick continues to own the TIM4 update interrupt. */
void SR04_Init(void);

/* Poll from the main loop. Returns a fresh distance in whole cm once per
 * valid echo, or 0 while waiting, on timeout, or after an invalid pulse.
 * Starting a measurement takes a 13 us trigger pulse. */
uint16_t SR04_GetDistance(void);

/* Pass each poll result once. A nonzero reading updates the estimate in cm.
 * A zero returns the last estimate, or 0 before the first valid echo. */
uint16_t SR04_KalmanFilter(uint16_t measCm);


#endif

