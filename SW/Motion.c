#include "stm32f10x.h"
#include "PWM-Motor.h"
#include "Motion.h"
#include "Enc.h"
#include "MPU6050.h"
#include "PID.h"

#define MOTION_OBSTACLE_STOP_CM 5U

static volatile uint8_t g_isStop;   /* Also read by the TIM4 control loop. */
static uint8_t g_obstacleClose;     //!< ...

/// @brief initialize the motion control (and motor)
void Motion_Init(void)
{
    Motor_Init();
}

void Motion_SetStop(uint8_t stopState)
{
    PidParams_t *left, *right, *yaw;
    uint8_t dirInput[MOTOR_PIN_COUNT] = {0};
    uint32_t irqMask;

    if (stopState == 0U)
    {
        if (g_obstacleClose == 0U)
            g_isStop = 0U;
        return;
    }

    Enc_GetSpeedPidParams(0U, &left);
    Enc_GetSpeedPidParams(1U, &right);
    MPU6050_GetOffsetPidParams(&yaw);

    /* Keep TIM4 from updating the motors or PIDs partway through the stop. */
    irqMask = __get_PRIMASK();
    __disable_irq();
    g_isStop = 1U;
    Motor_SetInput(dirInput);
    Motor_L_SetSpeed(0.0f);
    Motor_R_SetSpeed(0.0f);
    PID_ClearParams(left);
    PID_ClearParams(right);
    PID_ClearParams(yaw);
    __set_PRIMASK(irqMask);
}

/// @brief Update the obstacle distance measurement
/// @param filteredCm The filtered distance measurement in centimeters
/// @return 1 if an obstacle is close, 0 otherwise
uint8_t Motion_UpdateObstacleDistance(uint16_t filteredCm)
{
    uint8_t close = (filteredCm < MOTION_OBSTACLE_STOP_CM);
    if (close == g_obstacleClose)
        return 0U;

    g_obstacleClose = close;
    if (close != 0U)
        Motion_SetStop(1U);
    return close;
}

uint8_t Motion_SetTargets(float leftRpm, float rightRpm, float yawDps)
{
    PidParams_t *left, *right, *yaw;
    uint32_t irqMask;
    uint8_t accepted;
    const uint8_t straightReverse = (leftRpm < 0.0f && leftRpm == rightRpm && yawDps == 0.0f);

    Enc_GetSpeedPidParams(0U, &left);
    Enc_GetSpeedPidParams(1U, &right);
    MPU6050_GetOffsetPidParams(&yaw);

    /* The control ISR must see both wheel targets and the yaw target together. */
    irqMask = __get_PRIMASK();
    __disable_irq();
    /**
     * Allow to move =
     *  1. not close to an obstable
     *  2. straight reverse motion even when it is
     */
    accepted = (g_obstacleClose == 0U || straightReverse);
    if (accepted)
    {
        left->setPoint = leftRpm;
        right->setPoint = rightRpm;
        yaw->setPoint = yawDps;
        g_isStop = 0U;
    }
    __set_PRIMASK(irqMask);
    return accepted;
}

uint8_t Motion_IsStopped(void)
{
    return g_isStop;
}

void Motion_SetSpeed(float *argv)
{
    uint8_t dirInput[MOTOR_PIN_COUNT] = {0, 0, 0, 0};

    if (g_isStop != 0U)
        return;

    if(argv[0] > 0.0f)
    { // L forward
        dirInput[0] = 0;
        dirInput[1] = 1;
        Motor_L_SetSpeed(argv[0]);
    }
    else
    { // L backward
        dirInput[0] = 1;
        dirInput[1] = 0;
        Motor_L_SetSpeed(-argv[0]);
    }

    if(argv[1] > 0.0f)
    { // R forward
        dirInput[2] = 0;
        dirInput[3] = 1;
        Motor_R_SetSpeed(argv[1]);
    }
    else
    { // R backward
        dirInput[2] = 1;
        dirInput[3] = 0;
        Motor_R_SetSpeed(-argv[1]);
    }
    Motor_SetInput(dirInput);
}
