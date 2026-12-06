#ifndef CAR_ARM_H
#define CAR_ARM_H
#include "main.h"
/* 0x01: claw only; 0x02 wrist; 0x04 elbow; 0x08 shoulder.
 * 0x0F enables all four; requires verified power and supported mechanics. */
#define ARM_OUTPUT_MASK 0x08U
#define ARM_STEP_US 10U
#define ARM_STEP_PERIOD_MS 100U
extern volatile uint8_t arm_pad_valid, arm_armed, arm_output_mask;
extern volatile uint16_t arm_target_us[4];
void CarArm_PadUpdate(uint8_t valid, uint16_t pressed);
extern volatile uint8_t arm_ready, arm_channel, arm_enabled;
extern volatile uint16_t arm_pulse_us;
extern volatile uint32_t arm_error;
void CarArm_Init(void);
void CarArm_Task(void);
HAL_StatusTypeDef CarArm_SetPulse(uint8_t channel, uint16_t pulse_us);
HAL_StatusTypeDef CarArm_AllOff(void);
#endif
