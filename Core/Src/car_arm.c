#include "car_arm.h"
#include "i2c.h"
#include "usart.h"
#include <stdio.h>
#define PCA_ADDR (0x40U << 1)
volatile uint8_t arm_ready = 0, arm_channel = 0, arm_enabled = 0;
volatile uint16_t arm_pulse_us = 1500;
volatile uint32_t arm_error = 0;
volatile uint8_t arm_pad_valid, arm_armed, arm_output_mask;
volatile uint16_t arm_target_us[4] = {1500,1500,1500,1500};
static uint32_t last_report, last_step;
static uint16_t previous_buttons;
static uint8_t neutral_seen;
static void disarm(void) { arm_armed = 0; neutral_seen = 0; }

static HAL_StatusTypeDef wr(uint8_t reg, uint8_t value)
{
    HAL_StatusTypeDef s = HAL_I2C_Mem_Write(&hi2c2, PCA_ADDR, reg,
        I2C_MEMADD_SIZE_8BIT, &value, 1, 30);
    if (s != HAL_OK) arm_error = HAL_I2C_GetError(&hi2c2);
    return s;
}
HAL_StatusTypeDef CarArm_AllOff(void)
{
    HAL_StatusTypeDef s = wr(0xFD, 0x10); /* ALL_LED_OFF_H: FULL_OFF */
    disarm();
    if (s == HAL_OK) { arm_enabled = 0; arm_output_mask = 0; }
    return s;
}
void CarArm_Init(void)
{
    arm_ready = 0;
    arm_enabled = 0;
    arm_error = 0;
    if (HAL_I2C_IsDeviceReady(&hi2c2, PCA_ADDR, 2, 30) != HAL_OK) {
        arm_error = HAL_I2C_GetError(&hi2c2); return;
    }
    if (CarArm_AllOff() != HAL_OK) return;
    if (wr(0x00, 0x30) != HAL_OK) return; /* sleep, auto increment, no allcall */
    if (wr(0x01, 0x04) != HAL_OK) return; /* non-inverted, totem pole */
    if (wr(0xFE, 121) != HAL_OK) return; /* nominal 25MHz: ~50Hz */
    for (uint8_t ch = 0; ch < 16; ++ch) {
        if (wr((uint8_t)(0x09 + 4 * ch), 0x10) != HAL_OK) return;
    }
    if (wr(0x00, 0x20) != HAL_OK) return;
    HAL_Delay(2);
    if (wr(0x00, 0xA0) != HAL_OK) return; /* restart */
    uint8_t prescale = 0;
    if (HAL_I2C_Mem_Read(&hi2c2, PCA_ADDR, 0xFE, I2C_MEMADD_SIZE_8BIT,
                        &prescale, 1, 30) != HAL_OK) {
        arm_error = HAL_I2C_GetError(&hi2c2); return;
    }
    if (prescale != 121) { arm_error = 0x80000000UL; return; }
    arm_ready = 1;
}
HAL_StatusTypeDef CarArm_SetPulse(uint8_t channel, uint16_t pulse_us)
{
    if (!arm_ready || channel >= 4 || pulse_us < 1400 || pulse_us > 1600)
        return HAL_ERROR;
    if (!(ARM_OUTPUT_MASK & (1U << channel))) return HAL_ERROR;
    /* Update only this channel: other enabled joints retain their targets. */
    /* Each tick = (121+1)/25MHz = 4.88us, nominal oscillator. */
    uint16_t ticks = (uint16_t)(((uint32_t)pulse_us * 25U + 61U) / 122U);
    uint8_t data[4] = {0, 0, (uint8_t)ticks, (uint8_t)(ticks >> 8)};
    if (HAL_I2C_Mem_Write(&hi2c2, PCA_ADDR, (uint8_t)(0x06 + channel * 4),
        I2C_MEMADD_SIZE_8BIT, data, 4, 30) != HAL_OK) {
        arm_error = HAL_I2C_GetError(&hi2c2); goto fail;
    }
    arm_channel = channel; arm_pulse_us = pulse_us; arm_enabled = 1;
    arm_target_us[channel] = pulse_us;
    arm_output_mask |= (uint8_t)(1U << channel);
    return HAL_OK;
fail:
    (void)CarArm_AllOff(); arm_ready = 0;
    return HAL_ERROR;
}
/* PS2 pressed mask: 1 means pressed (inverted by caller). */
void CarArm_PadUpdate(uint8_t valid, uint16_t pressed)
{
    const uint16_t actions = 0xF0F0U; /* arrows + triangle/circle/cross/square */
    arm_pad_valid = valid;
    if (!valid) {
        /* Hold existing PWM positions, but require fresh neutral + START. */
        disarm(); previous_buttons = 0; return;
    }
    uint16_t rising = pressed & (uint16_t)~previous_buttons;
    previous_buttons = pressed;
    if (pressed & 1U) { /* SELECT: output off, release required to rearm */
        if (CarArm_AllOff() != HAL_OK) arm_ready = 0;
        return;
    }
    if (!arm_ready) { disarm(); return; }
    if (!arm_armed) {
        if (pressed == 0) neutral_seen = 1;
        if (neutral_seen && (rising & (1U << 3)) &&
            !(pressed & (actions | (1U << 11)))) {
            for (uint8_t ch=0; ch<4; ++ch) {
                if ((ARM_OUTPUT_MASK & (1U<<ch)) &&
                    CarArm_SetPulse(ch, arm_target_us[ch]) != HAL_OK) return;
            }
            arm_armed = 1;
            last_step = HAL_GetTick();
        }
        return;
    }
    uint16_t a = pressed & actions;
    if (!(pressed & (1U<<11)) || a == 0 || (a & (a-1U))) {
        last_step = HAL_GetTick(); return;
    }
    uint8_t ch; int direction;
    switch (a) {
    case 1U<<4:  ch=3; direction=-1; break; /* up */
    case 1U<<6:  ch=3; direction= 1; break; /* down */
    case 1U<<12: ch=2; direction=-1; break; /* triangle */
    case 1U<<14: ch=2; direction= 1; break; /* cross */
    case 1U<<7:  ch=1; direction=-1; break; /* left */
    case 1U<<5:  ch=1; direction= 1; break; /* right */
    case 1U<<15: ch=0; direction=-1; break; /* square: open */
    case 1U<<13: ch=0; direction= 1; break; /* circle: close */
    default: return;
    }
    if (!(ARM_OUTPUT_MASK & (1U<<ch))) return;
    if ((uint32_t)(HAL_GetTick()-last_step) < ARM_STEP_PERIOD_MS) return;
    last_step = HAL_GetTick();
    int next = (int)arm_target_us[ch] + direction * (int)ARM_STEP_US;
    if (next < 1400) next = 1400;
    if (next > 1600) next = 1600;
    if (next != arm_target_us[ch]) (void)CarArm_SetPulse(ch, (uint16_t)next);
}
void CarArm_Task(void)
{
    uint8_t c;
    /* Serial motion commands disabled to avoid fighting PS2. */
    if (HAL_UART_Receive(&huart1, &c, 1, 1) == HAL_OK &&
        (c == 'x' || c == 'X' || c == '0')) {
        if (CarArm_AllOff() != HAL_OK) arm_ready = 0;
    }
    if ((uint32_t)(HAL_GetTick() - last_report) >= 1000U) {
        last_report = HAL_GetTick();
        char msg[180];
        int n = snprintf(msg, sizeof(msg),
            "ARM ready=%u pad=%u armed=%u mask=0x%02X out=0x%02X err=0x%08lX us=%u,%u,%u,%u\r\n",
            (unsigned)arm_ready, (unsigned)arm_pad_valid, (unsigned)arm_armed,
            (unsigned)ARM_OUTPUT_MASK, (unsigned)arm_output_mask, (unsigned long)arm_error,
            (unsigned)arm_target_us[0], (unsigned)arm_target_us[1],
            (unsigned)arm_target_us[2], (unsigned)arm_target_us[3]);
        if (n > 0 && n < (int)sizeof(msg))
            (void)HAL_UART_Transmit(&huart1, (uint8_t *)msg, (uint16_t)n, 100);
    }
}
