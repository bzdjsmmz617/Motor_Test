#ifndef CAR_OLED_H
#define CAR_OLED_H
#include "main.h"
extern volatile uint8_t oled_ready;
extern volatile uint8_t oled_address;
extern volatile uint32_t oled_error;
void CarOLED_Init(void);
void CarOLED_Task(uint8_t valid, uint32_t distance_mm);
#endif
