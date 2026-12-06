#ifndef CAR_GATE_H
#define CAR_GATE_H
#include <stdint.h>
/* Allow START only as a lone button with centered drive axes. */
static inline uint16_t CarGate_ArmButtons(uint16_t pressed, uint8_t centered)
{
    if (!centered || (pressed & (uint16_t)~(1U<<3)))
        pressed &= (uint16_t)~(1U<<3);
    return pressed;
}
static inline uint8_t CarGate_DriveAllowed(uint8_t valid, uint8_t late,
    uint8_t armed, uint8_t motor_ready, uint16_t pressed)
{
    return valid && !late && armed && motor_ready &&
           !(pressed & 1U) && !!(pressed & (1U<<10));
}
#endif
