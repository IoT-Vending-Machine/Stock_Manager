#ifndef STEPPER_H
#define STEPPER_H

#include "main.h"

// Define Stepper Configuration Structure for 4-pin direct control (ULN2003 etc.)
typedef struct {
    GPIO_TypeDef* port[4]; // Array to hold GPIO ports for the 4 pins
    uint16_t pin[4];       // Array to hold GPIO pins for the 4 pins
    uint32_t delay_us;     // Speed control
    uint8_t direction;     // 1 for CW, 0 for CCW
} Stepper_HandleTypeDef;

// Function Prototypes
void Stepper_Init(Stepper_HandleTypeDef *hstepper, 
                  GPIO_TypeDef* port1, uint16_t pin1, 
                  GPIO_TypeDef* port2, uint16_t pin2, 
                  GPIO_TypeDef* port3, uint16_t pin3, 
                  GPIO_TypeDef* port4, uint16_t pin4);
                  
void Stepper_SetSpeed(Stepper_HandleTypeDef *hstepper, uint32_t speed_rpm, uint16_t steps_per_rev);
void Stepper_SetDirection(Stepper_HandleTypeDef *hstepper, uint8_t direction);
void Stepper_Step(Stepper_HandleTypeDef *hstepper, uint32_t steps);
void Stepper_Step_Single(Stepper_HandleTypeDef *hstepper);
void Stepper_Off(Stepper_HandleTypeDef *hstepper);

#endif /* STEPPER_H */