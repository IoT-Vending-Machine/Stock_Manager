#include "stepper.h"

// 8-step sequence for 4-phase stepper motor (Half-stepping)
const uint8_t half_step_seq[8][4] = {
    {1, 0, 0, 0},
    {1, 1, 0, 0},
    {0, 1, 0, 0},
    {0, 1, 1, 0},
    {0, 0, 1, 0},
    {0, 0, 1, 1},
    {0, 0, 0, 1},
    {1, 0, 0, 1}
};

// Initialize the stepper motor pins (4 pins for IN1, IN2, IN3, IN4)
void Stepper_Init(Stepper_HandleTypeDef *hstepper, 
                  GPIO_TypeDef* port1, uint16_t pin1, 
                  GPIO_TypeDef* port2, uint16_t pin2, 
                  GPIO_TypeDef* port3, uint16_t pin3, 
                  GPIO_TypeDef* port4, uint16_t pin4) {
    
    hstepper->port[0] = port1; hstepper->pin[0] = pin1;
    hstepper->port[1] = port2; hstepper->pin[1] = pin2;
    hstepper->port[2] = port3; hstepper->pin[2] = pin3;
    hstepper->port[3] = port4; hstepper->pin[3] = pin4;
    hstepper->direction = 1; // Default direction (CW)
    hstepper->delay_us = 2000; // Default safe delay (2ms)
}

// Set speed in RPM
void Stepper_SetSpeed(Stepper_HandleTypeDef *hstepper, uint32_t speed_rpm, uint16_t steps_per_rev) {
    // 60,000,000 us / (RPM * steps_per_rev) = delay per step in us
    uint32_t calc_delay = (60000000) / (speed_rpm * steps_per_rev);
    
    // For 28BYJ-48 or similar, delay shouldn't be too small, min ~2ms (2000us) is safe
    if(calc_delay < 1500) calc_delay = 1500; 
    
    hstepper->delay_us = calc_delay;
}

// Set direction (0 for CCW, 1 for CW)
void Stepper_SetDirection(Stepper_HandleTypeDef *hstepper, uint8_t direction) {
    hstepper->direction = direction;
}

// Execute a specific number of steps using the 4-pin sequence
void Stepper_Step(Stepper_HandleTypeDef *hstepper, uint32_t steps) {
    int seq_idx = 0;

    for (uint32_t i = 0; i < steps; i++) {
        // Write the sequence to the 4 pins
        for (int p = 0; p < 4; p++) {
            HAL_GPIO_WritePin(hstepper->port[p], hstepper->pin[p], 
                              half_step_seq[seq_idx][p] ? GPIO_PIN_SET : GPIO_PIN_RESET);
        }

        // Delay between steps
        // HAL_Delay(hstepper->delay_us / 1000); // Use millisecond delay (since HAL_Delay is in ms)
        HAL_Delay(3);
        // Increment or decrement sequence based on direction
        if (hstepper->direction == 1) { // CW
            seq_idx++;
            if (seq_idx > 7) seq_idx = 0;
        } else { // CCW
            seq_idx--;
            if (seq_idx < 0) seq_idx = 7;
        }
    }
    
    // Turn off all coils to prevent heating when idle
    for (int p = 0; p < 4; p++) {
        HAL_GPIO_WritePin(hstepper->port[p], hstepper->pin[p], GPIO_PIN_RESET);
    }
}


// extern const uint8_t half_step_seq[8][4]; // 기존 배열 재사용

// 딱 1스텝만 전진하고 함수를 종료 (논블로킹용)
void Stepper_Step_Single(Stepper_HandleTypeDef *hstepper) {
    static int seq_idx = 0;
    for (int p = 0; p < 4; p++) {
        HAL_GPIO_WritePin(hstepper->port[p], hstepper->pin[p], 
                          half_step_seq[seq_idx][p] ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
    if (hstepper->direction == 1) { // CW
        seq_idx++;
        if (seq_idx > 7) seq_idx = 0;
    } else { // CCW
        seq_idx--;
        if (seq_idx < 0) seq_idx = 7;
    }
}

// 대기 상태일 때 모터 발열을 막기 위해 모든 코일 전원 차단
void Stepper_Off(Stepper_HandleTypeDef *hstepper) {
    for (int p = 0; p < 4; p++) {
        HAL_GPIO_WritePin(hstepper->port[p], hstepper->pin[p], GPIO_PIN_RESET);
    }
}