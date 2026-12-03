#ifndef MOTOR_H
#define MOTOR_H

#include "esp_err.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdlib.h>

#include "driver/pulse_cnt.h"

#include "pinos.h"

typedef enum { // agrupa os motores
    LEFT,
    RIGHT
} motor_side_t;

#define LOW  0
#define HIGH 1

// Configuração do timer PWM
#define LEDC_MODE       LEDC_LOW_SPEED_MODE
#define LEDC_TIMER      LEDC_TIMER_0
#define LEDC_DUTY_RES   LEDC_TIMER_10_BIT   // 0–1023
#define LEDC_FREQUENCY  5000                // Hz

/* Macro functions (com parenteses para nao quebrar dentro de expressoes) */
#define MOTOR_INPUT_1(MOTOR) (((MOTOR) == LEFT) ? INPUT_LEFT_1 : INPUT_RIGHT_1)
#define MOTOR_INPUT_2(MOTOR) (((MOTOR) == LEFT) ? INPUT_LEFT_2 : INPUT_RIGHT_2)
#define MOTOR_CHANNEL(MOTOR) (((MOTOR) == LEFT) ? LEDC_CHANNEL_LEFT : LEDC_CHANNEL_RIGHT)

/* Functions */
void init_gpio(void);
void init_pwm(void);

// u: -1023..1023 (sinal = direcao)
esp_err_t update_motor(motor_side_t motor, int u);

esp_err_t _set_forward(motor_side_t motor);
esp_err_t _set_backward(motor_side_t motor);

#endif // MOTOR_H