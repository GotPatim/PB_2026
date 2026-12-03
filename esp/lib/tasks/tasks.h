#ifndef TASKS_H
#define TASKS_H

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "nvs_flash.h"

#include "comunicacao.h"
#include "encoder.h"
#include "motor.h"
#include "pid.h"

// 50 Hz (periodo da uart_task em ms)
#define UART_DELAY 20

// 100 Hz (periodo da commands_task / PID em ms)
#define PID_PERIOD_MS 10

// Cria os mutexes e as tasks
esp_err_t init_tasks(void);

void uart_task(void *pvParameters);
void commands_task(void *pvParameters);
void simulation_task(void *pvParameters);
    
#endif // TASKS_H