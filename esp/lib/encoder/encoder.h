#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>
#include <math.h>
#include "esp_err.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"

#include "driver/pulse_cnt.h"

#include "pinos.h"

/* Enum */
typedef enum {
    ENC_LEFT = 0,
    ENC_RIGHT = 1
} encoder_side_t;

typedef struct {
    int32_t ticks;     // absoluto
    int64_t last_us;   // 0 = ainda não leu
} enc_state_t;

/* Estado publicado pela commands_task e lido pela uart_task (protegido por G_SCMD_mutex) */
typedef struct {
    float   vel_left;
    float   vel_right;
    int32_t ticks_left;
    int32_t ticks_right;
} sdata_t;

//PCNT limites
#define PCNT_HIGH_LIMIT 10000
#define PCNT_LOW_LIMIT  -10000

#define TICKS_PER_REV 1320.0f   // mesmo valor do TICKS_VOLTA no ROS

/* Macro functions: redireciona para os pinos conforme o lado do encoder */
#define ENCODER_INPUT_A(NUM) (((NUM) == ENC_RIGHT) ? CHA_ENCODER_1R : CHA_ENCODER_1L)
#define ENCODER_INPUT_B(NUM) (((NUM) == ENC_RIGHT) ? CHA_ENCODER_2R : CHA_ENCODER_2L)

extern pcnt_unit_handle_t selected_encoder_L;
extern pcnt_unit_handle_t selected_encoder_R;

// Global Sent command
// Armazena os valores atuais dos motores e encoders (escrita: commands_task / leitura: uart_task)
extern sdata_t G_SCMD;
extern SemaphoreHandle_t G_SCMD_mutex;

float   get_encoder_vel(pcnt_unit_handle_t handler);
int32_t get_encoder_position(pcnt_unit_handle_t handler);

pcnt_unit_handle_t init_encoder(encoder_side_t side);

#endif // ENCODER_H