#ifndef COMUNICACAO_H
#define COMUNICACAO_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#define UART_TX_PIN    GPIO_NUM_1
#define UART_RX_PIN    GPIO_NUM_0
#define UART_BAUD_RATE 115200

/* Se nao chegar frame valido por mais que isso, o alvo de velocidade volta a zero */
#define RCMD_TIMEOUT_MS 500

/* Payload de envio (ESP -> Rasp): 2 contagens de encoder + 2 velocidades */
typedef struct __attribute__((packed)) {
    int32_t left_enc;
    int32_t right_enc;
    float   left_speed;
    float   right_speed;
} feedback_t;   // 16 bytes

/* Payload de recepcao (Rasp -> ESP): 2 velocidades alvo */
typedef struct __attribute__((packed)) {
    float left_data;
    float right_data;
} rdata_t;      // 8 bytes

#define TX_PAYLOAD_SIZE  sizeof(feedback_t)
#define TX_FRAME_SIZE    (1 + TX_PAYLOAD_SIZE + 1 + 1)

// Global Received command
// Armazena os valores recebidos pelo comando da rasp (proteger com G_RCMD_mutex)
extern rdata_t G_RCMD;
extern SemaphoreHandle_t G_RCMD_mutex;

esp_err_t uart_init(void);
esp_err_t uart_send_feedback(const feedback_t *fb);
void uart_send(float left_speed, float right_speed,
               int32_t left_enc, int32_t right_enc);
void uart_read(void);

/* Pega o comando atual com mutex. Devolve 0/0 se o ultimo frame valido for mais velho
 * que RCMD_TIMEOUT_MS (Raspberry parou de mandar). Retorna true se o comando esta "fresco". */
bool rcmd_get(float *left, float *right);

#endif // COMUNICACAO_H