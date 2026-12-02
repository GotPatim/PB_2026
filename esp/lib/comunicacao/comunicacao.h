#ifndef COMUNICACAO_H
#define COMUNICACAO_H

#include <stdint.h>
#include "esp_err.h"
#include "driver/gpio.h"
#include "def.h"

#define UART_TX_PIN    GPIO_NUM_4
#define UART_RX_PIN    GPIO_NUM_5
#define UART_BAUD_RATE 115200

/* Payload de envio (ESP -> ROS): 2 velocidades + 2 contagens de encoder */
typedef struct __attribute__((packed)) {
    int32_t left_enc;
    int32_t right_enc;
    float   left_speed;
    float   right_speed;
} feedback_t;   // 16 bytes

typedef struct {
    float left_data;
    float right_data;
} data_t;                 // <- esse não pode ter sumido

#define TX_PAYLOAD_SIZE  sizeof(feedback_t)
#define TX_FRAME_SIZE    (1 + TX_PAYLOAD_SIZE + 1 + 1)

extern data_t G_CMD;
esp_err_t uart_init(void);
esp_err_t uart_send_feedback(const feedback_t *fb);
void uart_send(float left_speed, float right_speed,
               int32_t left_enc, int32_t right_enc);
void uart_read(void);

#endif // COMUNICACAO_H