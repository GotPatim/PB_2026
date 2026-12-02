#ifndef COMUNICACAO_H
#define COMUNICACAO_H

#include "esp_err.h"
#include "driver/gpio.h"
#include "def.h"

#define UART_TX_PIN    GPIO_NUM_17
#define UART_RX_PIN    GPIO_NUM_21
#define UART_BAUD_RATE 115200

esp_err_t uart_init(void);
esp_err_t uart_send_frame(const data_t *cmd);
void uart_send(float left_data, float right_data);
void uart_read(void);

#endif // COMUNICACAO_H