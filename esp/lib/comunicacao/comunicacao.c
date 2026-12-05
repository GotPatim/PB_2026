    #include "comunicacao.h"
    #include <stddef.h>
    #include <stdint.h>
    #include <string.h>
    #include "esp_log.h"
    #include "esp_timer.h"
    #include "driver/uart.h"

    /* UART0 remapeada para os pinos do comunicacao.h (GPIO 4 = TX, GPIO 5 = RX), ligados na Raspberry */
    #define UART_PORT_NUM UART_NUM_0

    /* Tamanhos de buffer */
    #define BUF_SIZE      1024         // Tamanho base do buffer do driver UART
    #define RD_BUF_SIZE   256          // Buffer local lido a cada chamada de uart_read()

    /* Delimitadores e dimensoes do protocolo.
    * Rasp -> ESP: 1 + 8 + 1 + 1 = 11 bytes
    * ESP -> Rasp: 1 + 16 + 1 + 1 = 19 bytes (TX_FRAME_SIZE, no .h) */
    #define FRAME_SOF     0xAA         // Byte inicial (Start of Frame)
    #define FRAME_EOF     0xBB         // Byte final (End of Frame)
    #define PAYLOAD_SIZE  sizeof(rdata_t)

    static float last_l = 0.0f, last_r = 0.0f;

    /* Estados da máquina de estados para montar o pacote byte a byte */
    typedef enum {
        STATE_WAIT_SOF,   // Aguarda 0xAA; ignora bytes soltos até achar o início
        STATE_WAIT_DATA,  // Lê os 8 bytes do payload (left_data e right_data)
        STATE_WAIT_CHK,   // Confere o byte de Crc8
        STATE_WAIT_EOF    // Confere o byte final 0xBB antes de aceitar o pacote
    } parser_state_t;

    static const char *TAG = "COMUNICACAO";

    /* Último comando válido recebido pela UART */
    rdata_t G_RCMD = {400.0f, 400.0f};
    SemaphoreHandle_t G_RCMD_mutex = NULL;   // criado em init_tasks()
    static int64_t s_last_rx_us = 0;         // instante do ultimo frame valido (0 = nunca)

    /* Estado atual do receptor e quantidade de bytes já recebidos do payload */
    static parser_state_t s_state = STATE_WAIT_SOF;
    static size_t s_data_idx = 0;

    /* Union para escrever byte a byte (bytes[]) e ler diretamente como struct (data) */
    static union {
        uint8_t bytes[PAYLOAD_SIZE];
        rdata_t data;
    } s_rx_payload;

    /* CRC-8, polinômio 0x07, init 0x00 (igual ao crc8() do uart_protocol.py) */
    static uint8_t crc8(const uint8_t *buf, size_t len) {
        uint8_t crc = 0;
        for (size_t i = 0; i < len; i++) {
            crc ^= buf[i];
            for (int b = 0; b < 8; b++) {
                if (crc & 0x80) {
                    crc = (uint8_t)((crc << 1) ^ 0x07);
                } else {
                    crc = (uint8_t)(crc << 1);
                }
            }
        }
        return crc;
    }

    /* Avança a máquina de estados para cada byte recebido */
    static void process_byte(uint8_t byte) {
        switch (s_state) {
            case STATE_WAIT_SOF:
                if (byte == FRAME_SOF) {
                    s_data_idx = 0;
                    s_state = STATE_WAIT_DATA;
                }
                break;

            case STATE_WAIT_DATA:
                s_rx_payload.bytes[s_data_idx++] = byte;
                if (s_data_idx >= PAYLOAD_SIZE) {
                    s_state = STATE_WAIT_CHK;
                }
                break;

            case STATE_WAIT_CHK: {
                uint8_t calc = crc8(s_rx_payload.bytes, PAYLOAD_SIZE);
                if (byte == calc) {
                    s_state = STATE_WAIT_EOF;
                } else {
                    ESP_LOGW(TAG, "Crc8 invalido: calc=0x%02X rx=0x%02X", calc, byte);
                    s_state = STATE_WAIT_SOF;
                }
                break;
            }

            case STATE_WAIT_EOF:
                // Só atualiza G_RCMD se o pacote terminar exatamente com 0xBB
                if (byte == FRAME_EOF) {
                    rdata_t cmd;
                    memcpy(&cmd, &s_rx_payload.data, PAYLOAD_SIZE);
                    if (xSemaphoreTake(G_RCMD_mutex, portMAX_DELAY) == pdTRUE) {
                        G_RCMD = cmd;
                        s_last_rx_us = esp_timer_get_time();
                        xSemaphoreGive(G_RCMD_mutex);
                    }
                    ESP_LOGD(TAG, "Dados: vel_L=%.2f, vel_R=%.2f", cmd.left_data, cmd.right_data);
                } else {
                    ESP_LOGW(TAG, "EOF invalido: rx=0x%02X", byte);
                }
                s_state = STATE_WAIT_SOF;
                break;
        }
    }

    /* Configura baud rate, pinos e instala o driver da UART.
    * O G_RCMD_mutex precisa ter sido criado antes (init_tasks). */
    esp_err_t uart_init(void) {
        if (G_RCMD_mutex == NULL) {
            ESP_LOGE(TAG, "G_RCMD_mutex nao foi criado");
            return ESP_FAIL;
        }

        const uart_config_t cfg = {
            .baud_rate  = UART_BAUD_RATE,
            .data_bits  = UART_DATA_8_BITS,
            .parity     = UART_PARITY_DISABLE,
            .stop_bits  = UART_STOP_BITS_1,
            .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
            .source_clk = UART_SCLK_APB,
        };

        // Ordem recomendada pela IDF: driver_install -> param_config -> set_pin
        ESP_ERROR_CHECK(uart_driver_install(UART_PORT_NUM, BUF_SIZE * 2, BUF_SIZE * 2,
                                            0, NULL, 0));
        ESP_ERROR_CHECK(uart_param_config(UART_PORT_NUM, &cfg));

        return ESP_OK;
    }

    /* Monta o frame completo (19 bytes) e envia pela UART */
    esp_err_t uart_send_feedback(const feedback_t *fb) {
        if (fb == NULL) {
            return ESP_ERR_INVALID_ARG;
        }

        uint8_t frame[TX_FRAME_SIZE];
        frame[0] = FRAME_SOF;
        memcpy(&frame[1], fb, TX_PAYLOAD_SIZE);
        frame[1 + TX_PAYLOAD_SIZE] = crc8(&frame[1], TX_PAYLOAD_SIZE);
        frame[TX_FRAME_SIZE - 1] = FRAME_EOF;

        int sent = uart_write_bytes(UART_PORT_NUM, frame, TX_FRAME_SIZE);
        if (sent == (int)TX_FRAME_SIZE) {
            return ESP_OK;
        }

        ESP_LOGW(TAG, "Envio incompleto: %d/%u bytes", sent, (unsigned)TX_FRAME_SIZE);
        return ESP_FAIL;
    }

    void uart_send(float left_speed, float right_speed,
                int32_t left_enc, int32_t right_enc) {
        feedback_t fb = {
            .left_enc    = left_enc,
            .right_enc   = right_enc,
            .left_speed  = left_speed,
            .right_speed = right_speed,
        };

        if (uart_send_feedback(&fb) != ESP_OK) {
            ESP_LOGW(TAG, "Falha ao transmitir frame UART");
        }
    }

    /* Lê bytes disponíveis na UART (com espera de até 10 ms) e joga no parser */
    void uart_read(void) {
        uint8_t buf[RD_BUF_SIZE];
        int len = uart_read_bytes(UART_PORT_NUM, buf, sizeof(buf), pdMS_TO_TICKS(10));

        for (int i = 0; i < len; i++) {
            process_byte(buf[i]);
        }
    }

    bool rcmd_get(float *left, float *right) {
        bool fresh = false;
        float l = 0.0f, r = 0.0f;

        if (xSemaphoreTake(G_RCMD_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            int64_t age_us = esp_timer_get_time() - s_last_rx_us;
            if (s_last_rx_us != 0 && age_us < (int64_t)RCMD_TIMEOUT_MS * 1000) {
                l = G_RCMD.left_data;
                r = G_RCMD.right_data;
                fresh = true;
            }
            xSemaphoreGive(G_RCMD_mutex);
        } else{
                l = last_l; r = last_r;   // mantém o último valor
        }

        *left = l;
        *right = r;
        return fresh;
    }