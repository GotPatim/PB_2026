#include "comunicacao.h"
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "esp_log.h"
#include "driver/uart.h"

/* Configuração da UART2 e tamanhos de buffer */
#define UART_PORT_NUM UART_NUM_2   // Porta serial usada para falar com o ROS 2
#define BUF_SIZE      1024         // Tamanho base do buffer do driver UART
#define RD_BUF_SIZE   256          // Buffer local lido a cada chamada de uart_read()

/* Delimitadores e dimensões fixas do protocolo (1 + 8 + 1 + 1 = 11 bytes) -> Para a mensagem ESP-> Rasp */
#define FRAME_SOF     0xAA         // Byte inicial (Start of Frame)
#define FRAME_EOF     0xBB         // Byte final (End of Frame)
#define PAYLOAD_SIZE  sizeof(data_t)
#define FRAME_SIZE    (1 + PAYLOAD_SIZE + 1 + 1)

/* Para a mensagem Rasp-> ESP */
#define TX_PAYLOAD_SIZE  sizeof(feedback_t)
#define TX_FRAME_SIZE    (1 + TX_PAYLOAD_SIZE + 1 + 1)

/* Estados da máquina de estados para montar o pacote byte a byte */
typedef enum {
    STATE_WAIT_SOF,   // Aguarda 0xAA; ignora bytes soltos até achar o início
    STATE_WAIT_DATA,  // Lê os 8 bytes do payload (left_data e right_data)
    STATE_WAIT_CHK,   // Confere o byte de checksum
    STATE_WAIT_EOF    // Confere o byte final 0xBB antes de aceitar o pacote
} parser_state_t;

static const char *TAG = "COMUNICACAO";

/* Último comando válido recebido pela UART (declarado extern em def.h) */
data_t G_CMD = {0.0f, 0.0f};

/* Estado atual do receptor e quantidade de bytes já recebidos do payload */
static parser_state_t s_state = STATE_WAIT_SOF;
static size_t s_data_idx = 0;

/* Union para escrever byte a byte (bytes[]) e ler diretamente como struct (data) */
static union {
    uint8_t bytes[PAYLOAD_SIZE];
    data_t data;
} s_rx_payload;

/* Soma todos os bytes de um buffer; como chk é uint8_t, estoura em 256 mod 256 */
static uint8_t calc_checksum(const uint8_t *buf, size_t len) {
    uint8_t chk = 0;
    for (size_t i = 0; i < len; i++) {
        chk += buf[i];
    }
    return chk;
}

/* Avança a máquina de estados para cada byte recebido */
static void process_byte(uint8_t byte) {
    switch (s_state) {
        case STATE_WAIT_SOF:
            // Encontrou o início do frame: zera o contador e passa a coletar o payload
            if (byte == FRAME_SOF) {
                s_data_idx = 0;
                s_state = STATE_WAIT_DATA;
            }
            break;

        case STATE_WAIT_DATA:
            // Guarda o byte no buffer e, ao completar os 8 bytes, vai checar o checksum
            s_rx_payload.bytes[s_data_idx++] = byte;
            if (s_data_idx >= PAYLOAD_SIZE) {
                s_state = STATE_WAIT_CHK;
            }
            break;

        case STATE_WAIT_CHK:
            // Valida a integridade dos 8 bytes; se falhar, reseta para procurar 0xAA
            if (byte == calc_checksum(s_rx_payload.bytes, PAYLOAD_SIZE)) {
                s_state = STATE_WAIT_EOF;
            } else {
                ESP_LOGW(TAG, "Checksum invalido: calc=0x%02X rx=0x%02X",
                         calc_checksum(s_rx_payload.bytes, PAYLOAD_SIZE), byte);
                s_state = STATE_WAIT_SOF;
            }
            break;

        case STATE_WAIT_EOF:
            // Só atualiza G_CMD se o pacote terminar exatamente com 0xBB
            if (byte == FRAME_EOF) {
                memcpy(&G_CMD, &s_rx_payload.data, PAYLOAD_SIZE);
            } else {
                ESP_LOGW(TAG, "EOF invalido: rx=0x%02X", byte);
            }
            // Volta ao estado inicial para aguardar o próximo pacote
            s_state = STATE_WAIT_SOF;
            break;
    }
}

/* Configura baud rate, pinos e instala o driver da UART2 */
esp_err_t uart_init(void) {
    const uart_config_t cfg = {
        .baud_rate  = UART_BAUD_RATE,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_APB,
    };

    ESP_ERROR_CHECK(uart_param_config(UART_PORT_NUM, &cfg));
    // Configura TX e RX mantendo RTS/CTS sem alteração
    ESP_ERROR_CHECK(uart_set_pin(UART_PORT_NUM, UART_TX_PIN, UART_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    // Aloca buffers de recepção e transmissão no driver UART
    ESP_ERROR_CHECK(uart_driver_install(UART_PORT_NUM, BUF_SIZE * 2, BUF_SIZE * 2,
                                        0, NULL, 0));

    ESP_LOGI(TAG, "UART2 pronta (TX=%d, RX=%d, %d bps)",
             UART_TX_PIN, UART_RX_PIN, UART_BAUD_RATE);
    return ESP_OK;
}

/* Monta o frame completo de 11 bytes e envia pela UART2 */
esp_err_t uart_send_feedback(const feedback_t *fb) {
    if (fb == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t frame[TX_FRAME_SIZE];
    frame[0] = FRAME_SOF;
    memcpy(&frame[1], fb, TX_PAYLOAD_SIZE);
    frame[1 + TX_PAYLOAD_SIZE] = calc_checksum(&frame[1], TX_PAYLOAD_SIZE);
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
        .left_speed  = left_speed,
        .right_speed = right_speed,
        .left_enc    = left_enc,
        .right_enc   = right_enc,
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