#include "encoder.h"

pcnt_unit_handle_t selected_encoder_L = NULL;
pcnt_unit_handle_t selected_encoder_R = NULL;

static const char *TAG = "ENCODER";
static enc_state_t s_state_L, s_state_R;

sdata_t G_SCMD = {0.0f, 0.0f, 0, 0};
SemaphoreHandle_t G_SCMD_mutex = NULL;


pcnt_unit_handle_t init_encoder(encoder_side_t side){
    pcnt_unit_handle_t side_handler = NULL;

    pcnt_channel_handle_t pcnt_chan_a = NULL;
    pcnt_channel_handle_t pcnt_chan_b = NULL;

    //Definição da configuração da unidade com os limites máximos e mínimos de contagem dos encoders
    pcnt_unit_config_t unit_config = {
        .high_limit = PCNT_HIGH_LIMIT,
        .low_limit = PCNT_LOW_LIMIT,
    };
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_config, &side_handler));

    //Definição do filtro em nanosegundos
    pcnt_glitch_filter_config_t filter_config = {
        .max_glitch_ns = 1000,
    };
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(side_handler, &filter_config));

    //Canal A do encoder
    pcnt_chan_config_t chan_a_config = {
        .edge_gpio_num = ENCODER_INPUT_A(side),
        .level_gpio_num = ENCODER_INPUT_B(side),
    };
    ESP_ERROR_CHECK(pcnt_new_channel(side_handler, &chan_a_config, &pcnt_chan_a));

    //Canal B do encoder
    pcnt_chan_config_t chan_b_config = {
        .edge_gpio_num = ENCODER_INPUT_B(side),
        .level_gpio_num = ENCODER_INPUT_A(side),
    };
    ESP_ERROR_CHECK(pcnt_new_channel(side_handler, &chan_b_config, &pcnt_chan_b));

    //configura as açoes do encoder
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(pcnt_chan_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(pcnt_chan_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(pcnt_chan_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(pcnt_chan_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    //Inicia o hardware PCNT
    ESP_ERROR_CHECK(pcnt_unit_enable(side_handler));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(side_handler));
    ESP_ERROR_CHECK(pcnt_unit_start(side_handler));

    // Guarda o handle para o state_of() separar o estado esquerdo do direito
    if (side == ENC_LEFT) {
        selected_encoder_L = side_handler;
    } else {
        selected_encoder_R = side_handler;
    }

    ESP_LOGI(TAG, "Encoder %s inicializado", side == ENC_LEFT ? "esquerdo" : "direito");
    return side_handler;
}

// escolhe o estado conforme o handle
static enc_state_t *state_of(pcnt_unit_handle_t h) {
    return (h == selected_encoder_L) ? &s_state_L : &s_state_R;
}

/* Retorna a velocidade em rad/s. Chame UMA vez por ciclo por encoder (so a commands_task). */
float get_encoder_vel(pcnt_unit_handle_t handler) {
    enc_state_t *s = state_of(handler);
    int delta = 0;
    int64_t now = esp_timer_get_time();   // µs

    ESP_ERROR_CHECK(pcnt_unit_get_count(handler, &delta));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(handler));
    s->ticks += delta;

    float vel = 0.0f;
    if (s->last_us != 0) {                // ignora o primeiro dt (inválido)
        float dt = (now - s->last_us) / 1e6f;
        if (dt > 0.0f) {
            vel = ((float)delta / TICKS_PER_REV) * 2.0f * (float)M_PI / dt;
        }
    }
    s->last_us = now;
    return vel;
}

/* Ticks absolutos acumulados (atualizados pelo get_encoder_vel) */
int32_t get_encoder_position(pcnt_unit_handle_t handler) {
    return state_of(handler)->ticks;
}