#include <stdio.h>
#include "tasks.h"


void app_main(void)
{
    #if SILENCE_LOG
        esp_log_level_set("*", ESP_LOG_NONE);
    #endif

    // Inicializa as tasks originais
    if (init_tasks() != ESP_OK) {
        ESP_LOGE("MAIN", "Falha ao iniciar as tasks");
        return;
    } else {
        ESP_LOGE("MAIN", "Conectou");
    }
}