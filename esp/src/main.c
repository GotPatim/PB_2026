#include <stdio.h>

#include "esp_log.h"
// #include "nvs_flash.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "tasks.h"


void app_main(void)
{
    printf("AAAAAAAAAA");
    #if SILENCE_LOG
        esp_log_level_set("*", ESP_LOG_NONE);
    #endif

    /*
    // Inicializacao da NVS
    esp_err_t err = nvs_flash_init();
    
    if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
    err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        
    ESP_ERROR_CHECK(nvs_flash_erase());
    err = nvs_flash_init();
}

ESP_ERROR_CHECK(err);

*/
    // Inicializa as tasks originais
    if (init_tasks() != ESP_OK) {
        ESP_LOGE("MAIN", "Falha ao iniciar as tasks");
        return;
    }
/*
// Inicializa a simulacao dos encoders
if (xTaskCreate(
    simulation_task,
            "simulation_task",
            4096,
            NULL,
            3,
            NULL
        ) != pdPASS) {

        ESP_LOGE("MAIN", "Falha ao iniciar simulation_task");
    }
    */
}