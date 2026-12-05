#include "tasks.h"

#define COMM_TAG  "UART_TASK"
#define CMD_TAG   "CMD_TASK"


/* A UART0 esta remapeada para GPIO 4/5 (Raspberry).
 * Os logs ficam desativados para nao interferir nos frames binarios. */
#define SILENCE_LOG 1

#define SIMULATION_PERIOD_MS 10

void simulation_task(void *pvParameters)
{
    float vel_left = 0.0f;
    float vel_right = 0.0f;

    int32_t ticks_left = 0;
    int32_t ticks_right = 0;

    int sentido = 1;

    TickType_t last_wake = xTaskGetTickCount();

    while (1) {

        // Varia as velocidades simuladas
        vel_left += 0.01f * sentido;
        vel_right += 0.015f * sentido;

        // Inverte o sentido ao atingir os limites
        if (vel_left >= 2.0f || vel_left <= -2.0f) {
            sentido *= -1;
        }

        // Simula a contagem dos encoders
        ticks_left += (int32_t)(vel_left * 10);
        ticks_right += (int32_t)(vel_right * 10);

        // Publica os dados simulados
        if (xSemaphoreTake(G_SCMD_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {

            G_SCMD.vel_left = vel_left;
            G_SCMD.vel_right = vel_right;

            G_SCMD.ticks_left = ticks_left;
            G_SCMD.ticks_right = ticks_right;

            xSemaphoreGive(G_SCMD_mutex);
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10));
    }
}


/* uart_task: recebe comandos da Raspberry (G_RCMD) e envia o feedback a 50 Hz.
 * NAO le encoder: apenas copia G_SCMD, que e publicado pela commands_task. */
void uart_task(void *pvParameters){
    ESP_LOGI(COMM_TAG, "Inicializando comunicacao serial");
    esp_err_t res = uart_init();
    if (res != ESP_OK) {
        ESP_LOGE(COMM_TAG, "Falha ao iniciar a UART. Deletando a Task");
        vTaskDelete(NULL);
        return;
    }

    TickType_t last_wake = xTaskGetTickCount();

    while (true) {
        uart_read();   // atualiza G_RCMD (bloqueia no maximo 10 ms)

        // Copia consistente do estado publicado pela commands_task
        sdata_t snap = {0};
        if (xSemaphoreTake(G_SCMD_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            snap = G_SCMD;
            xSemaphoreGive(G_SCMD_mutex);
        }
        uart_send(snap.vel_left, snap.vel_right, snap.ticks_left, snap.ticks_right);

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(UART_DELAY));
    }
}


/* commands_task: unica dona dos encoders e do PID. Periodo fixo de 10 ms. */
void commands_task(void *pvParameters){
    init_gpio();
    init_pwm();

    pcnt_unit_handle_t encoder_left  = init_encoder(ENC_LEFT);
    pcnt_unit_handle_t encoder_right = init_encoder(ENC_RIGHT);

    pid_ctrl_block_handle_t pid_left  = init_pid(LEFT);
    pid_ctrl_block_handle_t pid_right = init_pid(RIGHT);

    TickType_t last_wake = xTaskGetTickCount();

    while (true) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(PID_PERIOD_MS));

        // 1) Leitura unica dos encoders (zera o contador PCNT)
        float vel_l = get_encoder_vel(encoder_left);
        float vel_r = -get_encoder_vel(encoder_right);
        int32_t ticks_l = get_encoder_position(encoder_left);
        int32_t ticks_r = -get_encoder_position(encoder_right);

        // 2) Publica para a uart_task
        if (xSemaphoreTake(G_SCMD_mutex, pdMS_TO_TICKS(2)) == pdTRUE) {
            G_SCMD.vel_left    = vel_l;
            G_SCMD.vel_right   = vel_r;
            G_SCMD.ticks_left  = ticks_l;
            G_SCMD.ticks_right = ticks_r;
            xSemaphoreGive(G_SCMD_mutex);
        }

        // 3) Alvo de velocidade vindo da Raspberry (0/0 se ficou sem comando > 500 ms)
        float target_left = 0.0f, target_right = 0.0f;
        // rcmd_get(&target_left, &target_right);
        target_left  = 9.0f;   // rad/s
        target_right = 9.0f;
        // rcmd_get(&target_left, &target_right);

        // 4) PID com a velocidade medida acima (o PID nao le mais o encoder).
        //    Alvo 0 (parado ou Raspberry sem mandar): para o motor e zera o PID.
        if (target_left == 0.0f) {
            pid_stop(pid_left, LEFT);
        } else {
            pid_calculate(pid_left, LEFT, target_left, vel_l);
        }
        if (target_right == 0.0f) {
            pid_stop(pid_right, RIGHT);
        } else {
            // em commands_task, no lugar do bloco do PID direito
            pid_calculate(pid_right, RIGHT, target_right, vel_r);
        }
        ESP_LOGI("DBG", "L: alvo=%.2f vel=%.2f | R: alvo=%.2f vel=%.2f", target_left, vel_l, target_right, vel_r);
        vTaskDelay(100);
    }
}


esp_err_t init_tasks(void){
    // Mutexes ANTES das tasks, para nenhuma delas usar um handle NULL
    G_RCMD_mutex = xSemaphoreCreateMutex();
    G_SCMD_mutex = xSemaphoreCreateMutex();
    if (G_RCMD_mutex == NULL || G_SCMD_mutex == NULL) {
        ESP_LOGE(CMD_TAG, "Falha ao criar mutexes");
        return ESP_FAIL;
    }

    // PID com prioridade maior que a comunicacao
    if (xTaskCreate(commands_task, "commands_task", 4096, NULL, 5, NULL) != pdPASS) {
        ESP_LOGE(CMD_TAG, "Falha ao criar commands_task");
        return ESP_FAIL;
    }
    if (xTaskCreate(uart_task, "uart_task", 4096, NULL, 4, NULL) != pdPASS) {
        ESP_LOGE(COMM_TAG, "Falha ao criar uart_task");
        return ESP_FAIL;
    }
    return ESP_OK;
}