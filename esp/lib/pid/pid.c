#include "pid.h"

int g_duty[2] = {0, 0};   // índice = motor_side_t (LEFT/RIGHT), confira os valores do enum

pid_ctrl_block_handle_t init_pid(motor_side_t motor){
    pid_ctrl_config_t pid_ctrl_config = {
        .init_param = {
            .kp = GET_KP(motor),
            .ki = GET_KI(motor),
            .kd = GET_KD(motor),
            .max_output = GET_MAX_OUTPUT(motor),
            .min_output = GET_MIN_OUTPUT(motor),
            .max_integral = 0,   // ignorado no modo incremental
            .min_integral = 0,   // ignorado no modo incremental
            .cal_type = PID_CAL_TYPE_INCREMENTAL
        }
    };

    pid_ctrl_block_handle_t pid = NULL;
    ESP_ERROR_CHECK(pid_new_control_block(&pid_ctrl_config, &pid));

    return pid;
}

esp_err_t pid_calculate(pid_ctrl_block_handle_t pid, motor_side_t motor,
                        float target_vel, float measured_vel){
    if (pid == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    float error = target_vel - measured_vel;

    float output = 0;
    esp_err_t err = pid_compute(pid, error, &output);
    if (err != ESP_OK) {
        return err;
    }

    g_duty[motor] = (int)output;
    return update_motor(motor, (int)output);
}

esp_err_t pid_stop(pid_ctrl_block_handle_t pid, motor_side_t motor){
    esp_err_t err = update_motor(motor, 0);
    if (pid != NULL) {
        pid_reset_ctrl_block(pid);
    }
    return err;
}