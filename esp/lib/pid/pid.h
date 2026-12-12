#ifndef PID_H
#define PID_H

#include "esp_err.h"
#include "esp_log.h"
#include "pid_ctrl.h"

#include "motor.h"
#include "encoder.h"

// Ganhos (sintonizar: comece com tudo 0 e va subindo um de cada vez).
// Dependem do periodo do loop (PID_PERIOD_MS em tasks.h = 10 ms): se mudar, re-sintonize.
#define KP_L 100.0f
#define KI_L 20.0f
#define KD_L 0.0f

#define KP_R 100.0f
#define KI_R 20.0f
#define KD_R 0.0f

// Limites de saida (PWM de 10 bits, com sinal = direcao)
#define MAX_OUTPUT_L  1023.0f
#define MIN_OUTPUT_L -1023.0f

#define MAX_OUTPUT_R  1023.0f
#define MIN_OUTPUT_R -1023.0f

// No modo incremental nao ha limite de integral: o anti-windup vem do clamp da saida.

#define GET_KP(MOTOR)         (((MOTOR) == RIGHT) ? KP_R : KP_L)
#define GET_KI(MOTOR)         (((MOTOR) == RIGHT) ? KI_R : KI_L)
#define GET_KD(MOTOR)         (((MOTOR) == RIGHT) ? KD_R : KD_L)
#define GET_MAX_OUTPUT(MOTOR) (((MOTOR) == RIGHT) ? MAX_OUTPUT_R : MAX_OUTPUT_L)
#define GET_MIN_OUTPUT(MOTOR) (((MOTOR) == RIGHT) ? MIN_OUTPUT_R : MIN_OUTPUT_L)

extern int g_duty[2];

pid_ctrl_block_handle_t init_pid(motor_side_t motor);

// Roda o PID com a velocidade JA MEDIDA (rad/s, vinda de get_encoder_vel na commands_task)
// e aplica a saida no motor. NAO le o encoder. Chamar a cada PID_PERIOD_MS.
esp_err_t pid_calculate(pid_ctrl_block_handle_t pid, motor_side_t motor,
                        float target_vel, float measured_vel);

// Para o motor e zera o estado do PID (chamar quando o alvo for 0 / robo parado).
esp_err_t pid_stop(pid_ctrl_block_handle_t pid, motor_side_t motor);

#endif // PID_H