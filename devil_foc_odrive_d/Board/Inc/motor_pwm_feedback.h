#ifndef MOTOR_PWM_FEEDBACK_H
#define MOTOR_PWM_FEEDBACK_H
#include <stdbool.h>
#include <stdint.h>
enum { MOTOR_PWM_INVALID=0, MOTOR_PWM_WARMUP=1, MOTOR_PWM_VALID=2 };
typedef struct {
    uint16_t previous[3], pending[3];
    uint32_t epoch, sample_cycle;
    float previous_bus;
    bool previous_valid, pending_valid, sampled, invalid;
    bool previous_saturated, pending_saturated;
} motor_pwm_feedback_t;
typedef struct { float alpha_v,beta_v,bus_relative_step; bool saturated; } motor_pwm_voltage_t;
void motor_pwm_feedback_reset(motor_pwm_feedback_t *history);
bool motor_pwm_feedback_aperture_ok(uint16_t arr,uint16_t trigger,uint16_t max_ccr,
    uint16_t clocks_per_adc,uint16_t sample_clocks,uint16_t conversion_clocks,
    uint16_t latency_clocks,uint8_t ranks);
bool motor_pwm_feedback_write_window(uint16_t arr,uint32_t before,uint32_t after,
    bool before_down,bool after_down,uint16_t guard,uint32_t elapsed_cycles);
/* saturated marks board duty clipping, not integer CCR quantization. */
bool motor_pwm_feedback_commit(motor_pwm_feedback_t *history,const uint16_t ccr[3],uint16_t arr,bool saturated);
/* On this board CPU and timer clocks are equal. cycle is the accepted ADC
 * ISR timestamp, epoch increments exactly once per batch. First enabled
 * interval is deliberately discarded because gate-off voltage is unknown. */
uint8_t motor_pwm_feedback_sample(motor_pwm_feedback_t *history,bool gate_on,
    float bus,uint32_t epoch,uint32_t cycle,uint16_t arr,motor_pwm_voltage_t *voltage);
#endif
