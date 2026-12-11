/**
 * @file motor_drv8871.h
 * @brief Two DRV8871 H-bridges behind inverting 6N137 opto-couplers.
 *
 * Drive/brake PWM (same mode as the GB37 identification bench, so %PWM here
 * means the same thing as the input of G(s) in Bao_cao_PI.pdf):
 *   forward : IN1 = 1,        IN2 = PWM (0 = drive, 1 = brake)
 *   reverse : IN1 = PWM,      IN2 = 1
 *   brake   : IN1 = 1,        IN2 = 1
 *   coast   : IN1 = 0,        IN2 = 0   (only for hand-turning the wheels)
 * The opto inverts: GPIO HIGH -> IN LOW. Both are handled here, the rest of the
 * firmware only sees a signed %PWM where + drives the robot forward.
 */
#ifndef MOTOR_DRV8871_H
#define MOTOR_DRV8871_H

#include <stdbool.h>
#include <stdint.h>

#include "common/agv_types.h"

/** GPIO high fractions [0..1] for the two inputs of one bridge. */
typedef struct {
    float in1_gpio_high;
    float in2_gpio_high;
} motor_gpio_duty_t;

/** Pure mapping, exposed for unit tests. @p bridge_pct: + = OUT1->OUT2 forward. */
motor_gpio_duty_t motor_map_drive(float bridge_pct, bool opto_inverted);
motor_gpio_duty_t motor_map_brake(bool opto_inverted);
motor_gpio_duty_t motor_map_coast(bool opto_inverted);

/** Start PWM with every input at brake level. */
bool motor_init(void);

/** +1/-1: maps "robot forward" to the bridge direction of each wheel. */
void motor_set_direction_sign(wheel_id_t wheel, int8_t sign);
void motor_set_limit_pct(float limit_pct);
float motor_limit_pct(void);

/** Signed command, clamped to +/-limit. Returns the value actually applied. */
float motor_set_pwm_pct(wheel_id_t wheel, float pwm_pct);
float motor_applied_pct(wheel_id_t wheel);

void motor_brake(wheel_id_t wheel);
void motor_brake_all(void);
/** Coast both bridges (wheels free). Never used while driving. */
void motor_coast_all(void);

#endif /* MOTOR_DRV8871_H */
