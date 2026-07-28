/*
 * motor.h
 *
 *  双路直流电机四 PWM 驱动（开环 PWM 控制）
 *
 *  左电机：A_PWM1 -> D1（正转），A_PWM2 -> D3（反转）
 *  右电机：B_PWM1 -> D5（反转），B_PWM2 -> D7（正转）
 *  同一电机的 PWM1 和 PWM2 不得同时输出。
 */

#ifndef CODE_MOTOR_H_
#define CODE_MOTOR_H_

typedef enum
{
    MOTOR_FORWARD  = 0,
    MOTOR_BACKWARD = 1,
    MOTOR_STOP     = 2
} motor_direction_enum;

typedef enum
{
    MOTOR_1 = 0,
    MOTOR_2 = 1
} motor_num_enum;

void motor_init(void);
void motor_set_speed(motor_num_enum motor, int16 speed);
void motor_get_pwm_duty(motor_num_enum motor, uint16 *pwm1_duty, uint16 *pwm2_duty);
void motor_stop_all(void);
void send_data_to_shanwai(int16_t data1);

/*===========================================================================
 * 编码器 + PID 闭环控制（已注释，需要时取消注释即可启用）
 *===========================================================================*/
/*
typedef struct {
    int16 count;
    int16 last_count;
    int16 speed_rpm;
    motor_direction_enum direction;
} tag_encoder_T;

void motor_encoder_init(void);
int16 motor_get_encoder_count(void);
int16 motor_get_encoder_speed_rpm(int16 sample_ms, motor_direction_enum *direction);

void motor_pid_init(void);
int16 motor_pid_speed_control(int16 target_rpm);
*/

#endif /* CODE_MOTOR_H_ */
