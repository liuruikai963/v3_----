/*
 * motor.c
 *
 * 双路直流电机四 PWM 驱动实现
 * 开环 PWM 控制模式（不使用编码器和 PID）
 *
 * 硬件引脚对应关系
 * 左电机正转 -> D3 (TIM10_PWM_MAP3_CH2_D3)
 * 左电机反转 -> D1 (TIM10_PWM_MAP3_CH1_D1)
 * 右电机正转 -> D5 (TIM10_PWM_MAP3_CH3_D5)
 * 右电机反转 -> D7 (TIM10_PWM_MAP3_CH4_D7)
 *
 * 同一电机的 PWM1/PWM2 严禁同时输出。改变状态时必须先将两路清零。
 */
#include "zf_common_headfile.h"
#include "motor.h"

#define MOTOR_PWM_FREQ  17000

#define MOTOR1_PWM_FORWARD   TIM10_PWM_MAP3_CH2_D3
#define MOTOR1_PWM_BACKWARD  TIM10_PWM_MAP3_CH1_D1
#define MOTOR2_PWM_FORWARD   TIM10_PWM_MAP3_CH3_D5
#define MOTOR2_PWM_BACKWARD  TIM10_PWM_MAP3_CH4_D7

static volatile uint16 g_motor1_pwm1_duty = 0;
static volatile uint16 g_motor1_pwm2_duty = 0;
static volatile uint16 g_motor2_pwm1_duty = 0;
static volatile uint16 g_motor2_pwm2_duty = 0;

void motor_init(void)
{
    g_motor1_pwm1_duty = 0;
    g_motor1_pwm2_duty = 0;
    g_motor2_pwm1_duty = 0;
    g_motor2_pwm2_duty = 0;

    // 切换到 PWM 复用功能前，先将四个驱动输入全部拉低。
    gpio_init(D1, GPO, GPIO_LOW, GPIO_PIN_CONFIG);
    gpio_init(D3, GPO, GPIO_LOW, GPIO_PIN_CONFIG);
    gpio_init(D5, GPO, GPIO_LOW, GPIO_PIN_CONFIG);
    gpio_init(D7, GPO, GPIO_LOW, GPIO_PIN_CONFIG);

    pwm_init(MOTOR1_PWM_FORWARD,  MOTOR_PWM_FREQ, 0);
    pwm_init(MOTOR1_PWM_BACKWARD, MOTOR_PWM_FREQ, 0);
    pwm_init(MOTOR2_PWM_FORWARD,  MOTOR_PWM_FREQ, 0);
    pwm_init(MOTOR2_PWM_BACKWARD, MOTOR_PWM_FREQ, 0);
}

void motor_set_speed(motor_num_enum motor, int16 speed)
{
    // speed: -10000~10000，10000=100%占空比
    uint32 pwm_duty;
    pwm_channel_enum forward_pwm;
    pwm_channel_enum backward_pwm;

    if (speed > 10000)  speed = 10000;
    if (speed < -10000) speed = -10000;

    pwm_duty = (speed < 0) ? (-speed) : speed;
    forward_pwm  = (motor == MOTOR_1) ? MOTOR1_PWM_FORWARD : MOTOR2_PWM_FORWARD;
    backward_pwm = (motor == MOTOR_1) ? MOTOR1_PWM_BACKWARD : MOTOR2_PWM_BACKWARD;

    // 互锁：先关闭该电机的两路 PWM，再只开启目标方向的一路。
    pwm_set_duty(forward_pwm, 0);
    pwm_set_duty(backward_pwm, 0);

    if (speed > 0)
        pwm_set_duty(forward_pwm, pwm_duty);
    else if (speed < 0)
        pwm_set_duty(backward_pwm, pwm_duty);

    if (motor == MOTOR_1)
    {
        g_motor1_pwm1_duty = (speed > 0) ? (uint16)pwm_duty : 0;
        g_motor1_pwm2_duty = (speed < 0) ? (uint16)pwm_duty : 0;
    }
    else
    {
        g_motor2_pwm1_duty = (speed > 0) ? (uint16)pwm_duty : 0;
        g_motor2_pwm2_duty = (speed < 0) ? (uint16)pwm_duty : 0;
    }
}

void motor_stop_all(void)
{
    motor_set_speed(MOTOR_1, 0);
    motor_set_speed(MOTOR_2, 0);
}

// 发送 int16_t 数据到山外上位机
void send_data_to_shanwai(int16_t data1)
{
    uint8_t send_buf[6];
    send_buf[0] = 0x03;
    send_buf[1] = 0xFC;
    send_buf[2] = (uint8_t)((data1 >> 8) & 0xFF);
    send_buf[3] = (uint8_t)(data1 & 0xFF);
    send_buf[4] = 0xFC;
    send_buf[5] = 0x03;
    uart_write_buffer(UART_4, send_buf, 6);
}


