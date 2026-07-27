/*
 * motor.c
 *
 * 双路直流电机四 PWM 驱动实现
 * 开环 PWM 控制模式（不使用编码器和 PID）
 *
 * 硬件引脚对应关系
 * 左电机正转 -> D1 (TIM10_PWM_MAP3_CH1_D1)
 * 左电机反转 -> D3 (TIM10_PWM_MAP3_CH2_D3)
 * 右电机正转 -> D7 (TIM10_PWM_MAP3_CH4_D7)
 * 右电机反转 -> D5 (TIM10_PWM_MAP3_CH3_D5)
 *
 * 同一电机的 PWM1/PWM2 严禁同时输出。改变状态时必须先将两路清零。
 */
#include "zf_common_headfile.h"
#include "motor.h"

#define MOTOR_PWM_FREQ  17000

#define MOTOR1_PWM_FORWARD   TIM10_PWM_MAP3_CH1_D1
#define MOTOR1_PWM_BACKWARD  TIM10_PWM_MAP3_CH2_D3
#define MOTOR2_PWM_FORWARD   TIM10_PWM_MAP3_CH4_D7
#define MOTOR2_PWM_BACKWARD  TIM10_PWM_MAP3_CH3_D5

static volatile uint8 g_motor1_pwm1_duty = 0;
static volatile uint8 g_motor1_pwm2_duty = 0;
static volatile uint8 g_motor2_pwm1_duty = 0;
static volatile uint8 g_motor2_pwm2_duty = 0;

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
    uint32 pwm_duty;
    pwm_channel_enum forward_pwm;
    pwm_channel_enum backward_pwm;

    if (speed > 100)  speed = 100;
    if (speed < -100) speed = -100;

    pwm_duty = (speed < 0) ? (-speed) : speed;
    forward_pwm  = (motor == MOTOR_1) ? MOTOR1_PWM_FORWARD : MOTOR2_PWM_FORWARD;
    backward_pwm = (motor == MOTOR_1) ? MOTOR1_PWM_BACKWARD : MOTOR2_PWM_BACKWARD;

    // 互锁：先关闭该电机的两路 PWM，再只开启目标方向的一路。
    pwm_set_duty(forward_pwm, 0);
    pwm_set_duty(backward_pwm, 0);

    if (speed > 0)
        pwm_set_duty(forward_pwm, pwm_duty * 100);
    else if (speed < 0)
        pwm_set_duty(backward_pwm, pwm_duty * 100);

    if (motor == MOTOR_1)
    {
        // 左电机：PWM1=D1 正转，PWM2=D3 反转；记录值必须与实际输出引脚一致。
        g_motor1_pwm1_duty = (speed > 0) ? (uint8)pwm_duty : 0;
        g_motor1_pwm2_duty = (speed < 0) ? (uint8)pwm_duty : 0;
    }
    else
    {
        // 右电机：PWM1=D5 反转，PWM2=D7 正转。
        g_motor2_pwm1_duty = (speed < 0) ? (uint8)pwm_duty : 0;
        g_motor2_pwm2_duty = (speed > 0) ? (uint8)pwm_duty : 0;
    }
}

void motor_get_pwm_duty(motor_num_enum motor, uint8 *pwm1_duty, uint8 *pwm2_duty)
{
    if (motor == MOTOR_1)
    {
        if (pwm1_duty) *pwm1_duty = g_motor1_pwm1_duty;
        if (pwm2_duty) *pwm2_duty = g_motor1_pwm2_duty;
    }
    else
    {
        if (pwm1_duty) *pwm1_duty = g_motor2_pwm1_duty;
        if (pwm2_duty) *pwm2_duty = g_motor2_pwm2_duty;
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

/*===========================================================================
 * 编码器 + PID 闭环控制（已注释，需要时取消注释即可启用）
 *
 * 使用时需同步：
 *   1. config.h 中取消 tag_encoder_T / pid 相关 extern 注释
 *   2. config.c 中取消 encoder_one_data / pid_motor_one 等定义注释
 *   3. main.c 中恢复 motor_encoder_init() / motor_pid_init() 调用
 *   4. TIM2 ISR 中恢复编码器读取和 PID 控制调用
 *===========================================================================*/
/*
#define MOTOR_ENCODER_TIMER       TIM1_ENCOEDER
#define MOTOR_ENCODER_CH1         TIM1_ENCOEDER_MAP3_CH1_E9
#define MOTOR_ENCODER_CH2         TIM1_ENCOEDER_MAP3_CH2_E11
#define MOTOR_ENCODER_SAMPLE_MS   100
#define MOTOR_ENCODER_PULSES_PER_REV    2000

#define MOTOR_PID_FILTER_WINDOW    3
static float motor_speed_filter_buf[MOTOR_PID_FILTER_WINDOW] = {0.0f};
static uint8 motor_speed_filter_index = 0;
static float motor_speed_filtered = 0.0f;

void motor_encoder_init(void)
{
    encoder_quad_init(MOTOR_ENCODER_TIMER, MOTOR_ENCODER_CH1, MOTOR_ENCODER_CH2);
    encoder_clear_count(MOTOR_ENCODER_TIMER);
}

int16 motor_get_encoder_count(void)
{
    return encoder_get_count(MOTOR_ENCODER_TIMER);
}

int16 motor_get_encoder_speed_rpm(int16 sample_ms, motor_direction_enum *direction)
{
    int32 current_count, delta, rpm_value;
    if(sample_ms <= 0) sample_ms = MOTOR_ENCODER_SAMPLE_MS;
    current_count = motor_get_encoder_count();
    delta = current_count - (int32)encoder_one_data.last_count;
    encoder_one_data.last_count = (int16)current_count;
    encoder_one_data.count = (int16)current_count;
    if(direction != NULL)
    {
        if(delta > 0) *direction = MOTOR_FORWARD;
        else if(delta < 0) *direction = MOTOR_BACKWARD;
        else *direction = MOTOR_STOP;
    }
    rpm_value = delta * 60000 / ((int32)sample_ms * MOTOR_ENCODER_PULSES_PER_REV);
    encoder_one_data.speed_rpm = (int16)rpm_value;
    return (int16)rpm_value;
}

void motor_pid_init(void)
{
    PID_Init(&pid_motor_one, &pid_motor_one_init);
    for(uint8 i = 0; i < MOTOR_PID_FILTER_WINDOW; i++)
        motor_speed_filter_buf[i] = 0.0f;
    motor_speed_filter_index = 0;
    motor_speed_filtered = 0.0f;
}

int16 motor_pid_speed_control(int16 target_rpm)
{
    int16 raw_rpm = motor_get_encoder_speed_rpm(10, &encoder_one_data.direction);
    motor_speed_filter_buf[motor_speed_filter_index++] = (float)raw_rpm;
    if(motor_speed_filter_index >= MOTOR_PID_FILTER_WINDOW)
        motor_speed_filter_index = 0;
    float sum = 0.0f;
    for(uint8 i = 0; i < MOTOR_PID_FILTER_WINDOW; i++)
        sum += motor_speed_filter_buf[i];
    motor_speed_filtered = sum / MOTOR_PID_FILTER_WINDOW;
    int16 pid_output = PID_Location_Calculate(&pid_motor_one, motor_speed_filtered, (float)target_rpm);
    if(pid_output > 100)  pid_output = 100;
    if(pid_output < -100) pid_output = -100;
    motor_set_speed(MOTOR_1, pid_output);
    return pid_output;
}
*/
