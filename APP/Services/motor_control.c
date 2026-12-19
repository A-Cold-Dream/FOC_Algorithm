#include "motor_control.h"

// D2208配套电机为7极对，ADC1每50 us执行一次控制
#define MOTOR_POLE_PAIRS      7
#define ENCODER_MASK          (MT6701_COUNTER_MAX - 1U)
#define SPEED_STEPS           100U   // 5 ms
#define ALIGN_RAMP_STEPS      6000U  // 300 ms
#define ALIGN_HOLD_STEPS       12000U // 含爬升共600 ms
#define ALIGN_SWEEP_STEPS      8000U  // 400 ms内转过90度电角度
#define ALIGN_SETTLE_STEPS     4000U  // 200 ms
#define ALIGN_AVERAGE_STEPS    2000U  // 取各对齐点最后100 ms
#define ALIGN_RELEASE_STEPS    400U   // 关断20 ms后由模型接管
#define ALIGN_VOLTAGE          3.0f
#define ALIGN_CURRENT_LIMIT    0.8f
#define ALIGN_CURRENT_MIN      0.02f
#define ALIGN_STABLE_COUNTS    (MT6701_COUNTER_MAX / 360U)
#define ALIGN_SWEEP_COUNTS     (MT6701_COUNTER_MAX / (4U * MOTOR_POLE_PAIRS))

volatile motor_state_t motor_state;
volatile uint16_t motor_encoder_zero_raw;
volatile int8_t motor_encoder_direction;
static volatile int16_t target_rpm;
static uint32_t align_step;
static int8_t phase_a_sign, phase_b_sign;
static uint8_t pwm_preloaded, pwm_enabled;
static uint16_t previous_position;
static int32_t speed_delta;
static uint32_t speed_steps;

void MotorPWM_Enable(void)
{
    __HAL_TIM_MOE_ENABLE(&htim1);// 打开TIM1主输出，使三组互补PWM输出到引脚
}

void MotorPWM_Disable(void)
{
    __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);// 关闭TIM1主输出，保留定时器计数和ADC触发
}

void PWM_Init(void)
{
    MotorPWM_Disable();// 保持功率输出关断，准备TIM1的三组互补PWM通道
    LL_TIM_CC_EnableChannel(TIM1, LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH1N |
                                                 LL_TIM_CHANNEL_CH2 | LL_TIM_CHANNEL_CH2N |
                                                 LL_TIM_CHANNEL_CH3 | LL_TIM_CHANNEL_CH3N);
}

void MotorPWM_SetDuty(float duty_U,float duty_V,float duty_W)
{
    uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim1);

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)(duty_U * period));// 获取TIM1周期，将U、V、W三相占空比写入CCR1、CCR2、CCR3
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint32_t)(duty_V * period));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, (uint32_t)(duty_W * period));
}

static int32_t MotorControl_EncoderDelta(uint16_t raw, uint16_t previous)
{
    // 将跨过16383到0的计数差换成有符号位移
    int32_t half_turn = (int32_t)(MT6701_COUNTER_MAX / 2U);
    uint32_t delta = (uint32_t)((int32_t)raw - previous + half_turn);
    return (int32_t)(delta & ENCODER_MASK) - half_turn;
}

static void MotorControl_Stop(motor_state_t state)
{
    // KEY4中断可能早于TIM1初始化，定时器就绪后直接关断三相PWM
    if(htim1.Instance == TIM1)
        MotorPWM_Disable();
    pwm_enabled = 0U;
    pwm_preloaded = 0U;
    RunEnable = 0U;
    motor_state = state;
}

void MotorControl_EmergencyStop(void)
{
    // 按下KEY4立即撤销目标转速并锁定，松开按键和CAN指令都不能解锁
    target_rpm = 0;
    MotorControl_Stop(MOTOR_ESTOP);
}

void MotorControl_SetSpeed(int16_t rpm)
{
    // 检查急停和写入转速放在一起，防止任务覆盖KEY4中断刚写入的停机状态
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if(motor_state != MOTOR_ESTOP)
    {
        target_rpm = rpm;
        // 零速或通信超时直接关断PWM，不必等待下一次ADC采样
        if(rpm == 0 && motor_state != MOTOR_STOPPED)
            MotorControl_Stop(MOTOR_STOPPED);
    }
    __set_PRIMASK(primask);
}

static void MotorControl_Output(float duty_u, float duty_v, float duty_w)
{
    // 首次写入CCR以后等到下一轮ADC采样，待TIM1装载占空比再开主输出
    if(pwm_preloaded && !pwm_enabled)
    {
        MotorPWM_Enable();
        pwm_enabled = 1U;
    }
    MotorPWM_SetDuty(duty_u, duty_v, duty_w);
    pwm_preloaded = 1U;
}

static void MotorControl_AlignStep(uint16_t position)
{
    static uint16_t stable_position, first_position;
    static int32_t sum_delta;
    static float sum_a, sum_b;
    const uint32_t sweep_end = ALIGN_HOLD_STEPS + ALIGN_SWEEP_STEPS;
    const uint32_t align_end = sweep_end + ALIGN_SETTLE_STEPS;
    uint32_t step = align_step++;

    // 根据两相实测电流限制对齐电流，幅值之和也覆盖C相可能的幅值
    if(fabsf(ACurrent_Sample) + fabsf(BCurrent_Sample) > ALIGN_CURRENT_LIMIT)
    {
        MotorControl_Stop(MOTOR_ALIGN_CURRENT_LIMIT);
        return;
    }

    // 在两个对齐点的最后100 ms检查转子是否稳定，并对计数和电流取平均
    if(step == ALIGN_HOLD_STEPS - ALIGN_AVERAGE_STEPS ||
       step == align_end - ALIGN_AVERAGE_STEPS)
    {
        stable_position = position;
        sum_delta = 0;
        sum_a = 0.0f;
        sum_b = 0.0f;
    }
    if((step >= ALIGN_HOLD_STEPS - ALIGN_AVERAGE_STEPS && step < ALIGN_HOLD_STEPS) ||
       (step >= align_end - ALIGN_AVERAGE_STEPS && step < align_end))
    {
        int32_t delta = MotorControl_EncoderDelta(position, stable_position);
        if(labs(delta) > ALIGN_STABLE_COUNTS)
        {
            MotorControl_Stop(MOTOR_ALIGN_ERROR);
            return;
        }
        sum_delta += delta;
        sum_a += ACurrent_Sample;
        sum_b += BCurrent_Sample;
    }

    if(step == ALIGN_HOLD_STEPS || step == align_end)
    {
        uint16_t average_position = (uint16_t)((uint32_t)(stable_position +
                                    sum_delta / (int32_t)ALIGN_AVERAGE_STEPS) & ENCODER_MASK);
        float average_a = sum_a / ALIGN_AVERAGE_STEPS;
        float average_b = sum_b / ALIGN_AVERAGE_STEPS;
        if(step == ALIGN_HOLD_STEPS)
        {
            // 0度电角度的静态矢量使A相电流为正、B相为负，据此确认采样极性
            if(fabsf(average_a) < ALIGN_CURRENT_MIN || fabsf(average_b) < ALIGN_CURRENT_MIN)
            {
                MotorControl_Stop(MOTOR_ALIGN_ERROR);
                return;
            }
            phase_a_sign = (average_a > 0.0f) ? 1 : -1;
            phase_b_sign = (average_b < 0.0f) ? 1 : -1;
            first_position = average_position;
        }
        else
        {
            // 90度时B相应为正且A相接近零，用计数差确认转动方向
            int32_t delta = MotorControl_EncoderDelta(average_position, first_position);
            unsigned moved = (unsigned)labs(delta);
            float current_b = average_b * phase_b_sign;
            if(moved < ALIGN_SWEEP_COUNTS / 2U || moved > ALIGN_SWEEP_COUNTS * 3U / 2U ||
               current_b < ALIGN_CURRENT_MIN || fabsf(average_a) > 0.5f * current_b)
            {
                MotorControl_Stop(MOTOR_ALIGN_ERROR);
                return;
            }

            // 保存0度时的计数，关断对齐PWM后再进入模型闭环
            motor_encoder_zero_raw = first_position;
            motor_encoder_direction = (delta > 0) ? 1 : -1;
            previous_position = position;
            speed_delta = 0;
            speed_steps = 0U;
            MotorActSpd_rpm = 0.0f;
            align_step = 0U;
            MotorControl_Stop(MOTOR_ALIGN_RELEASE);
            return;
        }
    }

    // 用固定幅值的电压矢量对齐转子，将三相电压换算成占空比
    float voltage = ALIGN_VOLTAGE;
    if(step < ALIGN_RAMP_STEPS)
        voltage *= (float)step / ALIGN_RAMP_STEPS;
    float angle = 0.0f;
    if(step >= ALIGN_HOLD_STEPS)
        angle = (Value_2PI / 4.0f) * (float)((step < sweep_end ? step : sweep_end) -
                 ALIGN_HOLD_STEPS) / ALIGN_SWEEP_STEPS;

    float u = voltage * cosf(angle);
    float v = -0.5f * u + 0.8660254f * voltage * sinf(angle);
    float w = -u - v;
    float duty_per_volt = 1.0f / VBus_Sample;
    MotorControl_Output(0.5f + u * duty_per_volt,
                        0.5f + v * duty_per_volt,
                        0.5f + w * duty_per_volt);
}

void MotorControl_Step(uint8_t current_ready)
{
    // 急停锁定后禁止重新标定或使能PWM，普通零速处理也不能清除锁定
    if(motor_state == MOTOR_ESTOP)
        return;

    static uint16_t last_frame_id;
    static uint8_t repeated_frame;
    uint16_t position, frame_id;
    uint8_t position_valid = MT6701_ReadPosition(&position, &frame_id);

    // SPI DMA偶尔迟到时沿用上一帧一拍，连续两拍无更新时关断
    uint8_t stale = (frame_id == last_frame_id) && repeated_frame;
    repeated_frame = (frame_id == last_frame_id);
    last_frame_id = frame_id;

    int16_t rpm = target_rpm;
    if(rpm == 0)
    {
        if(motor_state != MOTOR_STOPPED)
            MotorControl_Stop(MOTOR_STOPPED);
        return;
    }
    if(motor_state >= MOTOR_ENCODER_ERROR)
        return;
    if(!current_ready)
    {
        if(motor_state != MOTOR_STOPPED)
            MotorControl_Stop(MOTOR_CURRENT_ERROR);
        return;
    }
    if(!position_valid || stale)
    {
        MotorControl_Stop(MOTOR_ENCODER_ERROR);
        return;
    }
    if(!(VBus_Sample >= 8.0f && VBus_Sample <= 16.0f))
    {
        MotorControl_Stop(MOTOR_BUS_ERROR);
        return;
    }

    if(motor_state == MOTOR_STOPPED)
    {
        // 收到启动请求，先做一次零位与方向标定
        motor_encoder_direction = 0;
        align_step = 0U;
        motor_state = MOTOR_ALIGNING;
    }
    if(motor_state == MOTOR_ALIGNING)
    {
        MotorControl_AlignStep(position);
        return;
    }

    // 机械计数减零位，乘极对数和方向得到0到2π的电角度
    int32_t angle_counts = ((int32_t)position - motor_encoder_zero_raw) *
                            MOTOR_POLE_PAIRS * motor_encoder_direction;
    ElecAngle_rad = (float)((uint32_t)angle_counts & ENCODER_MASK) *
                    (Value_2PI / MT6701_COUNTER_MAX);

    // 累积5 ms内的机械位移，换算成带方向的转速rpm
    speed_delta += MotorControl_EncoderDelta(position, previous_position);
    previous_position = position;
    if(++speed_steps == SPEED_STEPS)
    {
        MotorActSpd_rpm = (float)(speed_delta * motor_encoder_direction) *
                          (60.0f / (MT6701_COUNTER_MAX * 0.005f));
        speed_delta = 0;
        speed_steps = 0U;
    }

    // 按标定的极性更新模型的A、B相电流，并重新计算C相电流
    ACurrent_Sample *= phase_a_sign;
    BCurrent_Sample *= phase_b_sign;
    CCurrent_Sample = -ACurrent_Sample - BCurrent_Sample;

    // 每次ADC1注入完成调用一次模型，释放阶段借此清空上次运行的积分
    MotorSpdRef = rpm;
    RunEnable = (motor_state == MOTOR_RUNNING);
    My_FOC_step();

    if(motor_state == MOTOR_ALIGN_RELEASE)
    {
        if(++align_step >= ALIGN_RELEASE_STEPS)
            motor_state = MOTOR_RUNNING;
    }
    else if(SD_MosCtr)
    {
        // 输出模型给出的三相占空比，运行许可撤销时关闭主输出
        MotorControl_Output(UVoltage_PWM, VVoltage_PWM, WVoltage_PWM);
    }
    else
    {
        MotorControl_Stop(MOTOR_MODEL_REJECTED);
    }
}
