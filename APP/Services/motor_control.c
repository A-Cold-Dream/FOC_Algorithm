#include "motor_control.h"
#include "stm32g4xx_ll_tim.h"

/**************** 电机参数 ****************/
// ADC1每50 us执行一次控制，沿用原工程标定参数
#define SPEED_STEPS           100U    // 每5 ms更新一次转速
#define ALIGN_RAMP_STEPS      6000U   // 300 ms内逐步增加对齐电压
#define ALIGN_HOLD_STEPS      12000U  // 0度对齐共600 ms，包含爬升时间
#define ALIGN_SWEEP_STEPS     8000U   // 400 ms扫过90度电角度
#define ALIGN_SETTLE_STEPS    4000U   // 等待转子稳定200 ms
#define ALIGN_AVERAGE_STEPS   2000U   // 每个对齐点取最后100 ms的平均值
#define ALIGN_RELEASE_STEPS   400U    // 关PWM并禁用模型20 ms
#define ALIGN_VOLTAGE         3.0f
#define ALIGN_CURRENT_LIMIT   0.8f
#define ALIGN_CURRENT_MIN     0.02f
#define ALIGN_STABLE_COUNTS   (ENCODER_CPR / 360U)
#define ALIGN_SWEEP_COUNTS    (ENCODER_CPR / (4U * MOTOR_POLE_PAIRS))

/**************** 内部变量 ****************/
static volatile motor_status_t Motor_Out;//电机输出的数据
static volatile motor_state_t motor_state;//电机当前状态
static volatile uint8_t pwm_preloaded;//三相占空比已写入预装载寄存器
static volatile uint32_t align_step;//标定和释放阶段的计数
static int8_t phase_a_sign, phase_b_sign;//A、B相电流采样极性
static uint16_t last_frame_id;
static uint8_t repeated_frame, have_position;
static uint16_t previous_position;
static int32_t speed_delta;
static uint16_t speed_steps;

/**************** PWM控制 ****************/
static inline void MotorPWM_Enable(void)
{
    __HAL_TIM_MOE_ENABLE(&htim1);
    Motor_Out.pwm_enable = 1U;
}

static inline void MotorPWM_Disable(void)
{
    // KEY4中断可能早于TIM1初始化，通道保持使能时也要直接清除MOE
    if(htim1.Instance == TIM1)
        __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);

    Motor_Out.pwm_enable = 0U;
    pwm_preloaded = 0U;
}

static void MotorPWM_Init(void)
{
    // 关闭主输出，准备三组互补通道，保留TIM1计数和ADC触发
    MotorPWM_Disable();
    LL_TIM_CC_EnableChannel(TIM1, LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH1N |
                                  LL_TIM_CHANNEL_CH2 | LL_TIM_CHANNEL_CH2N |
                                  LL_TIM_CHANNEL_CH3 | LL_TIM_CHANNEL_CH3N);
}

static void MotorPWM_SetDuty(float u, float v, float w)
{
    // 根据TIM1周期将三相占空比换算成比较值
    uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim1);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)(u * period));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint32_t)(v * period));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, (uint32_t)(w * period));
}

static void MotorControl_Output(float u, float v, float w)
{
    // 首次写入占空比后等一拍，待TIM1装载新值再打开主输出
    if(pwm_preloaded && !Motor_Out.pwm_enable)
        MotorPWM_Enable();

    MotorPWM_SetDuty(u, v, w);
    pwm_preloaded = 1U;
}

static void MotorControl_Stop(motor_state_t state)
{
    // 先关三相PWM，再清除目标转速并记录停机原因
    MotorPWM_Disable();
    Motor_Out.target_rpm = 0;
    MotorSpdRef = 0;
    RunEnable = 0U;
    if(state == MOTOR_STOPPED || state == MOTOR_ESTOP)
    {
        // 只有撤销许可或急停才丢弃零位，正常回零进入READY仍可再次给速
        Motor_Out.zero_raw = 0U;
        Motor_Out.direction = 0;
        Motor_Out.elec_angle = 0.0f;
    }
    motor_state = state;
}

/**************** 编码器数据处理 ****************/
static int32_t MotorControl_EncoderDelta(uint16_t raw, uint16_t last)
{
    // 根据两次机械位置的最短距离处理16383和0之间的跳变
    int32_t delta = (int32_t)raw - last;
    int32_t half_turn = ENCODER_CPR / 2U;

    if(delta > half_turn)
        delta -= (int32_t)ENCODER_CPR;
    else if(delta < -half_turn)
        delta += (int32_t)ENCODER_CPR;

    return delta;
}

static float MotorControl_GetEleCAngle(uint16_t position)
{
    // 使用本拍MT6701计数，减去机械零位后按方向和极对数换算电角度
    int32_t count = ((int32_t)position - Motor_Out.zero_raw) *
                    Motor_Out.direction * MOTOR_POLE_PAIRS;
    count %= (int32_t)ENCODER_CPR;
    if(count < 0)
        count += (int32_t)ENCODER_CPR;

    return count * (Value_2PI / ENCODER_CPR);
}

static void MotorControl_SpeedCalculate(const motor_sample_t *sample)
{
    // SPI DMA允许迟到一拍，连续两拍未更新或编码器报错时丢弃旧位置
    uint8_t stale = repeated_frame && sample->frame_id == last_frame_id;
    repeated_frame = sample->frame_id == last_frame_id;
    last_frame_id = sample->frame_id;
    if(!sample->encoder_valid || stale)
    {
        have_position = 0U;
        Motor_Out.actual_rpm = 0.0f;
        return;
    }

    // 上电或采样恢复后，第一帧只记录起点
    if(!have_position)
    {
        previous_position = sample->position;
        speed_delta = 0;
        speed_steps = 0U;
        have_position = 1U;
        return;
    }

    // 累计5 ms内的机械位置变化量，标定前手转测速按编码器原始方向显示
    speed_delta += MotorControl_EncoderDelta(sample->position, previous_position);
    previous_position = sample->position;
    if(++speed_steps >= SPEED_STEPS)
    {
        int8_t direction = Motor_Out.direction == 0 ? 1 : Motor_Out.direction;
        Motor_Out.actual_rpm = speed_delta * direction * (60.0f / (ENCODER_CPR * 0.005f));
        speed_delta = 0;
        speed_steps = 0U;
    }
}

/**************** 自动零位标定 ****************/
static void MotorControl_SetAlignVoltage(float voltage, float angle, float vbus)
{
    // 根据指定电角度产生对齐磁场，按母线电压换算三相占空比
    float u = voltage * cosf(angle);
    float v = -0.5f * u + 0.8660254f * voltage * sinf(angle);
    float w = -u - v;
    float scale = 1.0f / vbus;

    MotorControl_Output(0.5f + u * scale, 0.5f + v * scale, 0.5f + w * scale);
}

static void MotorControl_AlignStep(const motor_sample_t *sample)
{
    static uint16_t stable_position, first_position;
    static int32_t sum_delta;
    static float sum_a, sum_b;
    const uint32_t sweep_end = ALIGN_HOLD_STEPS + ALIGN_SWEEP_STEPS;
    const uint32_t align_end = sweep_end + ALIGN_SETTLE_STEPS;
    uint32_t step = align_step++;

    // 标定时还未确定电流极性，用两相绝对值之和限制对齐电流
    if(fabsf(sample->ia) + fabsf(sample->ib) > ALIGN_CURRENT_LIMIT)
    {
        MotorControl_Stop(MOTOR_ALIGN_CURRENT_LIMIT);
        return;
    }

    // 在0度和90度对齐的最后100 ms，记录起点并累计相对位移，避免跨零求平均出错
    if(step == ALIGN_HOLD_STEPS - ALIGN_AVERAGE_STEPS ||
       step == align_end - ALIGN_AVERAGE_STEPS)
    {
        stable_position = sample->position;
        sum_delta = 0;
        sum_a = 0.0f;
        sum_b = 0.0f;
    }
    if((step >= ALIGN_HOLD_STEPS - ALIGN_AVERAGE_STEPS && step < ALIGN_HOLD_STEPS) ||
       (step >= align_end - ALIGN_AVERAGE_STEPS && step < align_end))
    {
        int32_t delta = MotorControl_EncoderDelta(sample->position, stable_position);
        if(labs(delta) > ALIGN_STABLE_COUNTS)
        {
            MotorControl_Stop(MOTOR_ALIGN_ERROR);
            return;
        }
        sum_delta += delta;
        sum_a += sample->ia;
        sum_b += sample->ib;
    }

    if(step == ALIGN_HOLD_STEPS || step == align_end)
    {
        int32_t average = stable_position + sum_delta / (int32_t)ALIGN_AVERAGE_STEPS;
        uint16_t position = (uint16_t)((uint32_t)average % ENCODER_CPR);
        float ia = sum_a / ALIGN_AVERAGE_STEPS;
        float ib = sum_b / ALIGN_AVERAGE_STEPS;

        if(step == ALIGN_HOLD_STEPS)
        {
            // 0度时A相为正、B相为负，记录零位并判断两相采样极性
            if(fabsf(ia) < ALIGN_CURRENT_MIN || fabsf(ib) < ALIGN_CURRENT_MIN)
            {
                MotorControl_Stop(MOTOR_ALIGN_ERROR);
                return;
            }
            first_position = position;
            phase_a_sign = ia > 0.0f ? 1 : -1;
            phase_b_sign = ib < 0.0f ? 1 : -1;
        }
        else
        {
            // 90度时B相为正、A相接近零，7极对电机应移动约585个计数
            int32_t delta = MotorControl_EncoderDelta(position, first_position);
            uint32_t moved = (uint32_t)labs(delta);
            ib *= phase_b_sign;
            if(moved < ALIGN_SWEEP_COUNTS / 2U || moved > ALIGN_SWEEP_COUNTS * 3U / 2U ||
               ib < ALIGN_CURRENT_MIN || fabsf(ia) > 0.5f * ib)
            {
                MotorControl_Stop(MOTOR_ALIGN_ERROR);
                return;
            }

            // 两个位置校验通过后保存零位和方向，从当前位置重新测速
            Motor_Out.zero_raw = first_position;
            Motor_Out.direction = delta > 0 ? 1 : -1;
            previous_position = sample->position;
            speed_delta = 0;
            speed_steps = 0U;
            Motor_Out.actual_rpm = 0.0f;
            align_step = 0U;
            MotorControl_Stop(MOTOR_ALIGN_RELEASE);
            return;
        }
    }

    // 前300 ms逐步增加对齐电压，0度保持结束后用400 ms扫到90度
    float voltage = ALIGN_VOLTAGE;
    float angle = 0.0f;
    if(step < ALIGN_RAMP_STEPS)
        voltage *= (float)step / ALIGN_RAMP_STEPS;
    if(step >= ALIGN_HOLD_STEPS)
    {
        uint32_t sweep = step < sweep_end ? step - ALIGN_HOLD_STEPS : ALIGN_SWEEP_STEPS;
        angle = (Value_2PI / 4.0f) * sweep / ALIGN_SWEEP_STEPS;
    }
    MotorControl_SetAlignVoltage(voltage, angle, sample->vbus);
}

/**************** FOC算法调用 ****************/
static void MotorControl_FOCStep(const motor_sample_t *sample)
{
    // 根据标定结果修正A、B相电流方向，再重建C相电流
    ACurrent_Sample = sample->ia * phase_a_sign;
    BCurrent_Sample = sample->ib * phase_b_sign;
    CCurrent_Sample = -ACurrent_Sample - BCurrent_Sample;

    // 获取母线电压、转子电角度及机械转速
    VBus_Sample = sample->vbus;
    Motor_Out.elec_angle = MotorControl_GetEleCAngle(sample->position);
    ElecAngle_rad = Motor_Out.elec_angle;
    MotorActSpd_rpm = Motor_Out.actual_rpm;

    // 设置目标转速并调用FOC算法，释放和待命期间禁用输出、清理积分
    RunEnable = motor_state == MOTOR_RUNNING;
    MotorSpdRef = RunEnable ? Motor_Out.target_rpm : 0;
    My_FOC_step();
}

/**************** 对外控制接口 ****************/
void MotorControl_Init(void)
{
    // 在TIM1启动前准备三相PWM并初始化FOC模型
    MotorPWM_Init();
    My_FOC_initialize();

    // KEY4可能已在GPIO初始化后触发，初始化不能解除急停
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    last_frame_id = 0U;
    repeated_frame = 0U;
    have_position = 0U;
    Motor_Out.actual_rpm = 0.0f;
    if(motor_state != MOTOR_ESTOP)
        MotorControl_Stop(MOTOR_STOPPED);
    __set_PRIMASK(primask);
}

uint8_t MotorControl_RequestAlign(void)
{
    uint8_t accepted = 0U;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    // KEY1只发起标定请求，后续由ADC1回调逐拍完成
    if(motor_state == MOTOR_STOPPED)
    {
        align_step = 0U;
        motor_state = MOTOR_ALIGNING;
        accepted = 1U;
    }

    __set_PRIMASK(primask);
    return accepted;
}

void MotorControl_SetSpeed(int16_t rpm)
{
    // 本次只测试正转，非法速度撤销启动许可
    if(rpm < 0 || rpm > MOTOR_MAX_RPM)
    {
        MotorControl_Disarm();
        return;
    }

    // 状态检查和写入转速一起完成，防止任务覆盖KEY4刚触发的急停
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if(motor_state == MOTOR_READY || motor_state == MOTOR_RUNNING)
    {
        Motor_Out.target_rpm = rpm;
        // 摇杆回零直接关PWM，保留零位和方向供下次起转
        if(rpm == 0 && motor_state == MOTOR_RUNNING)
            MotorControl_Stop(MOTOR_READY);
    }
    __set_PRIMASK(primask);
}

void MotorControl_Disarm(void)
{
    // 掉线或指令异常时取消标定和运行许可，保留故障及急停状态
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if(motor_state == MOTOR_ALIGNING || motor_state == MOTOR_ALIGN_RELEASE ||
       motor_state == MOTOR_READY || motor_state == MOTOR_RUNNING)
        MotorControl_Stop(MOTOR_STOPPED);
    __set_PRIMASK(primask);
}

void MotorControl_EmergencyStop(void)
{
    // KEY4中断和上电按键检测共用此接口，关PWM和锁定状态一起完成
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    MotorControl_Stop(MOTOR_ESTOP);
    __set_PRIMASK(primask);
}

void MotorControl_GetStatus(motor_status_t *status)
{
    // 一次复制电机运行信息，避免串口和CAN读取到两拍的数据
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    Motor_Out.state = motor_state;
    *status = Motor_Out;
    __set_PRIMASK(primask);
}

/**************** 电机周期控制 ****************/
void MotorControl_Step(const motor_sample_t *sample)
{
    // 获取母线电压和编码器速度，停机时仍可手转测速
    Motor_Out.vbus = sample->vbus;
    MotorControl_SpeedCalculate(sample);

    // 停机、急停和故障状态不再执行标定或开启PWM
    if(motor_state != MOTOR_ALIGNING && motor_state != MOTOR_ALIGN_RELEASE &&
       motor_state != MOTOR_READY && motor_state != MOTOR_RUNNING)
        return;

    // 检查本拍ADC电流、编码器和母线电压，出错时关PWM并保留原因
    if(!sample->current_valid)
    {
        MotorControl_Stop(MOTOR_CURRENT_ERROR);
        return;
    }
    if(!have_position)
    {
        MotorControl_Stop(MOTOR_ENCODER_ERROR);
        return;
    }
    if(!(sample->vbus >= 8.0f && sample->vbus <= 16.0f))
    {
        MotorControl_Stop(MOTOR_BUS_ERROR);
        return;
    }

    switch(motor_state)
    {
        case MOTOR_ALIGNING:
            // 标定期间目标转速为0，使用对齐电压控制转子
            MotorControl_AlignStep(sample);
            break;

        case MOTOR_ALIGN_RELEASE:
            // 释放20 ms后进入待命，等待D挡速度指令
            MotorControl_FOCStep(sample);
            if(++align_step >= ALIGN_RELEASE_STEPS)
                motor_state = MOTOR_READY;
            break;

        case MOTOR_READY:
            // 保持PWM关闭，收到非零目标后下一拍进入闭环
            MotorControl_FOCStep(sample);
            if(Motor_Out.target_rpm > 0)
                motor_state = MOTOR_RUNNING;
            break;

        case MOTOR_RUNNING:
            // 调用FOC算法，模型允许输出时更新UVW三相占空比
            MotorControl_FOCStep(sample);
            if(SD_MosCtr)
                MotorControl_Output(UVoltage_PWM, VVoltage_PWM, WVoltage_PWM);
            else
                MotorControl_Stop(MOTOR_MODEL_REJECTED);
            break;

        default:
            break;
    }
}
