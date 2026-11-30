#include "motor_control.h"




// #define MOTOR_POLE_PAIRS     7
// #define CURRENT_ZERO_SAMPLES 128U
// #define SPEED_SAMPLE_STEPS   100U   /* 100 x 50 us = 5 ms */
// #define CURRENT_PER_COUNT    (3.3f / (4096.0f * 0.005f * 50.0f))
// #define VBUS_PER_COUNT       (3.3f * 16.0f / 4096.0f)
// #define ENCODER_FRAME_VALID  (1U << 15)
// #define MOTOR_RUN_REQUEST    (1U << 16)
// #define MOTOR_START_EVENT    (1U << 17)
// #define COUNTS_MASK          (MT6701CT_COUNTS_PER_TURN - 1U)
// #define ALIGN_RAMP_STEPS     6000U  // 300 ms
// #define ALIGN_HOLD_STEPS     12000U // 含爬升在内共 600 ms
// #define ALIGN_SWEEP_STEPS    8000U  // 400 ms 转过 90° 电角度
// #define ALIGN_SETTLE_STEPS   4000U  // 200 ms 等待转子稳定
// #define ALIGN_STABLE_STEPS   2000U  // 用最后 100 ms 判断稳定
// #define ALIGN_RELEASE_STEPS  400U   // 20 ms 关断后再接管闭环
// #define ALIGN_VOLTAGE        1.5f
// #define ALIGN_CURRENT_LIMIT  0.8f
// #define ALIGN_ANGLE          1.570796327f
// #define ALIGN_SWEEP_COUNTS   (MT6701CT_COUNTS_PER_TURN / (4U * MOTOR_POLE_PAIRS))
// #define ALIGN_STABLE_COUNTS  (MT6701CT_COUNTS_PER_TURN / 360U)

// // 无效帧低 16 位记录故障，高字节为原因，低字节为对应状态码
// enum{
//     ENCODER_FAULT_NO_FRAME = 0x0100U,
//     ENCODER_FAULT_START    = 0x0200U,
//     ENCODER_FAULT_SPI      = 0x0300U,
//     ENCODER_FAULT_CRC      = 0x0400U,
//     ENCODER_FAULT_FIELD    = 0x0500U
// };

// volatile uint16_t motor_encoder_zero_raw;
// volatile int32_t motor_encoder_direction;
// volatile uint16_t motor_encoder_raw;
// volatile uint8_t motor_encoder_status;
// volatile uint16_t motor_encoder_fault;
// volatile uint32_t motor_encoder_samples;
// volatile uint32_t model_steps;
// volatile motor_state_t motor_state;

// static MT6701CT_Handle encoder;
// static volatile uint32_t encoder_frame;
// static volatile uint32_t motor_command = 50U;
// static volatile float motor_vbus;
// static volatile float motor_wave[MOTOR_WAVE_CHANNELS];

// void MotorControl_Init(void)
// {
//     // 初始化生成的 FOC 模型、MT6701 SSI 和 ADC 采样
//     My_FOC_initialize();
//     if(MT6701CT_InitSSI(&encoder, &hspi1, GPIOD, GPIO_PIN_2, 5312500U, 2U) != MT6701CT_OK ||
//        HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK ||
//        HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK ||
//        HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK){
//         Error_Handler();
//     }

//     // 启动 TIM1 触发 ADC 采样，功率输出保持关断
//     __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);
//     LL_TIM_CC_EnableChannel(TIM1, LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH1N |
//                             LL_TIM_CHANNEL_CH2 | LL_TIM_CHANNEL_CH2N |
//                             LL_TIM_CHANNEL_CH3 | LL_TIM_CHANNEL_CH3N |
//                             LL_TIM_CHANNEL_CH4);
//     if(HAL_TIM_Base_Start(&htim1) != HAL_OK){
//         Error_Handler();
//     }
// }

// void MotorControl_RequestStart(uint16_t rpm)
// {
//     // 每次收到 KEY1 都发布新的启动事件，失败后可以再次短按重试
//     uint32_t event = (motor_command ^ MOTOR_START_EVENT) & MOTOR_START_EVENT;
//     motor_command = event | MOTOR_RUN_REQUEST | rpm;
// }

// void MotorControl_SetCommand(uint16_t rpm,uint8_t run)
// {
//     // 更新转速给定和运行请求，保留 KEY1 的启动事件
//     motor_command = (motor_command & MOTOR_START_EVENT) | rpm |
//                     (run ? MOTOR_RUN_REQUEST : 0U);
// }

// void MotorControl_UpdateBus(void)
// {
//     // 在 MotorTask 中读取 ADC2 母线电压，换算为 V 供控制环使用
//     float volts = 0.0f;
//     if(HAL_ADC_Start(&hadc2) == HAL_OK){
//         if(HAL_ADC_PollForConversion(&hadc2, 1U) == HAL_OK){
//             volts = (float)HAL_ADC_GetValue(&hadc2) * VBUS_PER_COUNT;
//         }
//         HAL_ADC_Stop(&hadc2);
//     }
//     motor_vbus = volts;
// }

// void MotorControl_ReadWave(float data[MOTOR_WAVE_CHANNELS])
// {
//     // 取出同一次控制周期的波形数据交给串口任务
//     uint32_t primask = __get_PRIMASK();
//     __disable_irq();
//     for(uint32_t i = 0; i < MOTOR_WAVE_CHANNELS; i++){
//         data[i] = motor_wave[i];
//     }
//     __set_PRIMASK(primask);
// }

// void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
// {
//     if(hspi == &hspi1){
//         // 在 SPI DMA 完成回调中调用 SSI 解帧 API，发布角度或故障码
//         MT6701CT_Sample sample;
//         uint32_t frame = (encoder_frame & 0xFFFF0000U) + 0x10000U;
//         MT6701CT_Result result = MT6701CT_FinishSSI_DMA(&encoder, HAL_OK, &sample);
//         if(result == MT6701CT_OK){
//             motor_encoder_raw = sample.raw_angle;
//             motor_encoder_status = sample.ssi_status;
//             if((sample.ssi_status & (MT6701CT_LOSS_OF_TRACK | MT6701CT_FIELD_MASK)) == 0U){
//                 frame |= ENCODER_FRAME_VALID | sample.raw_angle;
//             }
//             else{
//                 frame |= ENCODER_FAULT_FIELD | sample.ssi_status;
//             }
//         }
//         else{
//             frame |= (result == MT6701CT_CRC_ERROR) ? ENCODER_FAULT_CRC : ENCODER_FAULT_SPI;
//         }
//         encoder_frame = frame;
//     }
// }

// void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
// {
//     if(hspi == &hspi1){
//         // 结束本次 SSI 传输，将 HAL SPI 错误码交给 ADC 回调
//         MT6701CT_FinishSSI_DMA(&encoder, HAL_ERROR, NULL);
//         uint32_t frame = (encoder_frame & 0xFFFF0000U) + 0x10000U;
//         encoder_frame = frame | ENCODER_FAULT_SPI | (HAL_SPI_GetError(hspi) & 0xFFU);
//     }
// }

// static int32_t MotorControl_EncoderDelta(uint16_t raw,uint16_t previous)
// {
//     // 将跨过编码器零点的计数差换成最短有符号位移
//     return (int32_t)((raw - previous + 8192U) & COUNTS_MASK) - 8192;
// }

// static uint8_t MotorControl_AlignStep(uint16_t raw,uint32_t step,float duty[3])
// {
//     static uint16_t stable_raw, first_raw;
//     const uint32_t sweep_end = ALIGN_HOLD_STEPS + ALIGN_SWEEP_STEPS;
//     const uint32_t align_end = sweep_end + ALIGN_SETTLE_STEPS;
//     float voltage = ALIGN_VOLTAGE;
//     float angle = 0.0f;

//     // 对齐阶段使用实测相电流，沿用模型的 0.8 A 相电流上限
//     if(fabsf(ACurrent_Sample) > ALIGN_CURRENT_LIMIT ||
//        fabsf(BCurrent_Sample) > ALIGN_CURRENT_LIMIT ||
//        fabsf(CCurrent_Sample) > ALIGN_CURRENT_LIMIT){
//         motor_state = MOTOR_ALIGN_CURRENT_LIMIT;
//         return 0;
//     }

//     // 在 0° 电角度渐增对齐电压，等待转子稳定后开始正向扫角
//     if(step < ALIGN_RAMP_STEPS){
//         voltage *= (float)step / ALIGN_RAMP_STEPS;
//     }
//     if(step == ALIGN_HOLD_STEPS - ALIGN_STABLE_STEPS || step == align_end - ALIGN_STABLE_STEPS){
//         stable_raw = raw;
//     }
//     if(step == ALIGN_HOLD_STEPS){
//         if((unsigned)abs(MotorControl_EncoderDelta(raw, stable_raw)) > ALIGN_STABLE_COUNTS){
//             motor_state = MOTOR_ALIGN_ERROR;
//             return 0;
//         }
//         first_raw = raw;
//     }
//     if(step >= ALIGN_HOLD_STEPS){
//         angle = (step < sweep_end) ? ALIGN_ANGLE * (float)(step - ALIGN_HOLD_STEPS) / ALIGN_SWEEP_STEPS :
//                                      ALIGN_ANGLE;
//     }

//     // 用扫过 90° 电角度的编码器位移判断方向，并记录首个对齐点的零位
//     if(step == align_end){
//         int32_t delta = MotorControl_EncoderDelta(raw, first_raw);
//         unsigned moved = (unsigned)abs(delta);
//         if(moved < ALIGN_SWEEP_COUNTS / 2U || moved > ALIGN_SWEEP_COUNTS * 3U / 2U ||
//            (unsigned)abs(MotorControl_EncoderDelta(raw, stable_raw)) > ALIGN_STABLE_COUNTS){
//             motor_state = MOTOR_ALIGN_ERROR;
//             return 0;
//         }
//         motor_encoder_zero_raw = first_raw;
//         motor_encoder_direction = (delta > 0) ? 1 : -1;
//         motor_state = MOTOR_ALIGN_RELEASE;
//         return 0;
//     }

//     // 将对齐用的定子电压矢量换算成三相占空比
//     float ua = voltage * cosf(angle);
//     float ub = -0.5f * ua + 0.866025404f * voltage * sinf(angle);
//     float uc = -ua - ub;
//     float offset = -0.5f * (fmaxf(ua, fmaxf(ub, uc)) + fminf(ua, fminf(ub, uc)));
//     float inv_vbus = 1.0f / VBus_Sample;
//     duty[0] = 0.5f + (ua + offset) * inv_vbus;
//     duty[1] = 0.5f + (ub + offset) * inv_vbus;
//     duty[2] = 0.5f + (uc + offset) * inv_vbus;
//     return 1;
// }

// void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
// {
//     if(hadc != &hadc1){
//         return;
//     }

//     static uint32_t zero_a, zero_b, zero_count;
//     static uint32_t last_frame;
//     static uint8_t last_angle_fresh;
//     static MT6701CT_Result last_start_result;
//     static uint16_t previous_raw;
//     static uint8_t have_angle, pwm_enabled;
//     static uint32_t previous_start, align_step;
//     static int32_t speed_delta;
//     static uint32_t speed_steps;

//     // 读取 MT6701 上一帧有效角度，同时发起下一帧 SSI DMA
//     uint32_t frame = encoder_frame;
//     uint8_t new_frame = (frame != last_frame);
//     uint8_t angle_fresh = (new_frame && (frame & ENCODER_FRAME_VALID) != 0U);
//     uint16_t raw = (uint16_t)(frame & COUNTS_MASK);
//     MT6701CT_Result start_result = last_start_result;
//     last_frame = frame;
//     MT6701CT_Result next_result = MT6701CT_StartSSI_DMA(&encoder);

//     // 保留 DMA 启动失败码，后续 BUSY 可能是同一次失败导致的
//     if(next_result != MT6701CT_BUSY || start_result == MT6701CT_OK){
//         last_start_result = next_result;
//     }

//     // DMA 完成结果迟到时，只沿用紧邻上一拍收到的有效角度
//     uint8_t frame_pending = !new_frame && (start_result == MT6701CT_OK || start_result == MT6701CT_BUSY);
//     uint8_t angle_valid = angle_fresh || (frame_pending && last_angle_fresh);
//     last_angle_fresh = angle_fresh;

//     // 从 ADC1 注入 Rank 1、2 获取 A、B 相采样，上电先计算电流零偏
//     uint32_t raw_a = HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_1);
//     uint32_t raw_b = HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_2);
//     if(zero_count < CURRENT_ZERO_SAMPLES){
//         zero_a += raw_a;
//         zero_b += raw_b;
//         zero_count++;
//         return;
//     }

//     // 由编码器原始计数换算电角度，并每 5 ms 更新机械转速
//     int32_t direction = motor_encoder_direction;
//     if(angle_valid){
//         motor_encoder_samples += angle_fresh;
//         int32_t angle = ((int32_t)raw - motor_encoder_zero_raw) * MOTOR_POLE_PAIRS;
//         angle = (direction == -1) ? -angle : angle;
//         ElecAngle_rad = (float)((uint32_t)angle & COUNTS_MASK) *
//                         (6.283185307f / MT6701CT_COUNTS_PER_TURN);
//         if(have_angle){
//             speed_delta += MotorControl_EncoderDelta(raw, previous_raw);
//             if(++speed_steps == SPEED_SAMPLE_STEPS){
//                 MotorActSpd_rpm = (float)((direction == -1) ? -speed_delta : speed_delta) *
//                                   (60.0f / (MT6701CT_COUNTS_PER_TURN * 0.005f));
//                 speed_delta = 0;
//                 speed_steps = 0;
//             }
//         }
//         previous_raw = raw;
//         have_angle = 1;
//     }
//     else{
//         have_angle = 0;
//         speed_delta = 0;
//         speed_steps = 0;
//         MotorActSpd_rpm = 0.0f;
//     }

//     // 用实测零偏换算 A、B 相电流，重建 C 相并读取母线电压
//     ACurrent_Sample = ((float)zero_a / CURRENT_ZERO_SAMPLES - (float)raw_a) * CURRENT_PER_COUNT;
//     BCurrent_Sample = ((float)zero_b / CURRENT_ZERO_SAMPLES - (float)raw_b) * CURRENT_PER_COUNT;
//     CCurrent_Sample = -ACurrent_Sample - BCurrent_Sample;
//     VBus_Sample = motor_vbus;

//     // 接收 MotorTask 发布的按键命令，首次启动先做编码器对齐
//     uint32_t command = motor_command;
//     uint32_t start = command & MOTOR_START_EVENT;
//     uint8_t new_start = (start != previous_start);
//     uint8_t request = (command & MOTOR_RUN_REQUEST) != 0U;
//     uint8_t active = motor_state == MOTOR_ALIGNING || motor_state == MOTOR_ALIGN_RELEASE ||
//                      motor_state == MOTOR_RUNNING;
//     previous_start = start;
//     if(!request){
//         motor_state = MOTOR_STOPPED;
//     }
//     else if(new_start || active){
//         if(!angle_valid){
//             // 保存进入编码器错误状态时的原因，供串口任务打印
//             if(new_frame){
//                 motor_encoder_fault = (uint16_t)frame;
//             }
//             else{
//                 uint16_t reason = frame_pending ? ENCODER_FAULT_NO_FRAME : ENCODER_FAULT_START;
//                 motor_encoder_fault = (uint16_t)(reason | start_result);
//             }
//             motor_state = MOTOR_ENCODER_ERROR;
//         }
//         else if(VBus_Sample < 8.0f || VBus_Sample > 16.0f){
//             motor_state = MOTOR_BUS_ERROR;
//         }
//         else if(!active){
//             motor_state = (direction == 1 || direction == -1) ? MOTOR_RUNNING : MOTOR_ALIGNING;
//             align_step = 0;
//         }
//     }
//     if(motor_state == MOTOR_ALIGN_RELEASE && ++align_step >= ALIGN_RELEASE_STEPS){
//         motor_state = MOTOR_RUNNING;
//     }

//     // 将采样值和目标转速传入模型，调用 My_FOC_step()
//     MotorSpdRef = (int16_t)(command & 0xFFFFU);
//     RunEnable = (motor_state == MOTOR_RUNNING);
//     My_FOC_step();
//     ++model_steps;

//     // 对齐时输出标定电压，运行时取模型给出的三相占空比
//     float duty[3] = {UVoltage_PWM, VVoltage_PWM, WVoltage_PWM};
//     uint8_t enable_pwm = SD_MosCtr;
//     if(motor_state == MOTOR_ALIGNING){
//         enable_pwm = MotorControl_AlignStep(raw, align_step++, duty);
//         if(motor_state == MOTOR_ALIGN_RELEASE){
//             align_step = 0;
//         }
//     }
//     else if(motor_state == MOTOR_RUNNING && !enable_pwm){
//         motor_state = MOTOR_MODEL_REJECTED;
//     }

//     // 将 U/V/W 三相占空比写入 TIM1，并按当前状态控制桥驱使能
//     uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim1);
//     if(enable_pwm){
//         __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)(duty[0] * (float)period));
//         __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint32_t)(duty[1] * (float)period));
//         __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, (uint32_t)(duty[2] * (float)period));
//         if(!pwm_enabled){
//             __HAL_TIM_MOE_ENABLE(&htim1);
//             pwm_enabled = 1;
//         }
//     }
//     else{
//         pwm_enabled = 0;
//         __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);
//         __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, period / 2U);
//         __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, period / 2U);
//         __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, period / 2U);
//     }

//     // 保存本周期的电流、转速和角度，供 USART3 波形任务读取
//     motor_wave[0] = (float)MotorSpdRef;
//     motor_wave[1] = MotorActSpd_rpm;
//     motor_wave[2] = ElecAngle_rad;
//     motor_wave[3] = ACurrent_Sample;
//     motor_wave[4] = BCurrent_Sample;
//     motor_wave[5] = CCurrent_Sample;
//     motor_wave[6] = IqRef_A;
//     motor_wave[7] = VBus_Sample;
// }
