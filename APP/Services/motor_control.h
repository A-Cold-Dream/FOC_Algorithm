#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include "My_FOC.h"
#include "MT6701CT.h"
#include "adc.h"
#include "spi.h"
#include "tim.h"
#include <math.h>
#include <stdlib.h>
#include <stdint.h>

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

#define ENCODER_CPR         16384U//编码器最大计数
#define MOTOR_POLE_PAIRS    7//极对数
#define MOTOR_MAX_RPM       300U//正转测试上限，与H7摇杆和FOC模型一致

typedef struct{
    float ia;               // A相采样电流
    float ib;               // B相采样电流
    float vbus;             // 母线电压
    uint16_t position;      // 编码器机械位置
    uint16_t frame_id;      // 编码器帧序号
    uint8_t current_valid;  // 电流采样是否有效
    uint8_t encoder_valid;  // 编码器数据是否有效
} motor_sample_t;//定义电机需要获取使用的数据

typedef enum{
    MOTOR_STOPPED,	        //停机，未获得启动许可
    MOTOR_ALIGNING,	        //正在进行自动标定
    MOTOR_ALIGN_RELEASE,	//标定完成，释放PWM并清理模型积分
    MOTOR_READY,	        //标定完成，等待速度指令
    MOTOR_RUNNING,	        //闭环运行
    MOTOR_ESTOP,	        //急停锁定

    MOTOR_ENCODER_ERROR,    //编码器数据获取错误
    MOTOR_BUS_ERROR,        //母线电压获取错误
    MOTOR_ALIGN_ERROR,      //对齐位置或电流极性校验失败
    MOTOR_CURRENT_ERROR,    //ADC1电流采样无效
    MOTOR_ALIGN_CURRENT_LIMIT,//标定电流超限
    MOTOR_MODEL_REJECTED    //闭环运行时模型撤销PWM许可
} motor_state_t;//定义电机状态

typedef struct{
    motor_state_t state;    // 电机当前状态
    int16_t target_rpm;     // 电机实际接收的目标转速
    float actual_rpm;       // 电机实际转速
    float elec_angle;       // 电角度
    float vbus;             // 母线电压
    uint16_t zero_raw;      // 编码器零位
    int8_t direction;       // 编码器方向
    uint8_t pwm_enable;     // PWM输出状态
} motor_status_t;//定义电机输出数据

void MotorControl_Init(void);// 电机初始化
uint8_t MotorControl_RequestAlign(void);// 返回1表示接受标定请求，进入MOTOR_READY才算完成
void MotorControl_SetSpeed(int16_t rpm);// 正转1~300 rpm，给0关PWM并保留标定结果
void MotorControl_Disarm(void);// 关闭电机并撤销启动许可
void MotorControl_EmergencyStop(void);// 电机急停并锁定
void MotorControl_Step(const motor_sample_t *sample);// 在ADC1注入完成回调中执行电机控制
void MotorControl_GetStatus(motor_status_t *status);// 获取电机运行信息

#endif
