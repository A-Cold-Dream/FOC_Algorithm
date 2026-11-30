#ifndef MT6701CT_H
#define MT6701CT_H

#include <string.h>
#include "main.h"
#include "spi.h"

#define Value_2PI                  6.283185307f

//CS片选控制宏
#define MT6701_CS_LOW()            GPIOD ->BSRR = ((uint32_t)GPIO_PIN_2 << 16U)
#define MT6701_CS_HIGH()           GPIOD ->BSRR = GPIO_PIN_2;

//分辨率参数
#define MT6701_RESOLUTION_BITS     (14U)
#define MT6701_COUNTER_MAX         (1U << MT6701_RESOLUTION_BITS)

/*
 * MT6701 SSI 24位数据帧 (MSB先收到):
 *   raw[23]     = 错误/起始标志位 (正常=1)
 *   raw[22:9]   = 14位角度数据
 *   raw[8:5]    = 4位磁场状态
 *   raw[5:0]    = 6位CRC校验值
 */
#define MT6701_CRC_MASK            0x0000003FU
#define MT6701_ANGLE_MASK          0x007FE000U
#define MT6701_ANGLE_SHIFT         9U

//传感器状态
typedef struct{
    uint32_t data_raw;//SPI 24位原始值
    uint32_t data_last;//上一次有效数据
    uint8_t error_raw;//当前错误标志 (1=错误)
    uint8_t error_valid;//滤波后的错误标志
    uint16_t error_filter_cnt;//错误滤波计数器
    float mech_angle;//机械角度 [0, 2π] 弧度
} MT6701_SensorType;

extern uint8_t mt6701_rx_buf[3];

void  MT6701_Init(void);
void  MT6701_TriggerRead(void);         /* 拉低CS + 启动DMA读取，由TIM1 ISR调用 */
void  MT6701_ProcessDMA(void);          /* DMA完成后处理数据，由SPI回调调用 */
float MT6701_GetAngle(void);

// /* 在其他 STM32 系列的编译选项中，将此宏定义为对应的 HAL 头文件名。 */
// #ifndef MT6701CT_HAL_HEADER
// #define MT6701CT_HAL_HEADER "stm32g4xx_hal.h"
// #endif
// #include MT6701CT_HAL_HEADER

// #ifdef __cplusplus
// extern "C" {
// #endif

// #define MT6701CT_COUNTS_PER_TURN   16384U
// #define MT6701CT_I2C_ADDR_DEFAULT  0x06U
// #define MT6701CT_I2C_ADDR_ALT      0x46U

// /* SSI 磁场状态。低两位是枚举值，按键和失跟踪是独立标志。 */
// #define MT6701CT_FIELD_MASK       0x03U
// #define MT6701CT_FIELD_NORMAL     0x00U
// #define MT6701CT_FIELD_STRONG     0x01U
// #define MT6701CT_FIELD_WEAK       0x02U
// #define MT6701CT_BUTTON_PRESSED   0x04U
// #define MT6701CT_LOSS_OF_TRACK    0x08U

// typedef enum {
//     MT6701CT_OK = 0,
//     MT6701CT_INVALID_ARGUMENT,
//     MT6701CT_INVALID_SPI_CONFIG,
//     MT6701CT_NOT_INITIALIZED,
//     MT6701CT_BUSY,
//     MT6701CT_TIMEOUT,
//     MT6701CT_IO_ERROR,
//     MT6701CT_CRC_ERROR
// } MT6701CT_Result;

// typedef struct {
//     uint16_t raw_angle;  /* 机械角度计数 0~16383。 */
//     uint8_t ssi_status;  /* SSI 原始 Mg[3:0]。I2C 读取时此字段固定为 0。 */
// } MT6701CT_Sample;

// /* 每个编码器分配一个句柄，声明时可以用 {0} 初始化，成员由驱动填写。 */
// typedef struct {
//     uint32_t timeout_ms;
// #if defined(HAL_SPI_MODULE_ENABLED) && defined(HAL_GPIO_MODULE_ENABLED)
//     SPI_HandleTypeDef *spi;
//     GPIO_TypeDef *cs_port;
//     uint16_t cs_pin;
//     uint32_t cs_setup_cycles;
//     uint32_t cs_hold_cycles;
//     uint8_t ssi_tx[3];
//     uint8_t ssi_rx[3];
//     volatile uint8_t ssi_dma_active;
// #endif
// #if defined(HAL_I2C_MODULE_ENABLED)
//     I2C_HandleTypeDef *i2c;
//     uint8_t i2c_address_7bit;
// #endif
// } MT6701CT_Handle;

// #if defined(HAL_SPI_MODULE_ENABLED) && defined(HAL_GPIO_MODULE_ENABLED)
// /*
//  * 先初始化 SPI 和片选 GPIO。SPI 为主机、双线全双工、8 bit、MSB first、
//  * 软件 NSS，关闭硬件 CRC 和 TI 模式。使用 Mode 1 或 Mode 2，均在下降沿采样。
//  * MT6701 的 DO 接 MISO，CLK 接 SCK，CSN 接推挽 GPIO。芯片 MODE 接 VDD。
//  * sck_hz 填分频后的实际 SCK。系统时钟或 SCK 改变后重新调用此函数。
//  * MyFOC_closed_loop 示例（在 MX_GPIO_Init 和 MX_SPI1_Init 之后）：
//  * MT6701CT_InitSSI(&encoder, &hspi1, GPIOD, GPIO_PIN_2, 5312500U, 2U);
//  */
// MT6701CT_Result MT6701CT_InitSSI(MT6701CT_Handle *dev, SPI_HandleTypeDef *spi,
//                                 GPIO_TypeDef *cs_port, uint16_t cs_pin,
//                                 uint32_t sck_hz, uint32_t timeout_ms);

// /* 从 SPI 完成或错误回调调用 Finish，统一释放片选。 */
// MT6701CT_Result MT6701CT_StartSSI_DMA(MT6701CT_Handle *dev);
// MT6701CT_Result MT6701CT_FinishSSI_DMA(MT6701CT_Handle *dev, HAL_StatusTypeDef status,
//                                      MT6701CT_Sample *sample);
// #endif

// #if defined(HAL_I2C_MODULE_ENABLED)
// /* 芯片 MODE 和 CSN 接 VDD。传入 7 位地址，常用 0x06，无需左移。 */
// MT6701CT_Result MT6701CT_InitI2C(MT6701CT_Handle *dev, I2C_HandleTypeDef *i2c,
//                                 uint8_t address_7bit, uint32_t timeout_ms);
// #endif

// /*
//  * 阻塞读取一帧。失败时 sample 保持原值。SSI 返回 OK 表示 CRC 通过，
//  * 磁场强弱和失跟踪由 ssi_status 单独反映。应用需串行访问同一总线，
//  * 调用期间 HAL 时基需能正常更新。I2C 的超时参数按每次寄存器读取计。
//  */
// MT6701CT_Result MT6701CT_Read(const MT6701CT_Handle *dev, MT6701CT_Sample *sample);

// /* 将 0~16383 的原始机械角度计数换算成 [0, 360°) 或 [0, 2π)。 */
// float MT6701CT_ToDegrees(uint16_t raw_angle);
// float MT6701CT_ToRadians(uint16_t raw_angle);

// #ifdef __cplusplus
// }
// #endif

#endif
