# FOC_Algorithm · STM32G474 电机矢量控制

基于 **STM32G474RET6** 的 2208 无刷电机控制固件。G4 通过 MT6701 获取转子位置，采集两相电流，在 ADC1 注入转换完成回调中运行 Simulink 生成的 FOC 算法，并用 TIM1 输出三相互补 PWM。

控制板可以独立完成零位标定和 **100 rpm 本地闭环测试**，也可以接收 STM32H757 或 USB-CAN 的挡位与转速指令。USART3 同时向 VOFA+ 输出目标转速、实际转速和母线电压等七路数据。

[控制架构](#控制架构) · [硬件连接](#硬件连接) · [编译固件](#编译固件) · [本地闭环测试](#本地闭环测试) · [CAN 联调](#can-联调) · [波形与故障定位](#波形与故障定位) · [源码导航](#源码导航)

> 当前固件使用 MT6701 实现**有感正转闭环**，目标范围为 1～300 rpm，给定 0 rpm 时关闭 PWM。无感观测器和有感 / 无感切换尚未接入。CAN 使用项目自定义的经典 CAN 报文。

## 控制架构

```mermaid
flowchart TD
    K["KEY1 标定 · KEY3 本地测试"] --> T["FreeRTOS · MotorTask"]
    H["H757 或 USB-CAN"] -->|0x123| C["FDCAN2 · CANTask"]
    C -->|挡位与目标转速| T
    C -->|0x124| H
    T -->|标定请求与转速给定| M["MotorControl_Step"]
    A["ADC1 两相电流 · ADC2 母线电压"] --> M
    E["MT6701 · SPI1 DMA"] -->|位置与帧有效性| M
    M -->|电流、电角度与转速| F["My_FOC_step · 速度环与电流环"]
    F -->|三相占空比与输出许可| P["TIM1 · 三相互补 PWM"]
    X["KEY4 · EXTI"] -->|关闭输出并锁定| P
    M -->|状态快照| C
    M -->|状态快照| U["TelemetryTask · USART3 DMA"]
    U --> V["VOFA+ · FireWater"]
```

**控制周期由 TIM1 决定。** TIM1 采用中心对齐模式，通道 4 的 OC4REF 经 TRGO 触发 ADC 采样。ADC1 注入转换完成后，固件读取 A、B 相电流和最近一帧编码器位置，调用 `MotorControl_Step()` 执行标定或闭环控制。FreeRTOS 任务负责接收指令、切换状态和发送数据。

| 执行位置 | 周期或触发条件 | 主要工作 |
| --- | --- | --- |
| TIM1 更新中断 | 50 µs | 启动一次 MT6701 读取，DMA 完成后发布位置和帧序号 |
| ADC1 注入完成回调 | 50 µs，20 kHz | 电流采样、状态检查、闭环电流 PI 与空间矢量调制 |
| `My_FOC_step()` 内部 | 每 20 个控制周期，1 ms | 速度 PI 计算 q 轴参考电流，限幅 ±0.5 A |
| `MotorControl_SpeedCalculate()` | 每 100 个控制周期，5 ms | 累加机械角增量，处理跨零并换算为 rpm |
| `StartMotorTask` | 按键通知或等待 1 ms | 处理标定、本地给速、CAN 指令与超时停机 |
| `StartKeyTask` / `StartLedTask` | 5 ms 扫描 / 队列唤醒 | 按键消抖，分发电机通知与 LED 事件 |
| `StartCANTask` | 20 ms | 取出最新的 4 字节控制帧并发送反馈 |
| `StartTelemetryTask` | 50 ms | 优先发送一帧波形，再处理至多一条调试日志 |

## 硬件连接

下表对应 [CubeMX 工程](FOC_Algorithm.ioc) 和当前板级驱动。引脚名均以 MCU 为准。

| 功能 | STM32G474 引脚 | 对应信号 |
| --- | --- | --- |
| 三相 PWM | PA8 / PA9 / PA10 | TIM1_CH1 / CH2 / CH3，对应 U / V / W |
| 三相互补 PWM | PB13 / PB14 / PB15 | TIM1_CH1N / CH2N / CH3N |
| A、B 相电流 | PA2 / PA1 | ADC1 注入组 Rank 1 为 IN3，Rank 2 为 IN2 |
| 母线电压 | PC5 | ADC2_IN11，循环 DMA 采样 |
| MT6701 | PB3 / PB4 / PD2 | SPI1 时钟 / 编码器数据输入 / 片选 |
| CAN 收发器 | PB5 / PB6 | FDCAN2_RX / FDCAN2_TX |
| USB 转串口 | PB10 / PB11 | USART3_TX / USART3_RX，观察波形时将 PB10 接串口模块 RX，并共地 |
| KEY1～KEY4 | PC9 / PC8 / PC7 / PC6 | 低电平按下，KEY4 使用下降沿外部中断 |
| LED1～LED3 | PC13 / PC14 / PC15 | 高电平点亮 |

上电后，固件在 PWM 关闭时采集 **128 组** A、B 相原始值，分别求平均作为电流零偏。以下换算基于当前板的 3.3 V 参考电压、12 位 ADC、5 mΩ 采样电阻、50 倍电流放大和 16 倍母线电压还原系数。

```text
相电流 (A)  = (ADC 原始值 − 本相零偏) × 3.3 / 4096 / (0.005 × 50)
母线电压 (V) = ADC2 采样均值 × 3.3 × 16 / 4096
```

闭环计算前，固件按标定结果修正 A、B 相电流极性，再用 `Ic = −Ia − Ib` 重建 C 相。更换电机或采样电路时，先核对 [电机极对数与标定参数](APP/Services/motor_control.h)、[采样换算](APP/Tasks/adc_app.c) 和 [TIM1 输出配置](Core/Src/tim.c)。

## 编译固件

准备 **CMake 3.22 或更高版本**、**Ninja** 和 **Arm GNU Toolchain**，确保 `cmake`、`ninja`、`arm-none-eabi-gcc` 和 `arm-none-eabi-g++` 在 PATH 中。仓库已包含 HAL、FreeRTOS 和 Simulink Coder R2021b 生成的 [My_FOC 源码](Middlewares/FOC/Generated)，编译固件无需安装 MATLAB。仓库未包含原始 `.slx` 模型。

```sh
git clone https://github.com/A-Cold-Dream/FOC_Algorithm.git
cd FOC_Algorithm

cmake --preset Debug
cmake --build --preset Debug

cmake --preset Release
cmake --build --preset Release
```

两种配置分别生成 `build/Debug/FOC_Algorithm.elf` 和 `build/Release/FOC_Algorithm.elf`。选择对应 ELF 通过 SWD 下载到目标板。[Debug 配置](CMakeLists.txt) 对高频采样和控制相关源文件单独启用了 `-O2`，单步调试这些文件时部分变量可能被优化。

重新用 CubeMX 生成代码时，请保留 [spi.c](Core/Src/spi.c) 的用户代码。工程在 CubeMX 中选择 RX Only 以保留 PB5 给 FDCAN2，运行时切到双线模式，用 DMA 发送占位字节产生 MT6701 所需的时钟。

## 本地闭环测试

> [!WARNING]
> KEY1 标定时会给绕组施加电压，转子会移动。测试前固定电机、卸下桨叶和负载，使用限流电源并准备独立断电手段。KEY4 通过软件中断关闭 TIM1 主输出，当前工程未启用 TIM1 Break / Break2 硬件关断。

1. **检查上电状态。** 暂停 CAN 周期发送，打开 VOFA+，选择 FireWater 和 `115200 8N1`。确认 CH4 为 `0`，CH6 为 `0`，CH2 与实测母线电压相符。
2. **按一次 KEY1。** 无需 CAN 在线。观察 CH4 从 `1` 进入 `3`，表示标定完成，电机在零速待命。中间的 `2` 只持续约 20 ms，50 ms 一帧的波形可能采不到。
3. **按一次 KEY3。** 松手后保持 100 rpm 给定。检查 CH3 为 `100`、CH4 为 `4`、CH6 为 `1`，再看 CH1 是否跟随 CH3。此时 CH0 可以为 `0`。
4. **再次按 KEY3。** 目标清零、关闭 PWM，回到 `MOTOR_READY` 并保留标定结果。KEY2 只参与 LED 控制。
5. **需要急停时按 KEY4。** 固件关闭 PWM 并锁定在 `MOTOR_ESTOP`。排除原因并释放按键后，复位 MCU，再按 KEY1 标定。

**本地测试期间，CAN 指令和 CAN 超时都不会结束 KEY3 测试。** 切换到 CAN 控制前，请先按第二次 KEY3 停止本地测试。

<details>
<summary>KEY1 如何得到编码器零位和方向？</summary>

当前电机配置为 7 极对，MT6701 每机械圈 16384 个计数。标定过程约 1.22 s，分为四个阶段。

| 阶段 | 时间 | 处理内容 |
| --- | --- | --- |
| 0° 电角度对齐 | 600 ms | 前 300 ms 将对齐电压逐步升至 3 V，最后 100 ms 取平均位置作为零位，并判断两相电流极性 |
| 扫动磁场 | 400 ms | 将磁场从 0° 转到 90° 电角度 |
| 稳定与校验 | 200 ms | 比较两次平均位置，按位移符号确定编码器方向，并校验位移和电流 |
| 释放 | 20 ms | 关闭 PWM，禁用模型输出，随后进入待命 |

90° 电角度对应约 `16384 / (4 × 7) ≈ 585` 个机械位置计数。标定后，固件将机械位置减去零位，乘以方向与极对数，再把电角度归一化到 `[0, 2π)`。3 V 只用于对齐，运行时 d、q 轴电压由电流环计算。

</details>

## CAN 联调

FDCAN2 工作在 **经典 CAN、500 kbit/s、11 位标准数据帧** 模式。多字节字段均为小端序。建议上位控制器每 **20 ms** 发送一帧，接收超时阈值为 **100 ms**。

### 控制帧 0x123 · H757 → G4 · 4 字节

| 字节 | 类型 | 含义 |
| --- | --- | --- |
| 0～1 | `uint16_t` | 目标转速，单位 rpm |
| 2 | `uint8_t` | `0` 空挡 N，`1` 前进挡 D，`2` 倒挡 R。当前仅支持正转 |
| 3 | `uint8_t` | 报文计数，USB-CAN 测试时可固定。超时依据 G4 记录的实际接收时刻判断 |

在 PCAN-View 中设置 **ID 123h、DLC 4、周期 20 ms**。按 KEY1 标定后，依次修改同一条周期帧的数据，每组保持几个发送周期。

| 目的 | 数据（十六进制） | 预期结果 |
| --- | --- | --- |
| D 挡回零 | `00 00 01 01` | 保持待命，允许后续给速 |
| 正转 100 rpm | `64 00 01 01` | CH3 变为 100，CH4 变为 4 |
| 正转 256 rpm | `00 01 01 01` | CH3 变为 256，可验证高低字节顺序 |
| 正常停机 | `00 00 01 01` | 关 PWM，保留标定 |
| 切回空挡 | `00 00 00 01` | 再挂 D 挡时需要先回零 |

- 进入待命后，若首帧为新收到的 D 挡非零指令，电机可以直接启动。若待命时已有旧的非零指令，或刚从空挡切回 D 挡，先发送一帧 D 挡零速。调试时建议始终从 D 挡零速开始。
- CAN 控制期间，若电机已接受非零给定，**通信中断 100 ms** 或收到倒挡、超出 300 rpm、空挡非零等非法指令都会关闭 PWM 并撤销启动许可。恢复通信后需重新按 KEY1。
- 正常停机时，**先发送零速并确认 CH4 回到 `3`，再关闭周期发送**。直接停止发送会在运行中触发超时停机。

### 反馈帧 0x124 · G4 → H757 · 8 字节

`CANTask` 每 20 ms 处理一次接收队列。同一周期收到多条 `0x123` 四字节指令时，只保留最后一条并回复一帧。没有新指令的周期不发送反馈。

| 字节 | 类型 | 含义 |
| --- | --- | --- |
| 0～1 | `int16_t` | 带方向的实际转速，单位 rpm |
| 2～3 | `uint16_t` | 母线电压，单位 0.01 V |
| 4～7 | `uint32_t` | 累计机械整圈数，正反转均累计 |

例如 `64 00 9C 04 03 00 00 00` 表示实际转速 100 rpm、母线电压 11.80 V、累计 3 圈。收到反馈说明 G4 处理了报文，是否已接受转速可通过 CH3 判断。

## 波形与故障定位

USART3 使用 DMA 和任务通知发送 FireWater 文本，每 **50 ms** 一帧。VOFA+ 的时间间隔可设为 50 ms。以下是本地测试时的一帧模拟数据。

```text
0.00,100.34,11.80,100.00,4.00,-1.00,1.00
```

| CH0 | CH1 | CH2 | CH3 | CH4 | CH5 | CH6 |
| --- | --- | --- | --- | --- | --- | --- |
| CAN 请求 rpm | 实际 rpm | 母线 V | 已接受目标 rpm | 电机状态 | 标定方向 | PWM 使能 |

**有目标速度却不转时，先对照 CH0、CH3 和 CH1。** CH0 有值而 CH3 为零，先检查标定、挡位、回零条件和本地测试状态。CH3 有值但 CH1 不跟随，再检查 CH4 和 CH6。CH5 的 `+1` 或 `−1` 表示标定得到的编码器方向系数，当前转向看 CH1 的符号。

| CH4 | 状态 | 含义或排查方向 |
| --- | --- | --- |
| 0 | `MOTOR_STOPPED` | 等待 KEY1。若运行中回到 0，检查 CAN 周期和指令值 |
| 1 / 2 | `MOTOR_ALIGNING` / `MOTOR_ALIGN_RELEASE` | 标定中 / 释放 PWM |
| 3 / 4 | `MOTOR_READY` / `MOTOR_RUNNING` | 已标定待命 / 闭环运行 |
| 5 | `MOTOR_ESTOP` | KEY4 急停锁定 |
| 6 | `MOTOR_ENCODER_ERROR` | 检查 MT6701 帧更新、CRC 和磁场状态 |
| 7 | `MOTOR_BUS_ERROR` | 检查母线采样值是否在固件判定范围 8～16 V 内 |
| 8 | `MOTOR_ALIGN_ERROR` | 检查转子是否稳定、标定位移和电流极性是否符合预期 |
| 9 | `MOTOR_CURRENT_ERROR` | 检查 ADC1 注入组原始值和采样错误 |
| 10 | `MOTOR_ALIGN_CURRENT_LIMIT` | 标定时 A、B 相电流绝对值之和超过 0.8 A |
| 11 | `MOTOR_MODEL_REJECTED` | 模型撤销 PWM 许可，检查三相电流、速度、电角度和母线电压 |

若波形停更，可在调试器中观察 `uart_wave_sent`、`uart_wave_drop` 和 `uart_tx_timeout`，分别统计波形发送完成、波形丢弃和串口发送等待超时次数。

## 源码导航

| 想修改的内容 | 入口 |
| --- | --- |
| 启动顺序、ADC 校准和定时器启动 | [main.c](Core/Src/main.c) · [system_init.c](System/system_init.c) |
| 按键行为、本地测试转速、任务调度 | [app_freertos.c](Core/Src/app_freertos.c) |
| 自动标定、测速、控制状态与 PWM 输出 | [motor_control.c](APP/Services/motor_control.c) · [motor_control.h](APP/Services/motor_control.h) |
| 电流零偏和母线采样 | [adc_app.c](APP/Tasks/adc_app.c) |
| MT6701 原始帧解析和位置读取 | [MT6701CT.c](BSP/MT6701/MT6701CT.c) |
| 速度 PI、电流 PI 和 SVPWM | [My_FOC.c](Middlewares/FOC/Generated/My_FOC.c) · [My_FOC.h](Middlewares/FOC/Generated/My_FOC.h) |
| CAN 过滤、协议字段与超时 | [can.c](BSP/CAN/can.c) · [can_app.c](APP/Tasks/can_app.c) · [can_app.h](APP/Tasks/can_app.h) |
| VOFA+ 通道和 `uart_printf()` | [uart_app.c](APP/Tasks/uart_app.c) · [uart.c](BSP/UART/uart.c) |

## 许可证

项目采用 [MIT License](LICENSE)。第三方库和生成代码的许可信息请查阅各自的源文件及随附声明。
