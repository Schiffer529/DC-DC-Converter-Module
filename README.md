<div align="center">

# DC-DC Buck-Boost Converter Module

### 基于 STM32F407 的数字闭环 Buck-Boost 变换器固件

使用 ADC + DMA 连续采样输出电压，通过卡尔曼滤波和 PI 电压环调节 TIM1 互补 PWM 占空比。

[![MCU](https://img.shields.io/badge/MCU-STM32F407ZGT6-0b2638?style=for-the-badge&logo=stmicroelectronics&logoColor=white)](https://www.st.com/en/microcontrollers-microprocessors/stm32f407zg.html)
[![HAL](https://img.shields.io/badge/Framework-STM32Cube%20HAL-168fa5?style=for-the-badge)](https://www.st.com/en/embedded-software/stm32cubef4.html)
[![Keil](https://img.shields.io/badge/IDE-Keil%20MDK--ARM-f08a32?style=for-the-badge)](https://www.keil.com/)
[![Language](https://img.shields.io/badge/Language-Embedded%20C-f05279?style=for-the-badge&logo=c&logoColor=white)](#)

**168 MHz Cortex-M4F · 20 kHz 互补 PWM · 1 kHz 电压环 · 条件积分抗饱和**

</div>

![STM32F407 数字 Buck-Boost 变换器控制环路：输出电压经 ADC、DMA、滤波与 PI 控制后调节互补 PWM](docs/images/control-loop.svg)

> [!CAUTION]
> 这是面向功率电子实验的控制固件，不是可直接上电的完整电源产品。仓库未包含功率板原理图、PCB、BOM、额定输入/输出范围、功率等级或完整保护设计。错误的栅极驱动、死区、采样极性或 PI 参数可能损坏 MOSFET、驱动器、负载和测量设备，并可能造成触电、过热或起火。

## 目录

- [项目概览](#项目概览)
- [已经实现的功能](#已经实现的功能)
- [控制系统工作原理](#控制系统工作原理)
- [关键参数总览](#关键参数总览)
- [时钟与实时周期计算](#时钟与实时周期计算)
- [电压采样与标定](#电压采样与标定)
- [卡尔曼滤波](#卡尔曼滤波)
- [PI 电压控制器](#pi-电压控制器)
- [PWM 与死区](#pwm-与死区)
- [引脚与外设资源](#引脚与外设资源)
- [启动与运行流程](#启动与运行流程)
- [仓库结构](#仓库结构)
- [开发环境](#开发环境)
- [编译与烧录](#编译与烧录)
- [调试与观测](#调试与观测)
- [标定与参数整定](#标定与参数整定)
- [常见问题](#常见问题)
- [当前限制](#当前限制)
- [建议扩展路线](#建议扩展路线)
- [安全检查清单](#安全检查清单)
- [许可证说明](#许可证说明)

## 项目概览

本仓库是一个由 STM32CubeMX 生成并使用 STM32 HAL 开发的裸机固件工程，目标芯片为 **STM32F407ZGT6**。工程使用：

- `ADC1_IN1` 采集经过模拟调理的输出电压；
- `DMA2 Stream0` 以循环模式把 ADC 结果写入内存；
- 一维卡尔曼滤波器降低采样噪声；
- 线性标定公式把 ADC 码值换算为实际电压；
- `TIM7` 每 1 ms 执行一次 PI 电压控制；
- `TIM1_CH1` 与 `TIM1_CH1N` 输出 20 kHz 互补 PWM；
- 软件把占空比限制在 25%—75%，并使用条件积分减轻积分饱和。

主循环保持为空，采样更新和闭环控制均通过 HAL 回调完成。核心逻辑位于 [`Core/Src/main.c`](Core/Src/main.c)。

### 项目定位

这个工程适合作为以下任务的起点：

- STM32 数字电源控制算法实验；
- Buck、Boost 或 Buck-Boost 功率级的互补 PWM 验证；
- ADC + DMA + 定时中断的闭环控制教学；
- 电压采样标定、滤波与 PI 参数整定；
- 在已有硬件保护基础上构建更完整的数字电源固件。

仓库名称和注释将目标称为 Buck-Boost，但仅凭当前固件无法确定实际功率级的完整拓扑、额定功率和开关器件连接方式。请以真实原理图和实物为准。

## 已经实现的功能

| 模块 | 当前实现 |
| --- | --- |
| 系统时钟 | HSI + PLL，内核时钟 168 MHz |
| 电压采样 | ADC1 通道 1，12 位，连续转换 |
| 数据搬运 | DMA2 Stream0，半字宽，循环模式，高优先级 |
| 数字滤波 | 一维卡尔曼滤波，`Q = 0.001`、`R = 0.1` |
| 采样标定 | `V = (ADC_filtered - 2106.97) / 21.97` |
| 电压目标 | 源码默认 `15.0 V` |
| 电压环 | PI：`Kp = 0.3`、`Ki = 5.0`、`Ts = 0.001 s` |
| 抗饱和 | 仅当临时输出未越界时更新积分项 |
| PWM | TIM1 中心对齐 PWM1，CH1/CH1N 互补输出 |
| 开关频率 | 20 kHz |
| 死区 | `DeadTime = 84`，在当前时钟配置下约 500 ns |
| 占空比 | 初始 50%，软件限幅 25%—75% |
| 控制周期 | TIM7 中断 1 kHz，即 1 ms |
| 工程文件 | STM32CubeMX `.ioc` 与 Keil MDK-ARM 工程 |

## 控制系统工作原理

### 信号链

```text
Buck-Boost 输出电压
        │
        ▼
模拟分压 / 偏置 / 调理电路
        │
        ▼
PA1 · ADC1_IN1 · 12-bit continuous conversion
        │
        ▼
DMA2 Stream0 · circular · uint16_t values[1]
        │
        ▼
一维卡尔曼滤波
        │
        ▼
电压标定：(ADC_filtered - 2106.97) / 21.97
        │
        ▼
1 kHz PI 电压环 + 条件积分抗饱和
        │
        ▼
25%—75% 占空比限幅
        │
        ▼
TIM1_CH1 / TIM1_CH1N · 20 kHz complementary PWM
        │
        ▼
外部栅极驱动器与 Buck-Boost 功率级
```

### 两个实时回调

#### ADC DMA 完成回调

`HAL_ADC_ConvCpltCallback()` 执行：

1. 检查回调来源是否为 `ADC1`；
2. 读取 `values[0]`；
3. 调用卡尔曼滤波；
4. 根据标定系数更新 `voltage_actual`。

#### TIM7 周期回调

`HAL_TIM_PeriodElapsedCallback()` 每 1 ms 执行：

1. 计算 `voltage_target - voltage_actual`；
2. 运行 PI 控制器；
3. 将输出限制到 25%—75%；
4. 换算并更新 TIM1 `CCR1`；
5. CH1N 由 TIM1 硬件自动生成互补输出。

## 关键参数总览

这些值都来自当前 `main` 分支源码，不代表硬件安全额定值。

| 参数 | 宏或变量 | 当前值 |
| --- | --- | --- |
| 默认输出目标 | `voltage_target` | `15.0f` |
| 初始占空比 | `PWM_INIT_DUTY_PERCENT` | `50.0f` |
| 最小占空比 | `PWM_MIN_DUTY_PERCENT` | `25.0f` |
| 最大占空比 | `PWM_MAX_DUTY_PERCENT` | `75.0f` |
| ADC 偏置 | `ADC_VOLTAGE_OFFSET` | `2106.97f` |
| ADC 比例 | `ADC_VOLTAGE_SCALE` | `21.97f` |
| PI 比例增益 | `Kp` | `0.3f` |
| PI 积分增益 | `Ki` | `5.0f` |
| 控制周期 | `Ts` | `0.001f s` |
| 卡尔曼过程噪声 | `Q` | `0.001f` |
| 卡尔曼测量噪声 | `R` | `0.1f` |
| 卡尔曼初始协方差 | `Last_P` | `0.02f` |
| TIM1 预分频 | `PSC` | `0` |
| TIM1 自动重装 | `ARR` | `4200 - 1` |
| TIM1 模式 | Counter mode | Center Aligned 1 |
| TIM1 死区码 | `DeadTime` | `84` |
| TIM7 预分频 | `PSC` | `83` |
| TIM7 自动重装 | `ARR` | `999` |

## 时钟与实时周期计算

### 系统时钟

源码使用内部 16 MHz HSI，经 PLL 配置：

```text
PLLM = 8
PLLN = 168
PLLP = 2

SYSCLK = 16 MHz / 8 × 168 / 2 = 168 MHz
```

总线配置：

| 时钟域 | 频率 |
| --- | ---: |
| SYSCLK / HCLK | 168 MHz |
| APB1 | 42 MHz |
| APB1 Timer Clock | 84 MHz |
| APB2 | 84 MHz |
| APB2 Timer Clock | 168 MHz |

### TIM1 PWM 频率

TIM1 使用中心对齐模式，因此一个完整 PWM 周期包含向上和向下计数：

```text
fPWM = fTIM1 / [2 × (PSC + 1) × (ARR + 1)]
     = 168 MHz / [2 × 1 × 4200]
     = 20 kHz
```

### TIM7 控制频率

```text
fcontrol = fTIM7 / [(PSC + 1) × (ARR + 1)]
         = 84 MHz / [84 × 1000]
         = 1 kHz

Ts = 1 / fcontrol = 1 ms
```

代码中的 `CONTROL_PERIOD_S = 0.001f` 与 TIM7 配置一致。修改 TIM7 时必须同步修改该常量，否则积分量会按错误时间尺度累计。

### ADC 时钟

ADC1 使用 APB2 时钟除以 4：

```text
fADC = 84 MHz / 4 = 21 MHz
```

ADC 配置为 12 位、单通道、84 个采样周期、连续转换、软件启动。当前 DMA 缓冲区长度仅为 1，因此每次转换都可能触发完成中断；实际 CPU 占用和中断抖动应在目标板上测量。

## 电压采样与标定

### 当前换算公式

```c
voltage_actual = (adc_filtered - 2106.97f) / 21.97f;
```

这说明当前硬件采样链路包含约 `2106.97` 个 ADC 码的偏置。该公式很可能来自某块具体硬件的实验标定，不能直接套用到另一套分压、电流传感器或运放电路。

### 重新标定建议

1. 暂时禁用功率开关或将占空比保持在安全状态；
2. 使用经过校准的万用表测量多个输出电压点；
3. 同时在调试器中记录稳定后的 `adc_filtered`；
4. 至少采集两个点，建议覆盖预期工作范围内的 5—10 个点；
5. 拟合关系：

   ```text
   ADC = scale × Vactual + offset
   Vactual = (ADC - offset) / scale
   ```

6. 更新 `ADC_VOLTAGE_OFFSET` 和 `ADC_VOLTAGE_SCALE`；
7. 重新验证满量程、零点、线性度、温漂和噪声。

ADC 输入必须始终位于 MCU 数据手册允许范围内。即使被测输出电压很低，也要考虑开关尖峰、运放饱和、地弹和启动瞬态。

## 卡尔曼滤波

工程采用标量卡尔曼滤波：

```text
Ppredict = Plast + Q
K        = Ppredict / (Ppredict + R)
x        = x + K × (measurement - x)
Plast    = (1 - K) × Ppredict
```

当前参数：

```text
Q = 0.001
R = 0.1
```

- 增大 `Q`：滤波输出更快跟随测量，但噪声通常更明显；
- 增大 `R`：更不信任测量，输出更平滑但响应更慢；
- 改动滤波参数会改变闭环相位和瞬态，必须重新验证 PI 稳定性。

滤波器初始输出为 0。启动阶段的估计值需要一段收敛时间，而 PWM 已经以 50% 启动；这也是加入软启动和“采样有效后再使能 PWM”机制的重要原因。

## PI 电压控制器

### 控制律

当前实现以 50% 为前馈基准：

```text
error = target - feedback
P     = Kp × error
Itemp = Iprevious + Ki × Ts × error
duty  = 50% + P + I
```

最终输出：

```text
duty = clamp(duty, 25%, 75%)
```

### 条件积分抗饱和

代码先使用候选积分值计算临时输出。只有当临时输出位于 25%—75% 内时，才接受新的积分值。这样可以减轻输出饱和期间的积分累积，但不包含反算抗饱和、积分泄漏或误差死区。

### 当前参数

```text
Kp = 0.3
Ki = 5.0
Ts = 0.001 s
```

这些参数仅能说明仓库当前状态，不能证明对任意输入电压、负载、功率级或采样网络都稳定。

## PWM 与死区

### 输出引脚

| 信号 | MCU 引脚 | 外设复用 |
| --- | --- | --- |
| PWM 主输出 | `PE9` | `TIM1_CH1` |
| PWM 互补输出 | `PE8` | `TIM1_CH1N` |

CH1 与 CH1N 共用 `CCR1`。固件只需设置一次比较值，TIM1 高级定时器硬件负责生成互补波形和死区。

### 占空比换算

```c
CCR1 = (ARR + 1) × duty_percent / 100
```

`ARR + 1 = 4200`，因此：

| 占空比 | 预期 CCR1 |
| ---: | ---: |
| 25% | 1050 |
| 50% | 2100 |
| 75% | 3150 |

这些值可以通过调试器查看全局变量 `pwm_ccr` 验证。

### 死区估算

当前 `TIM1` 时钟为 168 MHz，时钟分频为 1，`DeadTime = 84` 位于 STM32F4 死区发生器的线性编码区，因此：

```text
tDTS ≈ 1 / 168 MHz ≈ 5.95 ns
tdead ≈ 84 × 5.95 ns ≈ 500 ns
```

实际栅极波形还取决于驱动器传播延迟、MOSFET 开关速度、布线与负载。必须用示波器同时观察上下管栅极/开关节点，确认不存在直通。

## 引脚与外设资源

| 资源 | 配置 | 用途 |
| --- | --- | --- |
| MCU | STM32F407ZGT6，LQFP144 | 主控制器 |
| `PA1` | `ADC1_IN1`，模拟输入 | 输出电压反馈 |
| `PE9` | `TIM1_CH1`，复用推挽 | PWM 主输出 |
| `PE8` | `TIM1_CH1N`，复用推挽 | PWM 互补输出 |
| `PA13` | `SWDIO` | 调试/烧录 |
| `PA14` | `SWCLK` | 调试/烧录 |
| ADC1 | 12 位，连续，单通道 | 电压采样 |
| DMA2 Stream0 / Channel 0 | Peripheral-to-memory，Circular | ADC 数据搬运 |
| TIM1 | Center Aligned 1，PWM1 | 互补功率驱动 |
| TIM7 | 1 kHz 更新中断 | PI 控制调度 |

当前 GPIO 初始化只启用 GPIOA 和 GPIOE 时钟，没有状态 LED、驱动使能、继电器、风扇或故障输入。

## 启动与运行流程

`main()` 按以下顺序执行：

1. `HAL_Init()`；
2. 配置 168 MHz 系统时钟；
3. 初始化 GPIO、DMA、TIM1、ADC1、TIM7；
4. 将 PWM 占空比设为 50%；
5. 启动 `TIM1_CH1`；
6. 启动 `TIM1_CH1N` 并打开主输出使能 MOE；
7. 启动 ADC DMA 循环采样；
8. 启动 TIM7 中断；
9. 进入空的无限循环。

> [!WARNING]
> 当前固件在验证反馈有效之前就以 50% 占空比启动互补 PWM。连接真实功率级前，应根据拓扑增加驱动使能、预充电、采样合理性检查和软启动状态机。

## 仓库结构

```text
DC-DC-Converter-Module/
├── README.md
├── buckboost.ioc                 # STM32CubeMX 工程配置
├── .mxproject                    # CubeMX 工程元数据
├── Core/
│   ├── Inc/                      # 应用与外设头文件
│   └── Src/
│       ├── main.c                # 滤波、标定、PI、PWM 与启动流程
│       ├── adc.c                 # ADC1 + DMA 配置
│       ├── tim.c                 # TIM1 互补 PWM、TIM7 控制周期
│       ├── dma.c                 # DMA2 中断配置
│       ├── gpio.c                # GPIO 时钟初始化
│       ├── stm32f4xx_it.c        # DMA2 Stream0、TIM7 ISR
│       └── system_stm32f4xx.c
├── Drivers/
│   ├── CMSIS/
│   └── STM32F4xx_HAL_Driver/
├── MDK-ARM/
│   ├── buckboost.uvprojx         # Keil µVision 工程
│   ├── startup_stm32f407xx.s
│   └── RTE/
└── docs/images/control-loop.svg
```

## 开发环境

工程元数据记录：

| 项目 | 版本/配置 |
| --- | --- |
| 目标器件 | STM32F407ZGTx |
| STM32Cube 固件包 | STM32Cube FW_F4 V1.28.3 |
| 目标工具链 | MDK-ARM V5.32 |
| Keil Device Family Pack | Keil.STM32F4xx_DFP.3.1.0 |
| 输出 | `buckboost.hex` |
| 编译宏 | `USE_HAL_DRIVER`、`STM32F407xx` |

建议准备：

- Keil µVision 5 / MDK-ARM；
- STM32F4 Device Family Pack；
- STM32CubeMX（需要查看或重新生成外设配置时）；
- ST-Link 调试器及驱动；
- 可限流的隔离直流电源；
- 示波器和合适的差分探头；
- 电子负载或安全的电阻负载；
- 经校准的万用表。

## 编译与烧录

### 1. 克隆仓库

```bash
git clone https://github.com/Schiffer529/DC-DC-Converter-Module.git
cd DC-DC-Converter-Module
```

### 2. 使用 Keil 打开

打开：

```text
MDK-ARM/buckboost.uvprojx
```

如果 Keil 提示缺少器件支持包，安装 `Keil.STM32F4xx_DFP` 3.1.0 或经验证兼容的版本。

### 3. 编译

在 µVision 中：

1. 选择 Target `buckboost`；
2. 执行 **Project → Rebuild all target files**；
3. 确认无编译和链接错误；
4. 工程已配置生成 HEX 文件。

### 4. 连接并烧录

1. 目标板断开功率级高压/大电流输入；
2. 仅给 MCU 和调试器提供安全逻辑电源；
3. 连接 `SWDIO`、`SWCLK`、`GND`、参考电压和可选 `NRST`；
4. 在 Keil 中选择正确的 ST-Link；
5. 先进入调试并检查时钟、ADC 原始值和 PWM 寄存器；
6. 确认 PE8/PE9 波形、极性、频率和死区正确后，再连接栅极驱动与功率级。

### 使用 CubeMX 重新生成代码

打开 [`buckboost.ioc`](buckboost.ioc) 可以查看或修改外设。重新生成前：

- 提交或备份当前版本；
- 保持自定义代码位于 `USER CODE BEGIN/END` 区域；
- 检查目标工具链设置；
- 生成后逐文件审查差异；
- 重新核对 TIM1 模式、死区、ADC DMA 和 TIM7 周期。

不要在没有差异审查的情况下用新版 CubeMX 覆盖工程。

## 调试与观测

### 建议添加到 Watch 窗口的变量

| 变量 | 含义 |
| --- | --- |
| `values[0]` | ADC1_IN1 原始 12 位采样 |
| `ADC_kalman0.out` | 滤波后的 ADC 码 |
| `ADC_kalman0.Kg` | 当前卡尔曼增益 |
| `voltage_actual` | 标定后的反馈电压 |
| `voltage_target` | 目标电压，默认 15 V |
| `PI_Voltage_loop.integral` | PI 积分状态 |
| `PI_Voltage_loop.out` | PI 输出占空比 |
| `pwm_duty_percent` | 实际写入的占空比百分比 |
| `pwm_ccr` | TIM1 CCR1 比较值 |

### 推荐的分阶段验证

1. **不开功率级**：验证系统时钟与调试连接；
2. **固定模拟输入**：给 PA1 输入安全、稳定的测试电压，验证 ADC 和标定；
3. **仅观察 PWM**：断开 MOSFET，确认 PE8/PE9 为 20 kHz 互补波形且死区存在；
4. **开环低能量测试**：使用严格限流电源、低电压和电阻负载；
5. **闭环测试**：从低目标值和保守参数开始，逐步增加工作范围；
6. **动态测试**：验证输入变化、负载阶跃、启动、关断和故障条件。

调试器暂停 CPU 时，TIM1 是否继续运行取决于调试冻结配置。不要假设按下 Pause 就会关闭功率开关。

## 标定与参数整定

### 建议顺序

1. 核对 PWM 极性和栅极驱动逻辑；
2. 核对死区；
3. 验证 ADC 原始码稳定、无超范围；
4. 完成电压标定；
5. 暂时关闭积分，只用较小 `Kp` 观察方向是否正确；
6. 确认“目标升高”会产生正确的占空比变化；
7. 逐步增加 `Kp`；
8. 从很小的 `Ki` 开始消除稳态误差；
9. 对输入范围、负载范围和温度范围重复测试；
10. 每次修改都保存波形、参数、硬件版本和测试条件。

### 必须确认控制极性

不同 Buck-Boost 拓扑中，占空比增大不一定总会让输出电压按同一方向变化。当前代码假设正误差通过正 `Kp`、`Ki` 产生正确控制方向。闭环前必须用开环实验确认该假设，否则正反馈会快速造成失控。

### 频率响应与采样同步

当前 ADC 自由运行，没有由 PWM 定时器触发，采样时刻不会固定落在开关噪声较低的位置。若波形噪声明显，可考虑：

- 使用 TIM1 TRGO/CC 事件同步 ADC；
- 在 PWM 中心或稳定窗口采样；
- 用 DMA 缓冲多个点后平均；
- 结合功率级模型设计电压环带宽；
- 在改动采样延迟后重新整定控制器。

## 常见问题

### 没有 PWM 输出

- 检查工程是否烧录成功；
- 检查 PE9 和 PE8，而不是普通 GPIO；
- 确认 `HAL_TIM_PWM_Start()` 与 `HAL_TIMEx_PWMN_Start()` 返回 `HAL_OK`；
- 确认 TIM1 主输出使能 MOE 已打开；
- 检查调试器是否冻结了 TIM1；
- 用示波器而不是万用表判断 20 kHz PWM。

### PWM 频率不是 20 kHz

- 检查系统时钟是否为 168 MHz；
- 检查 APB2 定时器时钟是否为 168 MHz；
- 检查 TIM1 是否为中心对齐模式；
- 检查 `PSC = 0`、`ARR = 4199`；
- 不要遗漏中心对齐公式中的系数 2。

### ADC 数值不变化

- 检查 PA1 是否连接到实际采样输出；
- 检查 ADC 输入是否处于允许电压范围；
- 检查 DMA2 Stream0 中断是否运行；
- 检查 `HAL_ADC_Start_DMA()` 是否成功；
- 检查模拟地、数字地和测量参考点。

### `voltage_actual` 与万用表不一致

- 当前标定系数可能只适用于原硬件；
- 检查分压器阻值与运放偏置；
- 检查 ADC 参考电压；
- 重新执行多点标定；
- 检查开关噪声是否影响采样。

### 占空比一直停在 25% 或 75%

- 控制器已经饱和；
- 检查反馈极性、标定公式和目标电压；
- 检查输入电压和负载是否允许达到目标；
- 降低能量并检查功率级是否按预期响应；
- 不要通过继续增大 PI 参数来掩盖硬件或极性错误。

### 输出振荡或啸叫

- PI 参数可能过大；
- 采样噪声、延迟或量化可能影响相位裕度；
- 功率级可能进入不同导通模式；
- 电感、电容、ESR 和负载都会改变小信号模型；
- 需要记录输出、电感电流、占空比和误差信号进行频域或阶跃分析。

## 当前限制

当前代码**没有实现**：

- 输入电压采样；
- 电感电流或输出电流采样；
- 硬件过流比较器或软件过流保护；
- 输出过压、欠压、输入欠压锁定；
- 过温保护；
- 软启动、预充电和受控关断；
- 驱动器使能或故障反馈引脚；
- TIM1 Break 紧急关断，当前 `BreakState = DISABLE`；
- PWM 与 ADC 同步采样；
- 运行时参数接口、串口遥测或显示；
- 参数保存和版本校验；
- 状态机、故障锁存与恢复策略；
- 单元测试、硬件在环测试或持续集成；
- 明确的应用层开源许可证。

另外需要注意：

- PWM 在反馈验证前以 50% 启动；
- ADC DMA 缓冲长度为 1，连续模式下中断频率可能很高；
- DMA2 Stream0 和 TIM7 都配置为最高抢占优先级 0，应验证实时性；
- `Error_Handler()` 会关闭 CPU 中断并停在死循环，但硬件 PWM 可能继续保持最后状态；
- 当前调试日志为空，现场故障难以追溯；
- 固定占空比范围并不等同于硬件安全工作区。

## 建议扩展路线

### 第一阶段：基本安全

1. 增加独立的驱动使能 GPIO，默认关闭；
2. 采样稳定并通过合理性检查后再开启 PWM；
3. 增加目标斜坡和软启动；
4. 启用 TIM1 Break 或外部硬件关断；
5. 为错误处理增加立即关闭 PWM 的安全路径；
6. 加入输出过压、输入欠压和软件超时。

### 第二阶段：电流与双环控制

1. 增加电感电流采样；
2. 建立快速电流内环和较慢电压外环；
3. 增加逐周期限流；
4. 根据 Buck/Boost 工作区设计模式切换；
5. 用功率级小信号模型确定带宽与补偿。

### 第三阶段：测量与工程化

1. 使用 PWM 事件同步 ADC；
2. 增加多点校准和温度补偿；
3. 提供 UART/CAN/USB 遥测；
4. 加入运行状态、故障码和事件记录；
5. 将参数存入 Flash，并带版本与 CRC；
6. 建立仿真、单元测试和硬件在环测试。

## 安全检查清单

在每次首次上电或硬件改版后确认：

- [ ] 已有真实原理图，并确认拓扑与控制极性；
- [ ] MOSFET 栅极由专用驱动器驱动，不由 MCU 直接驱动；
- [ ] PE8/PE9 的极性与驱动器输入逻辑一致；
- [ ] 示波器确认死区足够且没有上下管直通；
- [ ] PA1 永远不会超过 MCU 允许输入范围；
- [ ] 电压采样已经重新标定；
- [ ] 使用限流电源并从低输入电压开始；
- [ ] 使用安全、非感性或已知特性的初始负载；
- [ ] 已有硬件保险丝、过流限制和急停/断电手段；
- [ ] 探头接法不会造成地短路，必要时使用差分探头；
- [ ] 调试器暂停、复位或断开时，功率级会进入安全状态；
- [ ] PI 参数和目标电压适用于当前硬件版本；
- [ ] 已测试启动、负载阶跃、输入变化、短路和传感器异常。

## 许可证说明

当前仓库没有声明覆盖应用代码的根级许可证。第三方组件分别受其目录中的许可证约束：

- [`Drivers/CMSIS/LICENSE.txt`](Drivers/CMSIS/LICENSE.txt)
- [`Drivers/STM32F4xx_HAL_Driver/LICENSE.txt`](Drivers/STM32F4xx_HAL_Driver/LICENSE.txt)
- [`Drivers/CMSIS/Device/ST/STM32F4xx/LICENSE.txt`](Drivers/CMSIS/Device/ST/STM32F4xx/LICENSE.txt)

在复制、修改或发布 `Core/` 中的项目代码前，应由仓库所有者补充明确的项目级许可证。第三方许可证不自动为自定义应用代码授予相同许可。

---

<div align="center">

**先验证采样，再验证 PWM；先限制能量，再闭合控制环。**

该仓库适合研究与原型开发，不构成功率级额定能力或安全认证声明。

</div>
