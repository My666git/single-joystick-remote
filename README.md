# 单摇杆遥控器（Single Joystick Remote）

基于 **STM32F103C8T6 + E290-400R20D LoRa 模块**的单摇杆无线遥控器，用于 AGV / 履带车等移动机器人的人工遥控，附带一个 PySide6 写的摇杆标定上位机。

- 摇杆量 10 Hz 上报（RS485 → LoRa → AGV），带应答判定与失联提示
- 摇杆标定参数存内部 Flash，掉电保持，支持恢复出厂
- 电量按 18650 电压曲线估算，剩余 ≤ 30% 时 LED1 以 1 Hz 闪烁提醒充电
- 6 位拨码作为遥控器 ID，同时自动同步到 LoRa 模块地址
- 固件为裸机 + 主循环轮询，无 RTOS；接收用 DMA + 空闲中断，解析在主循环

> 通信协议完整定义见 [`Doc/通信协议_单摇杆遥控器_V1.1.md`](Doc/通信协议_单摇杆遥控器_V1.1.md)，本文只做索引和上手说明。

## 目录结构

```
Doc/    通信协议 V1.1、E290-400R20D 用户手册
HW/     原理图（PDF）
SW/
  remote/                   STM32F103C8T6 固件
    Core/                   CubeMX 生成：时钟、ADC、DMA、USART、GPIO、启动文件
    Command/                协议层：组帧/解析/100ms 节拍/应答判定/配置模式
    Protocol/               标定参数：默认值、Flash 存取、raw → -1000~+1000 映射
    Hardware/               驱动：led / key / adc_sample / lora / flash
    Tools/                  去极值平均滤波、MODBUS CRC16
    MDK-ARM/                Keil MDK 工程（remote.uvprojx）
    .cproject               STM32CubeIDE 工程
    remote.ioc              CubeMX 配置（重新生成 Drivers 用）
HMI/     joystick_calibrate.py  标定上位机（PySide6 + pyserial）
```

## 硬件连接

### MCU 引脚

| 功能 | 引脚 | 说明 |
|---|---|---|
| 摇杆 X | PA1 | ADC1_IN1，12 位 |
| 摇杆 Y | PA2 | ADC1_IN2 |
| 电池电压 | PA3 | ADC1_IN3，R23=10K / R24=15K 分压，实际电压 = ADC × 25/15 |
| USART1 TX / RX | PA9 / PA10 | 115200-8N1 → 板载 TTL↔RS485 自动收发模块 → E290 |
| 摇杆按键 | PA4 | 内部上拉，低有效 |
| SW1 ~ SW4 | PA5 / PA6 / PA7 / PA11 | 低有效 |
| 拨码 TW1 ~ TW6 | PB3 / PB4 / PB5 / PB6 / PB7 / PB8 | 6 位，组成地址（TW7=PB9 后续从 PCB 去掉） |
| LED1 | PB12 | 运行 / 电量 / 配置模式 |
| LED2 | PB13 | AGV 工作模式 |
| LED3 | PB14 | 通信状态 |
| LED4 ~ LED6 | PB15 / PC13 / PC14 | 预留 |

LED 均为低电平点亮。ADC 三通道由 DMA1_Channel1 循环搬运，摇杆量与电池电压各做 10 点去极值平均滤波（去掉最大最小后取 8 点平均）。

### LoRa 链路

```
遥控器 USART1 ─► RS485 自动收发模块 ─► E290-400R20D ─┐
                                                      ├─ 空口（定点传输，信道 2）
AGV 侧 E290-400R20D ─► AGV 控制器 ────────────────────┘
```

模块参数（**必须对齐，否则不通**）：

| 参数 | 值 |
|---|---|
| 空速 | 19.2 kbps（2.4 kbps 做不了"100 ms 周期 + 一问一答"） |
| 串口（传输模式） | 115200-8N1（模块默认常见 9600，需先用配置工具改） |
| 串口（配置模式） | 固定 9600-8N1，固件切换时会跟着改波特率 |
| 分包长度 | ≥ 40 字节 |
| 传输模式 | **定点传输**，帧前加 3 字节（目标地址高 + 目标地址低 + 目标信道） |
| 信道 | 2（`LORA_TARGET_CHANNEL`） |

注意地址语义：固件把**拨码值同时用作遥控器 ID、模块自身地址、定点头目标地址**。定点传输下接收方只认地址匹配的包，所以 AGV 侧模块的地址必须配成与这台遥控器相同的值 —— 换句话说这个地址实际是"配对号"，一对一使用。

## 指示灯

| LED | 状态 | 含义 |
|---|---|---|
| LED1 | 常亮 | 供电正常，待机/运行 |
| LED1 | **1 Hz 闪烁** | **电池剩余电量 ≤ 30%，请充电** |
| LED1 | 100 ms 快闪 | 处于配置（标定）模式，此时停止发控制帧 |
| LED2 | 常亮 | AGV 处于手动模式（来自 0x81 应答） |
| LED2 | 熄灭 | AGV 自动 / 定距 / 未知，或已失联 |
| LED3 | 500 ms 闪烁 | 通信正常（收到过本机地址的合法帧） |
| LED3 | 熄灭 | 通信异常或从未收到过帧 |

LED1 的优先级是 **配置模式 > 低电 > 常亮**；三种状态由 `main.c` 的 `App_UpdateLeds()` 统一维护，只在状态变化时下发一次动作。

## 电量估算

`adc_sample.c` 里有一张单节 18650（3.7 V 标称 / 4.2 V 满充 / 3.0 V 放空）的开路电压—SOC 表，相邻点线性插值：

| 电压 (mV) | 4200 | 4100 | 4060 | 3980 | 3920 | 3870 | 3820 | 3790 | **3750** | 3680 | 3550 | 3400 | 3000 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 电量 (%) | 100 | 95 | 90 | 80 | 70 | 60 | 50 | 40 | **30** | 20 | 10 | 5 | 0 |

判定逻辑：`≤ 30%` 触发低电，`≥ 35%` 才解除（5% 回差），两个方向都要连续 500 ms 才生效，避免 LED 在临界点反复闪。三个阈值宏在 `Hardware/adc_sample.h`：

```c
#define VBAT_SOC_LOW_PCT       30U
#define VBAT_SOC_RECOVER_PCT   35U
#define VBAT_LOW_DEBOUNCE_CNT  50U
```

想改成"20% 再提醒"就把前两个宏改成 20 / 25。若换上的是磷酸铁锂（3.2 V）或别的电芯，`s_socTable` 也要一起改。

## 编译

⚠️ **仓库里没有 `SW/remote/Drivers`**（`.gitignore` 排除了 HAL 库）。clone 下来不能直接编译，需要先补驱动，二选一：

**方式 A：CubeMX 重新生成（推荐）**

1. 用 STM32CubeMX 打开 `SW/remote/remote.ioc`；
2. `Project Manager → Toolchain = STM32CubeIDE`（或 MDK-ARM V5），Target 选 `STM32F103C8Tx`；
3. 点 `GENERATE CODE`，会生成 `Drivers/`（CMSIS + STM32F1xx_HAL_Driver）；
4. 生成时如果弹"文件已存在，是否覆盖用户代码"，选 **Keep User Code** 即可，业务代码都在 `USER CODE` 区内。

**方式 B：手动补驱动**

把 ST 官方仓库的驱动放进 `SW/remote/Drivers/`：

```
Drivers/CMSIS/Include/                               ← STM32CubeF1/Drivers/CMSIS/Include
Drivers/CMSIS/Device/ST/STM32F1xx/{Include,Source}   ← cmsis_device_f1
Drivers/STM32F1xx_HAL_Driver/{Inc,Src}               ← stm32f1xx_hal_driver
```

**编译宏**：`USE_HAL_DRIVER`、`STM32F103xB`；**头文件路径**：`Core/Inc`、`Command`、`Hardware`、`Protocol`、`Tools`、`Drivers/CMSIS/Device/ST/STM32F1xx/Include`、`Drivers/CMSIS/Include`、`Drivers/STM32F1xx_HAL_Driver/Inc`、`Drivers/STM32F1xx_HAL_Driver/Inc/Legacy`。

然后再用 IDE 打开：

- **STM32CubeIDE**：`File → Open Projects from File System`，选 `SW/remote`，Build 即可；
- **Keil MDK**：打开 `SW/remote/MDK-ARM/remote.uvprojx`，需要装好 `Keil.STM32F1xx_DFP` 器件包。

一次完整编译约占 **Flash 24 KB / 64 KB**，注意**最后一页 `0x0800FC00`（1 KB）是标定参数区，链接脚本里 FLASH 长度必须避开它**，否则写标定会擦掉代码。当前 `STM32F103C8TX_FLASH.ld` 按 64 KB 配置，程序还离得很远；以后代码涨到 63 KB 附近就必须改。

命令行验证（可选，需要 `arm-none-eabi-gcc`）：

```bash
arm-none-eabi-gcc -mcpu=cortex-m3 -mthumb -DUSE_HAL_DRIVER -DSTM32F103xB \
  -O2 -Wall -I Core/Inc -I Command -I Hardware -I Protocol -I Tools \
  -I Drivers/CMSIS/Device/ST/STM32F1xx/Include -I Drivers/CMSIS/Include \
  -I Drivers/STM32F1xx_HAL_Driver/Inc -I Drivers/STM32F1xx_HAL_Driver/Inc/Legacy \
  Core/Src/*.c Hardware/*.c Command/*.c Protocol/*.c Tools/*.c \
  Drivers/STM32F1xx_HAL_Driver/Src/*.c \
  -T STM32F103C8TX_FLASH.ld --specs=nano.specs --specs=nosys.specs \
  -Wl,--gc-sections -o app.elf
```

（`Drivers/.../Src/*_template.c` 这几个模板文件不能一起编，会和 `Core/Src/stm32f1xx_hal_msp.c`、`stm32f1xx_hal_timebase_tim.c` 重复定义。）

## 烧录

- **ST-LINK**：SWD 四线（3V3 / SWDIO / SWCLK / GND），CubeIDE 直接 `Run`；
- **串口 ISP**：BOOT0 拉高上电，用 FlyMcu / STM32CubeProgrammer 经 USART1（PA9/PA10）下载，注意此时链路要绕过 LoRa 模块或把模块断开；
- 首次上电固件会等 200 ms 让 LoRa 模块自检，再走一次 AT 配置同步地址，**约 0.6~1.5 s 后才开始发控制帧**。AGV 侧如果同时上电并按 500 ms 判失联，会先报一次"遥控失联"，属正常现象。

## 通信协议速查

帧格式：`A5 5A | 地址 | LEN | 功能码 | SEQ | 数据域 | CRCu16(低字节先发)`，整帧长度 = LEN + 6，CRC 为 MODBUS CRC16。

| 功能码 | 方向 | 长度 | 含义 |
|---|---|---|---|
| 0x01 | 上行 | 15 B | 控制帧：X/Y（±1000）+ 按键 + 电池 mV |
| 0x81 | 下行 | 10 B | 控制应答：状态 + AGV 工作模式 |
| 0x02 | 上行 | 20 B | 配置上报：原始/滤波 ADC + 电量 + 按键 + 拨码 |
| 0x10 / 0x11 | 下行 | 9 / 8 B | 进入 / 退出配置模式 |
| 0x20 | 下行 | 21 B | 写标定参数（写 Flash） |
| 0x21 | 下行 | 8 B | 恢复出厂设置 |
| 0x30 | 下行 | 8 B | 读标定参数（应答 0xB0，23 B） |

应答码 = 请求码 | 0x80。控制帧不重传，靠 AGV 侧 500 ms 失联超时保证安全。

## 标定

```bash
cd HMI
pip install -r requirements.txt      # PySide6 + pyserial
python joystick_calibrate.py
```

流程：

1. 选串口连上遥控器（有线接 USART1，或经过 LoRa）；
2. 点"进入配置模式"（发 0x10），确认 LED1 变快闪、界面开始收到 0x02 帧；
3. 摇杆静置 2 s 取 mid，四个方向各推到底 1 s 取 min/max（工具支持自动采集 10 s + 手动补点）；
4. 校验 `min+50 < mid < max-50`，点"写入标定"（发 0x20，存 Flash）；
5. 可用"读标定"（0x30）核对，"恢复出厂"（0x21）回默认值（0 / 2048 / 4095，死区 3%）；
6. 点"退出配置模式"（0x11），LED1 回到常亮。

> 配置模式下遥控器停发控制帧，AGV 会判失联停车 —— 标定时设备必须静止，这是期望行为。工具每 30 s 自动补一帧 0x10 保活，防止固件 60 s 超时自动退出。

## 常见问题

| 现象 | 原因 / 处理 |
|---|---|
| 编译报找不到 `stm32f1xx_hal.h` | 缺 `Drivers/`，按上面"编译"补驱动或 CubeMX 生成 |
| LED3 一直不闪 | 没收到过本机地址的合法帧：查空速/信道/波特率是否一致、AGV 侧模块地址是否等于遥控器拨码值 |
| LED3 闪一下就灭 | 收到过帧但控制帧连续 5 次没应答（约 500 ms），多半是 AGV 侧没回 0x81 或 SEQ 没回填 |
| 上电就报"遥控失联" | LoRa 模块上电自检 + AT 同步地址占 0.6~1.5 s，AGV 侧上电延时使能失联判定即可 |
| 拨码改了通信就断 | 拨码即地址，改动会触发模块 AT 改址，无线停发 0.4~0.6 s，之后按新地址通信（AGV 侧也要相应改） |
| 串口助手看到帧前面多 3 字节 | 定点传输的定点头（目标地址高/低 + 信道），解析时按 `A5 5A` 同步即可 |
| 想打印调试信息 | `Command/command.h` 里 `DEBUG_PRINT_EN` 改 1；**但串口是二进制协议，打印会和帧混线，联调时必须关掉** |
| 标定写完重启又变回默认 | Flash 最后一页被其他数据占用，检查链接脚本 FLASH 长度是否避开 `0x0800FC00` |

## 待办 / 可以继续做的

- [ ] 按键事件帧（0x03）：现在只能上报"是否按下"，表达不了单击/双击/长按
- [ ] 无上位机时用组合键（如 SW1+SW2 长按 3 s）触发恢复出厂
- [ ] 多台遥控器控制同一台 AGV 的仲裁策略（协议层已带地址，LoRa 定点层需换广播或改地址规划）
- [ ] 上位机显示 AGV 工作模式与链路质量（应答率/丢帧统计）

## 许可

个人项目，未声明开源许可。
