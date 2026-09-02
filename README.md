# Visual-tracking-car

比赛视觉循迹小车整机工程，包含 STM32F103 电控端与 K230 视觉端。两个子项目保持独立编译、烧录和调试，通过串口交换循迹误差、圈数、环岛和运行状态。

## 仓库结构

```text
.
├── Core/                  # STM32CubeMX 生成的启动、外设和中断代码
├── Drivers/               # STM32 HAL/CMSIS 驱动
├── BSP/                   # OLED、JY62、按键等板级驱动
├── cmake/                 # STM32 电控端 CMake 配置
├── Smartcar.ioc           # STM32CubeMX 工程配置
├── vision-k230/           # K230 视觉程序及算法实验版本
├── docs/
│   └── communication_protocol.md
└── README.md
```

## 系统分工

| 子系统 | 平台 | 主要职责 |
| --- | --- | --- |
| 电控端 | STM32F103 | 电机 PWM、编码器、JY62 姿态、OLED、循迹 PID、状态显示 |
| 视觉端 | K230 | 摄像头采集、赛道/环岛/卡片识别、计算横向误差、发送状态 |
| 链路 | UART，当前代码配置为 115200 | 视觉端向电控端发送控制和状态数据；电控端回传运行数据 |

系统工作流：K230 从图像中提取赛道信息并计算偏差，STM32 接收偏差后执行底盘闭环控制；STM32 同时采集编码器和 JY62 数据，并将电控状态回传给视觉端。具体字段和待确认项见 [`docs/communication_protocol.md`](docs/communication_protocol.md)。

## STM32 电控端

### 环境

- STM32F103 系列 MCU
- STM32CubeMX / STM32 HAL
- CMake
- ARM GNU Toolchain（`arm-none-eabi-gcc`）

### 构建

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

也可以使用 STM32CubeMX 生成的工程或 VS Code CMake 工具链进行构建。若本机没有对应的 ARM GNU 工具链或预设配置不匹配，请先检查 `CMakePresets.json`、`CMakeLists.txt` 和 `Smartcar.ioc`。

### 主要入口

- `Core/Src/main.c`：初始化外设、主循环和整机状态处理
- `BSP/`：电机、OLED、JY62 等板级功能
- `Core/Src/usart.c`：USART1/2/3 配置，当前代码均为 115200、8N1

## K230 视觉端

K230 程序位于 [`vision-k230/`](vision-k230/)。其中保留了多线、三线、环岛和卡片识别等比赛调试版本；正式使用前应明确唯一入口，不要在比赛烧录时直接使用实验文件。

详细说明见 [`vision-k230/README.md`](vision-k230/README.md)。K230 运行环境、摄像头分辨率、ROI、阈值和引脚应以实际 Maix/K230 固件为准。

## 开发约定

- STM32 和 K230 分别构建，不要让 K230 Python 文件参与 STM32 CMake 编译。
- 修改视觉输出字段时，必须同步更新电控接收解析和协议文档。
- `Core/`、`Drivers/` 中的 CubeMX/HAL 生成代码不要随意手改；用户逻辑优先放在 `USER CODE` 区域或 `BSP/`。
- 调整 PWM、PID、转向正负号或 UART 接线后，先在抬轮/低速条件下验证，再进行赛道测试。
- 视觉算法实验版本统一放在 `vision-k230/`，稳定版本应另行标注并在 README 中写明。

## 当前已知问题

- 原两个仓库没有完整的统一协议文档；现有代码中的数据字段含义需要结合实车和串口抓包最终确认。
- K230 目录包含多个历史算法版本，尚未自动化选择正式入口。
- 本次整合没有删除原仓库，原仓库可作为历史参考；后续确认新仓库稳定后再考虑归档旧仓库。

## 许可证

仓库当前未提供统一许可证文件。对外发布前，请确认 STM32 HAL、CMSIS、K230/Maix 固件接口及项目自有代码的许可边界。
