# ESP32_Fulx_FOC

Dengfoc-V4（ESP32-WROOM-32-N8，ESP-IDF `v6.1.1`）双电机同步无感 FOC 双闭环控制系统，附带离线 Web 上位机与闭环正弦扫频伯德图分析工具。

## 核心特性
- **双核实时架构**：`Core 0` 负责应用有限状态机（FSM）、串口命令解析、Vbus 监控与伯德图后处理；`Core 1` 运行 `16 kHz` 中心对齐 PWM + 零浮点 IRAM TEZ ISR 奇偶交错采样（`8 kHz/路`）与 `1 kHz` 速度环。
- **分层规范**：`main.c` 仅保留双核循环与 `app_main`；`main/hal/` 仅包含硬件外设/寄存器操作；`main/app/` 为应用与 FSM；宏定义统一放入 `.h` 头文件。
- **控制算法**：
  - 电流环：`Id/Iq` PI + 交叉解耦前馈 + d 轴优先限幅 + 死区补偿 + 轻度 SVPWM 过调制（`0.605×Vbus`）。
  - 观测器：Ortega 非线性磁链观测器 + 归一化叉积 PLL，使用真实限幅后 `0.5·(V(k-2)+V(k-1))` 电压对齐与原始电流无滞后反馈，支持热态 `Rs` 自适应。
  - 速度环：**2-DOF PI**（`β=0.65`, `Kp=0.00038`, `Ki=0.00220`）+ 过零快切正反转（`±30` 至 `±1000 RPM`）+ 混合 `I/F ↔ S曲线 ↔ Ortega` 平滑切换。
  - 保护逻辑：`Vbus 9–15 V` 窗口校验、ISR `<0.5 µs` 整型硬件级快保护 + `1.50 A × 3 拍` 过流封波、`SL_SPD` 与 `IF_RUN` 双重堵转/失步监测（`IF_RUN` 硬限幅 `±320 RPM`，`450 ms` 重捕 / `0.9 s` 双停锁存）。
- **闭环正弦扫频伯德图**：内置 IRAM 单频正交累加 DFT，支持 `bode cur <0|1>`（`10–1000 Hz`）与 `bode spd <0|1>`（`0.5–34 Hz`），上位机支持闭环 `T(jω)` 与开环 `L(jω)=T/(1-T)` 一键切换并自动计算 `ωc`、`BW` 与相位裕度 `PM`。

## 硬件映射与实测 2208 参数
- **M0**：PWM `GPIO32/33/25`（MCPWM0），采样 `ADC1_CH3 (GPIO39)` / `ADC1_CH0 (GPIO36)`
- **M1**：PWM `GPIO26/27/14`（MCPWM1），采样 `ADC1_CH7 (GPIO35)` / `ADC1_CH6 (GPIO34)`
- **共用**：`M_EN = GPIO12`，`VIN_MEA = GPIO13 (ADC2_CH4, 8.5×)`，灵敏度 `500 mV/A`
- **实测参数**：`Rs = 8.300 Ω`、`Ls = 1.310 mH`、`ψf = 6.780 mWb`、`Vdt = 0.040 V`、`PP = 7`

## 目录结构
- `foc_project/` — ESP-IDF `v6.1.1` 双电机 FOC 固件工程
  - `main/hal/` — `hal_uart_console` / `hal_board_gpio` / `hal_adc_sense` / `hal_mcpwm_motor`
  - `main/app/` — `app_foc_config.h` / `app_flux_observer` / `app_bode_sweep` / `app_foc_controller` / `app_serial_cmd` / `app_system_fsm`
- `host_ui/` — 离线 Python + HTML5 上位机（双击 `启动上位机.bat` 或运行 `python foc_host_server.py`，访问 `http://127.0.0.1:8765/`）
- `dengfoc_v4_2208_foc.md` — 硬件与参数辨识参考文档

## 常用串口指令（115200 8N1）
| 指令 | 说明 |
| :--- | :--- |
| `start [0\|1\|all]` | 方案 A 起动（默认 `300 RPM`） |
| `s <0\|1\|all> <rpm>` | 独立/同步调速（`±30` 至 `±1000 RPM`） |
| `stop [0\|1\|all]` | 停机（双停自动拉低 `M_EN=0`） |
| `p [on\|off]` | 开关 `2 Hz` 遥测打印 |
| `status` | 查询状态、母线电压与耗时统计 |
| `bode cur <0\|1>` / `bode spd <0\|1>` | 电流环 / 速度环闭环正弦扫频测伯德图 |
| `bode stop` | 中止当前扫频并安全停机 |
| `reset` | 清除故障锁存并回到待机 |

## M0 真机实测伯德图基准
- **电流环**：开环穿越 `ωc ≈ 253.6 Hz`、相位裕度 `PM ≈ 70.4°`；闭环 `-3 dB` 带宽 `≈ 397.6 Hz`、谐振峰 `0.00 dB`
- **速度环**：闭环 `-3 dB` 带宽 `≈ 19.05 Hz`、谐振峰 `+1.24 dB`（2-DOF `β=0.65`）
