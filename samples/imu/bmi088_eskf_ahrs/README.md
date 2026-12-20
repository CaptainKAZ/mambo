# BMI088 1250 Hz High-Dynamic ESKF AHRS (SPI1 + RTT 3D Attitude)

面向大疆 RoboMaster 开发板 C 型（`robomaster_board_c`, STM32F407IGH6）的高动态竞赛机器人 BMI088 电源树自检 + **1250 Hz 6 维误差状态卡尔曼滤波（ESKF）** 姿态融合示例。

## 硬件与电源树说明（`robomaster_board_c`）

- 电源树：`24V -> 5V (DCDC) -> 3.3V (LDO)`；STM32F407 主控与 BMI088（`VDD` / `VDDIO`）均直挂 `3.3V` 域，关闭 `PF6` 加热丝 PWM 时纯 3.3V 供电（~50–80 mA）即可正常运行。
- SPI 总线：`&spi1`（`SCK=PB3`, `MISO=PB4`, `MOSI=PA7`，运行期直驱 `5.25 MHz` 突发读取）
- 加速度计片选：`PA4`（`bmi08x_accel@0`，期望 `CHIP_ID=0x1E`，配置 `±24g / 1600 Hz`）
- 陀螺仪片选：`PB0`（`bmi08x_gyro@1`，期望 `CHIP_ID=0x0F`，配置 `±2000 °/s / 2000 Hz ODR / 230 Hz BW`）

## 算法亮点

- **1250 Hz 实时闭环**：`k_timer` (`800 μs`, 8 ticks @ 10 kHz) 驱动 `K_PRIO_COOP(2)` 最高优先级线程，168 MHz 硬件周期计数器计算精确 `dt`。
- **双子样圆锥误差补偿**：$\Delta\phi = \omega_k \Delta t + \frac{1}{12}(\omega_{k-1} \times \omega_k)\Delta t^2$。
- **双自适应噪声 + 卡方 $\chi^2$ 机动门控**：线加速度偏离 `1g` 或角速度剧烈变化时膨胀 $R_{\text{eff}}$ 并冻结陀螺零偏更新；超硬门限时跳过量测注入。
- **切空间协方差重置**：误差注入后执行 $P_{\theta\theta} \leftarrow G P_{\theta\theta} G^T$（$G = I_3 - \frac{1}{2}[\delta\theta]_\times$）。

## RTT FireWater 遥测通道（`_SEGGER_RTT` Up 0，~104 Hz）

启动首行输出 `# [BMI088] ACC_ID=0x.. GYRO_ID=0x.. HEALTH=. PWR_CSR=0x.. RCC_CSR=0x..`；
随后每 12 拍输出 10 通道 CSV：
`qw, qx, qy, qz, roll_deg, pitch_deg, yaw_deg, temp_c, acc_norm_g, loop_hz`

## Agent/MCP 实测记录

- 通过 `@mambo/cli mcp` 27 工具全链路实测（编辑 → 诊断 → 构建 → 查 ELF 符号 → 真机 ST-Link 原子烧录 → SWD 读 SRAM → RTT → Pre-commit → 自动提 PR）。
