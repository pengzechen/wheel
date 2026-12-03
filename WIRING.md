# WBR Control 接线文档

本文件记录这台轮式双足机器人（WBR）的实机接线、实测标定值，以及调试过程中确认过的坑。
引脚定义代码位置：`ESP32/WBR_Control/Params.h`、`IMU.h`、`HRController.h`。

- 主控：**4D Systems GEN4-ESP32-S3 (ESP32-S3-R8N16)**，PlatformIO board = `4d_systems_esp32s3_gen4_r8n16`
- 固件分支：`back`

---

## 1. 总览：四条独立总线

| 总线 | 对象 | 引脚 | 速率 | 代码 |
|---|---|---|---|---|
| I2C0 `Wire` | LU9685 舵机驱动板 | GPIO8 / GPIO9 | 100 kHz | `HRController.h` |
| I2C1 `Wire1` | MPU6050 | GPIO10 / GPIO11 | 400 kHz | `IMU.h` |
| UART1 | 左轮电机（ID 1） | RX GPIO18 / TX GPIO17 | 115200 8N1 | `MGServo` → `ServoLW` |
| UART2 | 右轮电机（ID 2） | RX GPIO16 / TX GPIO15 | 115200 8N1 | `MGServo` → `ServoRW` |
| UART0 | 调试串口 | TX GPIO43 / RX GPIO44 | 115200 8N1 | `Serial0` |

两条 I2C 刻意分开：舵机板和 IMU 不共享总线，互不影响。

---

## 2. 引脚总表

| ESP32-S3 引脚 | 用途 | 备注 |
|---|---|---|
| GPIO8 | LU9685 SDA | I2C0 |
| GPIO9 | LU9685 SCL | I2C0 |
| GPIO10 | MPU6050 SDA | I2C1 |
| GPIO11 | MPU6050 SCL | I2C1 |
| GPIO17 | 左轮电机 TX | UART1 → 电机 RX |
| GPIO18 | 左轮电机 RX | UART1 ← 电机 TX |
| GPIO15 | 右轮电机 TX | UART2 → 电机 RX（**占用 SBUS 引脚**） |
| GPIO16 | 右轮电机 RX | UART2 ← 电机 TX |
| GPIO43 | 调试串口 TX | UART0 → CH343 |
| GPIO44 | 调试串口 RX | UART0 ← CH343 |
| GPIO1 | RS485_DE_RE | 仅非自动方向收发器才用，当前不驱动 |

---

## 3. MPU6050

| MPU6050 | ESP32-S3 | 说明 |
|---|---|---|
| VCC | 3V3 | GY-521 板载 LDO，**不要接 5V** |
| GND | GND | |
| SDA | GPIO10 | I2C1（`Wire1`），400 kHz |
| SCL | GPIO11 | |
| AD0 | GND | 地址 = **0x68**（接 3V3 则 0x69） |
| INT / XDA / XCL | 不接 | 用轮询方式读数据 |

- 安装方向：车立正时 **Z 轴竖直向下**（加速度计 Z 读 −1g）
- 代码里 `IMU.h` 做了 180° 绕 X 轴翻转：`robot +Y = sensor −Y`、`robot +Z = sensor −Z`
- 实测零偏（已写入 `IMU.h`）：

```
X = -0.142  Y = -2.255  Z = -12.318  deg/s
```

---

## 4. 髋关节舵机（LU9685-20CU）

| LU9685 | ESP32-S3 / 电源 | 说明 |
|---|---|---|
| SDA | GPIO8 | I2C0，100 kHz |
| SCL | GPIO9 | |
| VCC | **5V（逻辑电源）** | 只给驱动板逻辑供电 |
| GND | GND | 必须和 ESP32、舵机电源共地 |
| V+ | **5–6V（舵机功率电源）** | **和 VCC 是分开的**，这路没电舵机绝对不动 |
| CH1 | 左髋舵机 | `LH_SERVO_CHANNEL = 1` |
| CH2 | 右髋舵机 | `RH_SERVO_CHANNEL = 2` |

- I2C 地址：**0x00**
- 舵机行程（实测，从车尾往车头看）：

| 通道 | 最低点 | 中位 | 最高点 |
|---|---|---|---|
| CH1 左 | 55° | **90°** | 105° |
| CH2 右 | 120° | **85°** | 70° |

- 代码里已经用 `constrain()` 做软件限位，超出范围不会下发

---

## 5. 轮电机（TTL UART 直连，不是 RS485）

| 信号 | 左轮（ID 1） | 右轮（ID 2） |
|---|---|---|
| ESP32 TX → 电机 RX | GPIO17 | GPIO15 |
| ESP32 RX ← 电机 TX | GPIO18 | GPIO16 |
| GND | 共地 | 共地 |
| 波特率 | 115200 8N1 | 115200 8N1 |

- **TX/RX 必须交叉**：ESP32 的 TX 进电机 RX，电机的 TX 进 ESP32 RX
- 这是**普通 TTL UART**，没有 A/B 差分线，也没有 DE/RE 方向控制脚
- 电机 ID：**1 = 左、2 = 右**，与舵机通道一致
- 方向约定（来自 EKF 观测模型）：**前进 = 左轮正、右轮负**
- 协议帧：`3E <cmd> <id> <len> <chk> [data] [chk]`，校验 = 逐字节求和取低 8 位

| 命令 | 功能 | 数据 |
|---|---|---|
| `0xA1` | 力矩 | int16 小端 |
| `0xA2` | 速度 | int32 小端，单位 0.01 deg/s |
| `0x9C` | 读状态 | 无 |

应答固定 13 字节：`3E <cmd> <id> 07 <chk> 温度 iq(2) 转速(2) 编码器(2) <chk>`

---

## 6. 两个 USB 口（调试时最容易搞混的地方）

| 口 | USB ID | 设备节点 | 承载 |
|---|---|---|---|
| **原生 USB** | `303a:1001` Espressif USB JTAG/serial debug unit | `/dev/ttyACM*` | ROM 引导日志 + `Serial`（HWCDC） |
| **CH343** | `1a86:55d3` QinHeng USB Single Serial | `/dev/ttyACM*` | ROM 引导日志 + `Serial0`（UART0，GPIO43/44） |

- 固件的**控制台（命令输入）在 `Serial0`**，也就是 **CH343 那个口**
- 原生 USB 上的 `Serial` 是 HWCDC。这块板子 `ARDUINO_USB_MODE=1`，Arduino 核心**不会自动调用 `Serial.begin()`**，所以原版固件在原生 USB 上"完全没输出"是正常的
- 两个口的 `/dev/ttyACM*` 编号会随插拔变化，建议用稳定路径：

```bash
ls -l /dev/serial/by-id/
# usb-Espressif_USB_JTAG_serial_debug_unit_...  -> 原生 USB
# usb-1a86_USB_Single_Serial_...                -> CH343
```

- 打开 CH343 端口时 DTR/RTS 会拉复位（接了 EN），所以**串口一打开板子就重启**，要等约 10 秒（WiFi 连接超时）再发命令

---

## 7. 供电

- 舵机驱动板：逻辑 5V（VCC）和舵机功率（V+）**两路独立**
- 轮电机：独立电机电源（按电机额定电压）
- 所有地必须连在一起：ESP32 GND ↔ LU9685 GND ↔ 舵机电源 GND ↔ 电机电源 GND
- 逻辑有电但 V+ / 电机电源没电时，I2C 和 UART 都能正常通信，但**执行器不动**——这是最容易误判成"代码问题"的情况

---

## 8. 实测标定值汇总

| 项目 | 数值 | 位置 |
|---|---|---|
| 舵机中位 | 左 90° / 右 85° | `HRController.h` |
| 舵机限位 | 左 55–105° / 右 70–120° | `HRController.h` |
| 水平姿态对应高度 | **h = 0.0866 m** | `WBR_Control.ino:81` |
| IMU 陀螺零偏 | X=−0.142, Y=−2.255, Z=−12.318 °/s | `IMU.h` |
| 平衡点 trim | +2.45°（运行时设置，断电丢失） | 运行时变量 |
| 电机波特率 | 115200 | `Params.h` |

`h` 与舵机角度的对应关系（逆运动学，`phi = 0`）：

| `h` (m) | 左 CH1 | 右 CH2 | 说明 |
|---|---|---|---|
| 0.070 | 77 | 98 | 模型最低点 |
| 0.080 | 96 | 91 | |
| **0.0866** | **90** | **85** | **水平/初始姿态** |
| 0.100 | 110 | 76 | |
| 0.112 | 105 | 70 | 顶到软件上限 |
| ≥0.112 | 105 | 70 | 饱和，不再变化 |

**注意**：`h` 超过 0.112 m 后舵机就不再变化（已在限位），所以 `HEIGHT_MAX = 0.20` 实际不可用；固件默认已改成 0.0866。

---

## 9. 故障对照表（都是实际踩过的）

| 现象 | 原因 | 处理 |
|---|---|---|
| 舵机 I2C 写入失败 / `NACK` | LU9685 没电，或 SDA/SCL 松、接反 | 量 VCC 5V；确认 GPIO8=SDA、GPIO9=SCL |
| I2C 能 ACK 但舵机不动 | 舵机 **V+** 没电（和逻辑电源分开） | 量 V+ 端子电压 |
| 电机 `response timeout`，收到 0 字节 | TX/RX 没交叉，或没共地，或电机没上电 | 交叉接线 + 共地 + 量电机电源 |
| 电机只回显自己发的 5 字节 | 回环短接（TX/RX 被短在一起）或半双工单线 | 拔掉电机线再测，若仍有回环说明是短接 |
| 主程序在原生 USB 上完全没输出 | 核心不会自动 `Serial.begin()`（`ARDUINO_USB_MODE=1`） | 用 CH343 看 `Serial0`，或手动加 `Serial.begin()` |
| `run` 后舵机剧烈乱动 | `h_d` 默认 0.20 → 舵机被推到机械极限 | 先 `h 0.0866`（现已改为默认值） |
| 静止时 `theta_dot` 恒定 ±3 °/s | `gyro_bias` 与实物不匹配 | 重新标定并更新 `IMU.h` |
| 能站住但缓慢前后漂 | 参考角偏移 / 速度回路刚度不足 | 校准 `trim`，再调 `vgain` |
| 网页上看不到新功能 | 浏览器缓存了旧 HTML | 已加 `Cache-Control: no-store` |

---

## 10. 固件对应关系

| 宏 / 文件 | 含义 |
|---|---|
| `Params.h: LU9685_SDA_PIN / SCL_PIN` | 舵机板 I2C 引脚（8 / 9） |
| `Params.h: LU9685_ADDRESS` | 舵机板地址（0x00） |
| `Params.h: LH/RH_SERVO_CHANNEL` | 左/右髋舵机通道（1 / 2） |
| `Params.h: SDA_PIN / SCL_PIN` | MPU6050 I2C 引脚（10 / 11） |
| `Params.h: MOTOR1_* / MOTOR2_*` | 左/右电机串口引脚 |
| `Params.h: MOTOR_BAUDRATE` | 电机波特率（115200，注意 `RS485_BAUDRATE` 这个宏没被使用） |
| `Params.h: USE_SBUS_RECEIVER` | 当前为 0，因为 GPIO15 被右电机占用 |
| `HRController.h` | 舵机角度换算、限位、通道写入 |
| `IMU.h` | MPU6050 读取、零偏/灵敏度修正、轴向翻转 |
| `WBR_Control.ino: h_d` | 上电默认站立高度（0.0866 m） |
