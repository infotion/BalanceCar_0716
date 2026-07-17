# ESP32-S3 平衡小车控制系统

这是一个用于双轮自平衡小车的 ESP-IDF 工程，目标芯片为 **ESP32-S3**。它已经从原始的 MCPWM 直流电机例程扩展为完整的平衡车控制系统：使用 MPU6050、双路编码器和 TB6612FNG 实现 200 Hz 串级控制，并提供 UART / BLE 在线调参、网页仪表盘、日志与可选的摄像头黑线循迹。

## 功能

- 200 Hz 控制循环：MPU6050 互补滤波、直立 PD 内环、编码器速度 PI 外环和差速转向。
- TB6612FNG 双电机控制：25 kHz MCPWM、方向控制、STBY 总使能、限幅和死区补偿。
- ESP-IDF PCNT 双路正交编码器解码，用于速度反馈。
- 倾倒保护、I2C 读取失败停机、串口 / BLE 软急停和手动驱动模式。
- NimBLE Nordic UART Service（NUS）：命令下发与 20 Hz CSV 遥测。
- `host/` Python 上位机：BLE 连接、网页仪表盘、会话日志和半自动调参建议。
- 可选第二路 I2C 摄像头循迹：读取黑线偏差并接管转向设定。

## 硬件连接

引脚定义位于 `main/motor.h`、`main/encoder.h`、`main/mpu6050.h` 和 `main/camera.h`；接线变化时请同步修改对应定义。

| 模块 | ESP32-S3 GPIO | 说明 |
| --- | --- | --- |
| TB6612 PWMA / AIN1 / AIN2 | 10 / 11 / 12 | 左电机 A 通道 |
| TB6612 PWMB / BIN1 / BIN2 | 13 / 14 / 15 | 右电机 B 通道 |
| TB6612 STBY | 16 | 高电平使能 |
| 左编码器 A / B | 4 / 5 | 正交编码输入 |
| 右编码器 A / B | 6 / 7 | 正交编码输入 |
| MPU6050 SDA / SCL | 8 / 9 | I2C0；AD0 接地时地址 `0x68` |
| 可选循迹摄像头 SDA / SCL | 17 / 18 | I2C1，100 kHz，地址 `0x52` |

ESP32-S3、TB6612、编码器、MPU6050 和摄像头必须**共地**。电机须使用足够稳压的独立电源，不能由开发板 USB 5 V 直接承担电机电流。摄像头 I2C 信号必须为 3.3 V 电平。

## 工程结构

```text
main/
  mcpwm_bdc_control_example_main.c  应用入口与 200 Hz 控制任务
  motor.* / encoder.*                电机与正交编码器驱动
  mpu6050.* / balance.*              姿态估计与串级平衡控制
  cmd_core.* / console_tune.*        UART、BLE 共用的在线命令
  telemetry.* / ble_link.*           CSV 遥测与 NimBLE NUS 服务
  camera.*                           可选 I2C 摄像头循迹
host/
  balance_host.py                    BLE 网页仪表盘入口
  protocol.py / logger.py            协议解析与会话日志
  autotune.py                        半自动调参建议
  tests/test_logic.py                无硬件主机逻辑测试
```

## 构建、烧录与监视

需要 ESP-IDF **5.0 或更高版本**。首次配置或切换目标时：

```powershell
idf.py set-target esp32s3
idf.py build
idf.py -p COMx flash monitor
```

将 `COMx` 改为实际端口，使用 `Ctrl-]` 退出串口监视器。

`sdkconfig.defaults` 已配置 NimBLE、256 字节首选 ATT MTU 和 large single-app 分区。若需要重新应用这些默认项，请备份并删除本地生成的 `sdkconfig` 后执行 `idf.py reconfigure`。

## 首次上电与调试安全

MPU6050 初始化会进行约 1 秒的静止陀螺校准；校准完成后控制环会立即开始驱动电机。首次调试务必架空或扶稳小车，并在校准期间保持传感器静止。

建议的调试顺序：

1. 架空小车，用 `drive <值>` 检查两轮方向和死区，使用 `bal` 恢复平衡环。
2. 推动车轮，检查串口 `spdL` / `spdR`；确保前进时合成速度为正，必要时修改 `ENC_L_SIGN` / `ENC_R_SIGN`。
3. 小车竖直静止时执行 `zero`，记录机械中值。
4. 先整定直立内环 `kp`、`kd`，再逐步整定速度环 `ksp`、`ksi`。
5. 任何时候执行 `stop` 软急停；执行 `en 1` 才会恢复电机使能。

默认参数仅适合作为当前车辆的起点；电机、供电、重心或传感器安装改变后都应重新整定。

## 在线调参命令

UART0 启动后会显示 `car>` 提示符。BLE 同样支持以下一行文本命令；输入 `help` 可查看完整列表。

| 命令 | 用途 |
| --- | --- |
| `show` | 显示当前参数和状态 |
| `kp <值>` / `kd <值>` | 直立 PD 内环参数 |
| `ksp <值>` / `ksi <值>` | 速度 PI 外环参数 |
| `spd <值>` | 目标巡航速度，`0` 为驻停 |
| `zero [值]` | 不带参数时抓取当前倾角为机械中值 |
| `turn <值>`、`yawp <值>`、`yawd <值>` | 手动转向和偏航阻尼 |
| `dz <值>`、`dzl <值>`、`dzr <值>` | 电机死区补偿 |
| `lim <值>` | 电机输出限幅 |
| `drive <值>` / `bal` | 手动双轮驱动 / 恢复平衡环 |
| `stop` / `en 0|1` | 软急停 / 禁用或恢复电机 |
| `log 0|1` | 关闭或开启周期遥测打印 |

## BLE 与网页上位机

固件广播名为 `BalanceCar`，使用 Nordic UART Service：

- Service：`6E400001-B5A3-F393-E0A9-E50E24DCCA9E`
- RX（上位机写命令）：`6E400002-B5A3-F393-E0A9-E50E24DCCA9E`
- TX（小车 notify 遥测和命令回显）：`6E400003-B5A3-F393-E0A9-E50E24DCCA9E`

TX 每 50 ms 发送一行遥测：

```text
T,t_ms,pitch,err,w,out,v,bias,spdL,spdR,st,kp,kd,ksp,ksi
```

`st` 的含义为 `0=run`、`1=fallen`、`2=manual`、`3=estop`。

上位机需要 Python 3.9+ 以及 `host/requirements.txt` 中的依赖。在 `host` 目录执行：

```powershell
python -m pip install -r requirements.txt
python balance_host.py
```

默认会打开 `http://127.0.0.1:8080/` 并自动扫描 `BalanceCar`。若依赖已安装在 `host/libs/`，程序会自动使用它；仪表盘和日志细节见 [host/README.md](host/README.md)。

## 可选摄像头循迹

摄像头必须烧录能从 I2C 地址 `0x52` 输出循迹数据的固件，普通图传固件不适用。固件以 50 Hz 读取 `deviation` 和 `slope`；循迹默认关闭，不影响平衡控制。

请在架空或低速条件下依次验证：

```text
cam          # 读取一帧循迹数据
camlog 1     # 周期输出偏差，确认方向
line 1       # 开启偏差到转向设定的控制
linp <值>    # 转向方向相反时设为负
lind <值>    # 可选：斜率前馈
```

连续 I2C 读取失败时，循迹控制会将转向设定回零；平衡、速度和手动转向仍可使用。

## 验证

固件改动后执行：

```powershell
idf.py build
```

主机协议与调参逻辑可不连接硬件直接测试：

```powershell
cd host
python -m unittest tests.test_logic -v
```

## 故障排查

- **MPU6050 初始化失败**：检查 SDA=8、SCL=9、共地、3.3 V 供电和 AD0 地址；校准时保持静止。
- **小车越扶越倒**：确认两轮物理前进方向，再检查 `BALANCE_MOTOR_L_DIR` / `BALANCE_MOTOR_R_DIR` 的整体极性。
- **速度环方向反了或抵消**：检查前进时 `spdL` / `spdR` 符号，并调整 `ENC_L_SIGN`、`ENC_R_SIGN`。
- **BLE 连上却没有曲线**：确认上位机订阅 TX notify、未执行 `log 0`，并检查 NimBLE 配置是否生效。
- **循迹无数据**：检查摄像头 5 V / GND、SDA=17、SCL=18 及其循迹 I2C 固件。
