# 平衡车 BLE 上位机（网页仪表盘 + 日志 + 半自动调参）

给平衡小车加一条 **BLE 无线通道**，在电脑网页里实时看参数、改 PID、把调试日志
**自动落盘**（不用再从 VSCode 串口窗口手动复制），并提供一个**带安全边界的半自动调参 Agent**。

> 小车侧固件：本工程 `mcpwm_bdc_speed_control_test`（ESP32-S3 + NimBLE，Nordic UART 服务）。
> 通信是 **BLE**（ESP32-S3 只有 BLE，没有经典蓝牙 SPP）。

---

## 1. 环境准备（依赖已装好，可直接跳到第 3 步）

> 这台机器没把 `pip`/`python` 放进 PATH（`python` 指向 Espressif 自带的 3.11，没有独立 pip）。
> 所以依赖已用 **IDF 自带 Python 预装在 [`host/libs/`](libs/)**（隔离，不碰 IDF 环境），
> `balance_host.py` 会自动把它加进 import 路径——**不用你再 `pip install`，直接第 3 步运行即可**。

只有在换机 / 删了 `libs/` 需要**重装依赖**时才用（注意别直接敲 `pip`，本机没有）：
```powershell
& "D:\Espressif\tools\python\v6.0.2\venv\Scripts\python.exe" -m pip install --target host\libs -r host\requirements.txt
```
（`libs/` 是本地依赖，不必提交到 git。）

Windows 蓝牙提示：首次连接前，可先在「设置 → 蓝牙和其他设备」里让电脑发现名为
**BalanceCar** 的设备（一般不用配对，NUS 无需绑定即可读写）。若连接不稳，删掉已配对
记录再让上位机自动扫描连接。

## 2. 烧录固件（小车侧）

命令行构建/烧录（见项目根 memory `idf-cli-build-env`）：

```powershell
$env:IDF_TOOLS_PATH="D:\Espressif"
$env:IDF_PYTHON_ENV_PATH="D:\Espressif\tools\python\v6.0.2\venv"
$env:IDF_PYTHON_CHECK_CONSTRAINTS="no"
. D:\esp\v6.0.2\esp-idf\export.ps1
idf.py -C <本工程目录> build            # 已启用 NimBLE + single-app-large 分区
idf.py -C <本工程目录> -p COMx flash    # 你的烧录口
```

> 首次为加蓝牙改了 `sdkconfig`（NimBLE、MTU256、分区 single-app-large）。原配置已备份为
> `sdkconfig.orig.bak`。app ≈ 0.55MB，factory 分区 1.5MB，绰绰有余。

## 3. 启动上位机

在 `host` 目录里直接用系统 `python`（就是 Espressif 自带的 3.11，够用）：
```powershell
python balance_host.py                  # 默认名 BalanceCar，端口 8080，自动开浏览器
python balance_host.py --name BalanceCar --port 8080 --no-browser
```

浏览器打开 `http://127.0.0.1:8080/`。上电小车后应看到「已连接」、实时曲线开始滚动。
（已实测：本机 `python balance_host.py` 能正常加载 aiohttp/bleak/numpy 并启动。）

---

## 4. 仪表盘用法

- **实时曲线**：pitch/err、out、v/bias 三张滚动图。
- **数值**：全部遥测量 + 当前 Kp/Kd/Ksp/Ksi。
- **PID 调参**：Kp/Kd 滑杆（松开即发送）；Ksp/Ksi/zero/dz/lim 数值框点“应用”。
  - **Ksi = Ksp/200**：一键按经验比值给 Ksi 起点（本工程串级同样适用该比值）。
  - `rst` 清速度环积分；`⟵ 载入当前值` 把当前生效值填进输入框；`zero 抓取` 把当前倾角设为机械中值。
- **急停 STOP**（右上角）：立即失能电机（软急停），对应固件 `stop`；`en 1` 或重连后恢复。
- **命令台**：可发任意命令（`show` / `help` / `drive 80` …），收发全部内容都进日志。
- **日志记录**：开始/停止/新会话。一开机就自动建会话、持续落盘。

## 5. 日志文件（解决“手动复制”痛点）

每个会话一个目录：`host/logs/<时间戳>/`
- `telemetry.csv` —— 每条遥测一行（`host_ms` + 全字段），可直接用 Excel / pandas 画图分析。
- `session.log`   —— 收发文本（命令 `tx`、回显与设备日志 `rx`、系统事件、autotune 决策）带时间戳。
- `meta.json`     —— 会话元信息。

## 6. 半自动调参 Agent（⚠ 先读安全须知）

**定位：加速手动整定 + 自动记录，不是“魔法自平衡”。**

- **离线建议**（默认，零风险）：点「离线分析」，对实时窗口（或某个 `telemetry.csv`）算指标，
  给出“下一步建议参数 + 理由”，每条旁边有「应用」按钮，由你决定是否采纳。
- **在线闭环**（需人盯着）：切「在线闭环」→「布防 Arm」→「开始」。Agent 在你设定的
  **上下限**内分阶段小步调：`Kp（找临界振荡）→ Kd（加阻尼）→ Ksp 且 Ksi=Ksp/200（消漂移）`。

**硬性安全**（务必遵守）：
- 开始在线闭环前，**把小车架空或有人扶住**；
- 每个参数有上下限 + 单步限幅；**窗口内连摔 N 次会自动急停并撤防**；
- 随时可按**急停**；每次改参都写进 `session.log`（含数值 + 理由）。
- Agent 不保证任意车都能自平衡；它替你省掉反复敲命令 + 复制日志的苦力活。

## 7. 通信协议（与固件约定）

- 遥测（TX notify，20Hz，`\n` 结尾单行 CSV）：
  `T,t_ms,pitch,err,w,out,v,bias,spdL,spdR,st,kp,kd,ksp,ksi`（`st`：0 run / 1 fallen / 2 manual / 3 estop）
- 命令（RX write，纯文本一行）：`kp/kd/ksp/ksi/zero/dz/dzl/dzr/lim/rst/drive/bal/stop/en/log/show/help`
- 服务/特征（Nordic UART，与 `ble_link.c` 一致）：
  - Service `6E400001-…`，RX(写) `6E400002-…`，TX(通知) `6E400003-…`

## 8. 自测（无需硬件）

```bash
python tests/test_logic.py              # 协议解析 + autotune 指标/建议 的单测
```

## 9. 常见问题

- **扫描不到 BalanceCar**：确认已烧新固件、小车已上电（USB 供电即可）；关掉占用蓝牙的其它 App；
  Windows 蓝牙开关重开一次。
- **连上但没曲线**：多半是没订阅到 TX 通知——断开重连一次；或看命令台是否有设备日志。
- **遥测被截断/乱码**：确认固件 `CONFIG_BT_NIMBLE_ATT_PREFERRED_MTU=256` 生效（本工程已设）。
- **端口被占**：`--port 8090` 换一个。
