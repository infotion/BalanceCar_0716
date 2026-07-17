"""
平衡车 BLE 上位机 —— 协议解析/构造

与固件约定（telemetry.c / cmd_core.c）：
  · 遥测行（TX notify，20Hz）：
      T,t_ms,pitch,err,w,out,v,bias,spdL,spdR,st,kp,kd,ksp,ksi
    st: 0=run 1=fallen(已跌倒停机) 2=manual 3=estop(急停失能)
  · 命令（RX write，纯文本一行）：
      kp 42 / kd 1.2 / ksp 0.03 / ksi 0.00015 / zero [值] / dz 60 /
      lim 800 / rst / drive 80 / bal / stop / en 0|1 / log 0|1 / show / help

字段顺序集中在本文件，改协议只改这里，firmware 侧同步即可。
"""
from __future__ import annotations
from dataclasses import dataclass, fields

# CSV 里 "T," 之后的字段顺序（务必与 telemetry.c 一致）
TELE_FIELDS = [
    "t_ms", "pitch", "err", "w", "out", "v", "bias",
    "spd_l", "spd_r", "st", "kp", "kd", "ksp", "ksi",
]

ST_NAMES = {0: "run", 1: "fallen", 2: "manual", 3: "estop"}


@dataclass
class Telemetry:
    t_ms: int      # 小车侧时间戳(ms)
    pitch: float   # 倾角(°)
    err: float     # 倾角偏差 = pitch - angle_zero
    w: float       # 倾角速度(°/s)
    out: int       # 直立环输出
    v: float       # 合成速度(脉冲/周期)
    bias: float    # 速度环目标角度偏置(°)
    spd_l: int     # 左编码器增量
    spd_r: int     # 右编码器增量
    st: int        # 状态码
    kp: float
    kd: float
    ksp: float
    ksi: float

    @property
    def st_name(self) -> str:
        return ST_NAMES.get(self.st, f"?{self.st}")

    def as_dict(self) -> dict:
        d = {f.name: getattr(self, f.name) for f in fields(self)}
        d["st_name"] = self.st_name
        return d


# 各字段的解析类型（int 的字段用 int，其余 float）
_INT_FIELDS = {"t_ms", "out", "spd_l", "spd_r", "st"}


def parse_telemetry(line: str):
    """把一行 'T,...' 解析成 Telemetry；非遥测行/格式错误返回 None。"""
    line = line.strip()
    if not line.startswith("T,"):
        return None
    parts = line.split(",")
    # "T" + 14 个字段 = 15 段
    if len(parts) != len(TELE_FIELDS) + 1:
        return None
    vals = parts[1:]
    try:
        kwargs = {}
        for name, raw in zip(TELE_FIELDS, vals):
            kwargs[name] = int(raw) if name in _INT_FIELDS else float(raw)
        return Telemetry(**kwargs)
    except (ValueError, IndexError):
        return None


def build_command(param: str, value=None) -> str:
    """构造一行命令文本（不含换行，发送时由 ble_link 补 '\\n'）。"""
    if value is None:
        return str(param).strip()
    return f"{param} {value}"
