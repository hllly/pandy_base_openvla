from dataclasses import dataclass
import base64, cv2

# 动作描述：以笛卡尔位姿增量与夹爪开合为核心字段
@dataclass
class Action:
    dx: float; dy: float; dz: float
    droll: float; dpitch: float; dyaw: float
    grip: float

# 数值限幅工具：确保值落在可控范围内
def clip(v, lo, hi): return float(max(lo, min(hi, v)))

# 将图像编码为 PNG 并转换 Base64，方便日志或远程传输
def encode_png(img):
    ok, buf = cv2.imencode('.png', img)
    if not ok: raise RuntimeError('PNG encode failed')
    return base64.b64encode(buf.tobytes()).decode('ascii')
