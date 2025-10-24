#!/usr/bin/env python3
import cv2, json, time, os, base64, argparse
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge

# 记录节点：实时采集图像与语言提示，输出 OXE 数据集格式

class Recorder(Node):
    def __init__(self, out_dir, fps=5):
        super().__init__('oxe_recorder')
        self.out_dir = out_dir; os.makedirs(out_dir, exist_ok=True)
        self.bridge = CvBridge(); self.rgb = None; self.inst = "把黑色杯子放进透明盒子"
        self.create_subscription(Image, '/camera/color/image_raw', self.on_rgb, 10)
        self.create_subscription(String, '/openvla/instruction', self.on_inst, 10)
        self.timer = self.create_timer(1.0/max(1,fps), self.tick)
        self.episode = []
    def on_rgb(self, msg): self.rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
    # 更新当前自然语言指令，若上位机有新的文本提示
    def on_inst(self, msg): self.inst = msg.data
    def tick(self):
        # 定时采样：缓存当前图像，进行 PNG 编码再转 Base64
        if self.rgb is None: return
        ok, buf = cv2.imencode('.png', self.rgb)
        if not ok: return
        frame_b64 = base64.b64encode(buf.tobytes()).decode('ascii')
        self.episode.append({"ts": time.time(), "instruction": self.inst, "obs": {"rgb_png_b64": frame_b64}, "action": None})
    def save_episode(self):
        # 写入一条完整轨迹，文件名按时间戳区分
        ts = time.strftime("%Y%m%d-%H%M%S"); out = os.path.join(self.out_dir, f"episode-{ts}.json")
        json.dump({"steps": self.episode}, open(out,'w',encoding='utf-8'))
        print("saved", out)

def main():
    # CLI 入口：解析参数、运行 ROS 循环并在退出时落盘
    ap = argparse.ArgumentParser(); ap.add_argument('--out', required=True); ap.add_argument('--fps', type=int, default=5)
    args = ap.parse_args()
    rclpy.init(); rec = Recorder(args.out, fps=args.fps)
    try: rclpy.spin(rec)
    except KeyboardInterrupt: pass
    rec.save_episode(); rec.destroy_node(); rclpy.shutdown()

if __name__ == '__main__': main()
