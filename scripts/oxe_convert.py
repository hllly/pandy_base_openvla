#!/usr/bin/env python3
import argparse, json, os, glob, base64, io
from PIL import Image

# 将录制的 episode-*.json 转换为图像帧目录与清单

def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--in_dir', required=True); ap.add_argument('--out_dir', required=True)
    args = ap.parse_args(); os.makedirs(args.out_dir, exist_ok=True)
    for ep_path in glob.glob(os.path.join(args.in_dir, 'episode-*.json')):
        ep = json.load(open(ep_path, 'r', encoding='utf-8'))
        ep_id = os.path.splitext(os.path.basename(ep_path))[0]
        frames_dir = os.path.join(args.out_dir, ep_id); os.makedirs(frames_dir, exist_ok=True)
        manifest = []
        for i, step in enumerate(ep['steps']):
            # 解码每帧 PNG，并写入按序号命名的图像
            png = base64.b64decode(step['obs']['rgb_png_b64'])
            Image.open(io.BytesIO(png)).save(os.path.join(frames_dir, f'{i:06d}.png'))
            manifest.append({"i": i, "instruction": step['instruction']})
        json.dump({"episode_id": ep_id, "frames_dir": frames_dir, "manifest": manifest}, open(os.path.join(frames_dir,'manifest.json'),'w',encoding='utf-8'))
        print("converted", ep_path, "->", frames_dir)
    print("\nTODO: Replace with RLDS TFRecord writer per OXE tools.")
if __name__ == '__main__': main()
