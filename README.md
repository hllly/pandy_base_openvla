# OpenVLA × Open‑X Embodiment（OXE）家用多任务流水线 — 落地手册（v3）

> 本包把 **OpenVLA** 集成到 **ROS 2 实机**，并用 **Open‑X Embodiment（OXE）** 数据做 **训练/微调**，最后构建 **评测与反馈** 闭环。
>
> 适配：Ubuntu 22.04 + ROS 2 Humble，CUDA 12.x，Python 3.10，NVIDIA A100/H100 或等效。

---

## 0）准备

- 本包：`openvla_oxe_3mo_kit_v3`（含：ROS2 节点、参数、安全/限幅、CANopen 占位对接、机器人参数 `robot:` 已并入 `config/policy.yaml`）。  
- 推硬件：6 轴臂 + RGB‑D（目前用的 RealSense D405）。

目录结构（关键项）：
```
openvla_kit_v3/
├─ ros2_ws/
│  └─ src/openvla_ros2/
│     ├─ openvla_ros2/{vla_policy_node.py, skill_executor.py, utils.py, launch/...}
│     └─ config/{policy.yaml, robot_limits.yaml, canopen_mapping.yaml}
├─ scripts/
│  ├─ record_to_oxe.py         # 轻量采集（伪 RLDS，图像+指令）
│  ├─ oxe_convert.py           # 伪 RLDS 转目录清单（示例，占位）
│  ├─ train_openvla_oxe.sh     # LoRA 微调（参考官方脚本参数）
│  ├─ finetune_openvla_lora.sh # 全量/多卡训练（示例）
│  └─ evaluate_policy.py       # 评测日志骨架
└─ data/templates/
   ├─ eval_tasks.yaml          # 任务清单+成功判据示例
   └─ instruction_set.yaml     # 指令样本
```

---

## 1）安装依赖（一次性）

```bash
# 系统与 ROS 依赖（示例；按需增减）
sudo apt update
sudo apt install -y python3-venv python3-pip git build-essential \
    ros-humble-desktop ros-humble-rmw-fastrtps-cpp \
    ros-humble-cv-bridge ros-humble-image-transport \
    ros-humble-message-filters ros-humble-control-msgs \
    ros-humble-trajectory-msgs

# Python 虚拟环境
python3 -m venv ~/vla-venv
source ~/vla-venv/bin/activate
pip install --upgrade pip

# 深度学习依赖（根据 CUDA/mps 版本选择对应的 PyTorch 索引）
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu121
pip install transformers accelerate datasets peft einops opencv-python
```

安装 OpenVLA（官方仓库）并带训练脚本：
```bash
git clone https://github.com/OPENVLA/openvla.git ~/openvla
cd ~/openvla
pip install -e ".[train]"
```

---

## 2）编译本包（ROS 2 集成）

```bash
cd /path/to/openvla_oxe_3mo_kit_v3/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

检查/调整 `ros2_ws/src/openvla_ros2/config/policy.yaml`：
- `executor.backend`：`twist_delta`（末端增量位姿） / `follow_joint_trajectory` / `canopen_frame`
- `camera.*`：与相机话题一致
- `robot:`：已默认填入 **TCP、关节限位、工作空间/禁入区、安全阈值**（先保守用，后续替换为实参）

---

## 3）首次联调（不训练，先跑推理闭环）

启动节点：
```bash
source /path/to/openvla_oxe_3mo_kit_v3/ros2_ws/install/setup.bash
ros2 launch openvla_ros2 openvla_policy.launch.py
```

下发中文指令（另开终端）：
```bash
source /path/to/openvla_oxe_3mo_kit_v3/ros2_ws/install/setup.bash
ros2 topic pub /openvla/instruction std_msgs/String 'data: "把黑色杯子放进透明盒子"'
```

**期待现象（验证点）**
- 终端打印：`vla_policy_node ready (backend=...)`
- 末端以**小步/限幅**方式运动（受 `limits.max_xyz_step_m / max_rpy_step_deg` 约束）
- 控制话题与底层控制器匹配（否则修改 `executor.*` 的话题名/Action 名）

**安全测试**
```bash
# 暂停/恢复
ros2 topic pub /safety/pause  std_msgs/Bool 'data: true'
ros2 topic pub /safety/resume std_msgs/Bool 'data: true'
# 若配置了力/力矩或碰撞话题，超限会发布 /safety/status='paused:*' 并执行上抬撤退
```

---

## 4）数据准备：OXE 子集 + 你的“同域增量”

下载/准备 OXE（示例使用 BridgeData V2）：
```bash
export DATA_ROOT=/data/robotics    # 数据盘
mkdir -p $DATA_ROOT
# 按官方指引下载到: $DATA_ROOT/bridge_orig
```

采集家里的小样本（视觉+指令，伪 RLDS，先快跑）：
```bash
source /path/to/openvla_oxe_3mo_kit_v3/ros2_ws/install/setup.bash
python3 /path/to/openvla_oxe_3mo_kit_v3/scripts/record_to_oxe.py --out ~/robot_episodes --fps 5
# Ctrl+C 结束后自动保存
python3 /path/to/openvla_oxe_3mo_kit_v3/scripts/oxe_convert.py --in_dir ~/robot_episodes --out_dir ~/robot_episodes_converted
```
验证：`~/robot_episodes_converted/episode-*/manifest.json` 存在，帧 PNG 可读。  
> 正式训练建议使用 OXE 的 RLDS/TFRecord 工具把这些同域数据写成**标准 RLDS**。

---

## 5）训练 / 微调

> 建议先 **LoRA 微调**（省算力），再视情况全量训练。以下命令基于 OpenVLA 官方 `vla-scripts`。

### 5.1 LoRA 微调（起步）
```bash
cd ~/openvla
export DATA_ROOT=/data/robotics      # 包含 bridge_orig
export RUN_ROOT=/data/runs
export HF_MODEL=openvla/openvla-7b

# 也可直接运行本包脚本（内部就是调用官方脚本参数模板）
bash /path/to/openvla_oxe_3mo_kit_v3/scripts/train_openvla_oxe.sh
```
产物：LoRA 适配器与日志（在 `$RUN_ROOT`）。按官方指引**合并导出**为标准 HF 模型目录（例如：`/data/runs/openvla_finetune/adapter_merged`）。

### 5.2 全量微调（可选，需要 >=8×A100/H100）
```bash
bash /path/to/openvla_oxe_3mo_kit_v3/scripts/finetune_openvla_lora.sh
```

**常见问题**
- 找不到数据：检查 `--dataset_name` 与 `--data_root_dir`
- 显存不足：减小 `--batch_size`、增大 `--grad_accumulation_steps`、降低 LoRA rank
- 合并导出：务必得到完整 HF 结构（`config.json`、`model.safetensors`、`preprocessor_config.json`…）

---

## 6）上线你的微调权重（ROS 2 推理）

修改 `policy.yaml`：
```yaml
inference:
  model_id: /data/runs/openvla_finetune/adapter_merged   # 你的导出目录或私有 Hub ID
  device: cuda
  precision: bf16
```
重启：
```bash
source /path/to/openvla_oxe_3mo_kit_v3/ros2_ws/install/setup.bash
ros2 launch openvla_ros2 openvla_policy.launch.py
```
验证：在家庭场景下，成功率/稳定性优于未微调版本。若无差异，检查日志确认是否加载了新路径。

---

## 7）评测与反馈闭环

### 7.1 任务清单与打分
- 编辑 `data/templates/eval_tasks.yaml`，按厨房 10–20 个任务，写清**成功判据**。  
- 运行评测骨架（生成日志文件，便于接入自动计分器）：
```bash
python3 /path/to/openvla_oxe_3mo_kit_v3/scripts/evaluate_policy.py \
  --tasks_yaml /path/to/openvla_oxe_3mo_kit_v3/data/templates/eval_tasks.yaml \
  --log_dir ~/work/eval_logs
```
- 建议记录：`success(0/1)、重试次数、用时、人干预率、是否发生溢液/跌落/碰撞`。

### 7.2 安全回归（每次上新前）
固定回归 4 类：**边界**（靠近 AABB 软区）、**易碎**（杯/碗）、**透明反光**（透明盒/亮面）、**人宠干扰**（keepout）。  
设置阈值：如 `成功率≥X%`、`人干预率≤Y%`、`无严重负例`。

### 7.3 失败采样 → 增量再训
对失败案例做小样本对齐采集，标注失败类型（抓空/滑落/遮挡/透明误识别/溢液风险…），逐步加入 50–200 段，滚动做一次 LoRA 短训。

### 7.4 参数层调优
- 动作尺度：`inference.delta_scale_xyz / delta_scale_rpy_deg`
- 每周期限幅：`limits.max_xyz_step_m / max_rpy_step_deg`
- 安全阈值与区域：`safety.*`、`robot.workspace.*`
> 做 A/B，对比“成功率/时长/安全触发次数”，寻优。

---

## 8）后端对接说明

- **twist_delta**：改 `cmd_topic / gripper_topic` 为实机的接口。底层负责将**末端增量位姿**转为关节命令。  
- **follow_joint_trajectory**：改 `action_name / joint_names`，并在 `FollowJTBackend` 接入 **IK/雅可比**（把笛卡尔增量 → 关节微步）。  
- **canopen_frame**：在 `CANOpenFrameBackend` 中把帧打包函数改为实机 **PDO/SDO** 定义；`config/canopen_mapping.yaml` 填好 node_id 与命令码。

---

## 9）验收清单

- [ ] 关节名/限位与控制器一致（`robot.joint.limits`）  
- [ ] 工作空间 AABB / keepouts 与实测相符，软区减速有效  
- [ ] E‑Stop 与安全通道可用  
- [ ] `/safety/status` 能收到 `paused:*`，撤退动作生效  
- [ ] 10–20 个家务任务达到目标阈值  
- [ ] 训练/评测日志、权重、配置归档可回滚

---

## FAQ

- **推理卡顿**：把 `control_rate_hz` 降到 3–5 Hz；使用 BF16；可在上层做帧去重或 KV 缓存思路。  
- **抓空/滑落**：收集失败样本再训；增大 `robot.workspace.approach_z_clearance_m`；启用/提高触觉或过载中断灵敏度。  
- **透明/反光误识别**：针对透明/反光材质采“多光照/多角度”的小样本，LoRA 里适当 oversample。  
- **动作过猛**：调小 `delta_scale_xyz/rpy_deg` 与 `limits.*`；底层加入速度/加速度/加加速度限幅。

---

### 附：典型环境变量
```bash
export DATA_ROOT=/data/robotics
export RUN_ROOT=/data/runs
export HF_MODEL=openvla/openvla-7b
```