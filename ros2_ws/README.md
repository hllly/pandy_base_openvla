# OpenVLA + OXE (v3) — with robot limits merged

- 默认由 launch 文件自动加载包内 `config/policy.yaml`（已包含 `robot:` 参数段）。
- 如需覆写：可再通过 `--params-file /path/to/your.yaml` 追加加载。

快速启动：
```bash
cd ros2_ws && colcon build --symlink-install
source install/setup.bash
ros2 launch openvla_ros2 openvla_policy.launch.py
```
