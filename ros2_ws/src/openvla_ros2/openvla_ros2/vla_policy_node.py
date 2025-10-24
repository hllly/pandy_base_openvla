# ROS 2 推理节点：封装 OpenVLA 推理与执行流水线
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Image, CameraInfo
from message_filters import ApproximateTimeSynchronizer, Subscriber
from cv_bridge import CvBridge
import numpy as np, torch
from .utils import Action
from .skill_executor import SkillExecutor

class OpenVLAWrapper:
    # 封装 OpenVLA 模型的加载与单次推理
    def __init__(self, model_id: str, device: str='cuda', precision: str='bf16'):
        self.model_id, self.device, self.precision = model_id, device, precision
        self.processor = None; self.model = None
    def load(self):
        # 懒加载处理器与模型，避免重复初始化
        if self.model is not None: return
        from transformers import AutoProcessor, AutoModelForVision2Seq
        torch_dtype = torch.bfloat16 if self.precision=='bf16' else torch.float16
        self.processor = AutoProcessor.from_pretrained(self.model_id, trust_remote_code=True)
        self.model = AutoModelForVision2Seq.from_pretrained(self.model_id, torch_dtype=torch_dtype, trust_remote_code=True).to(self.device).eval()
    @torch.inference_mode()
    def act(self, rgb: np.ndarray, instruction: str)->Action:
        self.load()
        inputs = self.processor(images=rgb, text=instruction, return_tensors='pt').to(self.model.device)
        out = self.model.generate(**inputs, max_new_tokens=8)
        if hasattr(self.processor,'decode_action'):
            a = self.processor.decode_action(out)
            return Action(a['dx'], a['dy'], a['dz'], a['droll_deg'], a['dpitch_deg'], a['dyaw_deg'], a['grip'])
        return Action(0,0,0,0,0,0,0)

class VLAPolicyNode(Node):
    # 集成订阅、推理、执行的 ROS 2 节点主体
    def __init__(self):
        super().__init__('vla_policy_node')
        def gp(name, default): self.declare_parameter(name, default); return self.get_parameter(name).value
        rgb_topic   = gp('camera.rgb_topic', '/camera/color/image_raw')
        depth_topic = gp('camera.depth_topic', '/camera/aligned_depth_to_color/image_raw')
        info_topic  = gp('camera.camera_info_topic', '/camera/color/camera_info')
        qs = int(gp('camera.queue_size', 3))
        self.model_id = gp('inference.model_id','openvla/openvla-7b')
        self.device   = gp('inference.device','cuda')
        self.prec     = gp('inference.precision','bf16')
        self.scale_xyz= float(gp('inference.delta_scale_xyz',0.02))
        self.scale_rpy= float(gp('inference.delta_scale_rpy_deg',5.0))
        rate_hz       = float(gp('inference.control_rate_hz',5.0))
        self.instruction = gp('language.default','把黑色杯子放进透明盒子')
        self.bridge = CvBridge()
        self.create_subscription(String, '/openvla/instruction', self._on_instr, 10)
        params = {
            'executor.backend': gp('executor.backend','twist_delta'),
            'executor.twist_delta.cmd_topic': gp('executor.twist_delta.cmd_topic','/soarm/ee_delta_cmd'),
            'executor.twist_delta.gripper_topic': gp('executor.twist_delta.gripper_topic','/soarm/gripper_cmd'),
            'executor.follow_joint_trajectory.action_name': gp('executor.follow_joint_trajectory.action_name','/jt_controller/follow_joint_trajectory'),
            'executor.follow_joint_trajectory.joint_names': gp('executor.follow_joint_trajectory.joint_names',['J1','J2','J3','J4','J5','J6']),
            'executor.follow_joint_trajectory.max_joint_step_rad': gp('executor.follow_joint_trajectory.max_joint_step_rad',0.03),
            'executor.follow_joint_trajectory.gripper_topic': gp('executor.follow_joint_trajectory.gripper_topic','/soarm/gripper_cmd'),
            'executor.canopen_frame.topic': gp('executor.canopen_frame.topic','/canopen/master/send_frame'),
            'executor.canopen_frame.mapping_yaml': gp('executor.canopen_frame.mapping_yaml','/opt/ros/params/canopen_mapping.yaml'),
            'limits.max_xyz_step_m': gp('limits.max_xyz_step_m',0.01),
            'limits.max_rpy_step_deg': gp('limits.max_rpy_step_deg',3.0),
            'safety.pause_topic': gp('safety.pause_topic','/safety/pause'),
            'safety.resume_topic': gp('safety.resume_topic','/safety/resume'),
            'safety.status_topic': gp('safety.status_topic','/safety/status'),
            'safety.ft_topic': gp('safety.ft_topic',''),
            'safety.force_limit_n': gp('safety.force_limit_n',35.0),
            'safety.torque_limit_nm': gp('safety.torque_limit_nm',3.0),
            'safety.collision_topic': gp('safety.collision_topic',''),
            'safety.retreat': gp('safety.retreat', {'dz':0.05,'duration':1.0}),
        }
        self.exec = SkillExecutor(rate_hz=rate_hz, params=params)
        self.sub_rgb = Subscriber(self, Image, rgb_topic)
        self.sub_dep = Subscriber(self, Image, depth_topic)
        self.sub_info = Subscriber(self, CameraInfo, info_topic)
        self.sync = ApproximateTimeSynchronizer([self.sub_rgb, self.sub_dep, self.sub_info], queue_size=qs, slop=0.05)
        self.sync.registerCallback(self._on_triplet)
        self.vla = OpenVLAWrapper(self.model_id, self.device, self.prec)
        self.get_logger().info(f'vla_policy_node ready (backend={params["executor.backend"]})')

    def _on_instr(self, msg: String):
        # 语言指令更新入口，兼容来自上层的动态提示词
        if msg.data: self.instruction = msg.data.strip()
    def _on_triplet(self, rgb_msg: Image, depth_msg: Image, info_msg: CameraInfo):
        # 同步回调：图像进入模型，动作结果传给执行器
        rgb = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='bgr8')
        act = self.vla.act(rgb, self.instruction)
        act.dx *= self.scale_xyz; act.dy *= self.scale_xyz; act.dz *= self.scale_xyz
        act.droll *= self.scale_rpy; act.dpitch *= self.scale_rpy; act.dyaw *= self.scale_rpy
        self.exec.execute(act)

def main():
    # 入口：初始化节点并进入 ROS 事件循环
    rclpy.init(); node = VLAPolicyNode(); rclpy.spin(node); node.destroy_node(); rclpy.shutdown()
