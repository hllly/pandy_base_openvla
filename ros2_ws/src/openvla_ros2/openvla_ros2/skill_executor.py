# 技能执行器：桥接策略输出与不同底层执行后端
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Bool, String, UInt8MultiArray
from geometry_msgs.msg import Twist, WrenchStamped
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from .utils import Action, clip
import numpy as np, struct, yaml

class BaseBackend:
    # 定义执行后端的基础接口
    def send(self, act: Action): raise NotImplementedError()
    def retreat(self, dz: float, duration: float): pass

class TwistDeltaBackend(BaseBackend):
    def __init__(self, node: Node, cmd_topic: str, grip_topic: str):
        self._node = node
        self.cmd_pub = node.create_publisher(Twist, cmd_topic, 10)
        self.grip_pub = node.create_publisher(Float32, grip_topic, 10)
    def send(self, act: Action):
        t = Twist()
        t.linear.x, t.linear.y, t.linear.z = float(act.dx), float(act.dy), float(act.dz)
        t.angular.x = float(np.deg2rad(act.droll)); t.angular.y = float(np.deg2rad(act.dpitch)); t.angular.z = float(np.deg2rad(act.dyaw))
        self.cmd_pub.publish(t)
        g = Float32(); g.data = clip(act.grip, -1.0, 1.0); self.grip_pub.publish(g)
    def retreat(self, dz: float, duration: float):
        # 简单的后撤策略：沿 Z 轴正向缓慢退出
        t = Twist(); t.linear.z = float(abs(dz)); self.cmd_pub.publish(t)

class FollowJTBackend(BaseBackend):
    def __init__(self, node: Node, action_name: str, joint_names, max_step_rad: float, grip_topic: str):
        self._node = node
        self.client = ActionClient(node, FollowJointTrajectory, action_name)
        self.joint_names = list(joint_names); self.max_step = float(max_step_rad)
        self.grip_pub = node.create_publisher(Float32, grip_topic, 10)
    def send(self, act: Action):
        traj = JointTrajectory(); traj.joint_names = self.joint_names
        pt = JointTrajectoryPoint(); pt.positions = [0.0]*len(self.joint_names); pt.time_from_start.sec = 0; pt.time_from_start.nanosec = 500_000_000
        traj.points = [pt]
        goal = FollowJointTrajectory.Goal(trajectory=traj)
        if not self.client.wait_for_server(timeout_sec=0.2):
            self._node.get_logger().warn('FollowJointTrajectory server not ready'); return
        self.client.send_goal_async(goal)
        g = Float32(); g.data = clip(act.grip, -1.0, 1.0); self.grip_pub.publish(g)

class CANOpenFrameBackend(BaseBackend):
    def __init__(self, node: Node, topic: str, mapping_yaml_path: str):
        self._node = node; self.pub = node.create_publisher(UInt8MultiArray, topic, 10)
        try:
            with open(mapping_yaml_path, 'r', encoding='utf-8') as f: self.map = yaml.safe_load(f)
        except Exception as e:
            node.get_logger().error(f'CANopen mapping load failed: {e}'); self.map = {}
    def _pack(self, node_id:int, cmd:int, p:int)->UInt8MultiArray:
        # 将指令编码为 CANopen SDO 帧，沿用 0x600+node 的 COB-ID
        cob_id = 0x600 + int(node_id)
        data = [cmd & 0xFF] + list((p & 0xFFFF).to_bytes(2,'little')) + [0]*5
        arr = UInt8MultiArray(); arr.data = [(cob_id>>8)&0xFF, cob_id&0xFF, 8] + data; return arr
    def send(self, act: Action):
        scale_lin, scale_ang = 10000.0, 100.0
        deltas = [int(np.clip(round(x), -32768, 32767)) for x in [
            act.dx*scale_lin, act.dy*scale_lin, act.dz*scale_lin, act.droll*scale_ang, act.dpitch*scale_ang, act.dyaw*scale_ang]]
        cmd_ee = int(self.map.get('cmd_id',{}).get('ee_delta',0x30)); cmd_gr = int(self.map.get('cmd_id',{}).get('gripper',0x31))
        for i, jn in enumerate(['J1','J2','J3','J4','J5','J6']):
            nid = int(self.map.get('nodes',{}).get(jn,{}).get('node_id', i+1)); self.pub.publish(self._pack(nid, cmd_ee, deltas[i]))
        nid_gr = int(self.map.get('nodes',{}).get('GRIP',{}).get('node_id', 7))
        self.pub.publish(self._pack(nid_gr, cmd_gr, int(np.clip(round(act.grip*10000), -32768, 32767))))

class SkillExecutor(Node):
    def __init__(self, name='skill_executor', rate_hz=5, params=None):
        super().__init__(name)
        self.rate_hz = rate_hz; self.params = params or {}
        self.max_xyz = float(self.params.get('limits.max_xyz_step_m', 0.01))
        self.max_rpy = float(self.params.get('limits.max_rpy_step_deg', 3.0))
        self.paused = False
        self.status_pub = self.create_publisher(String, self.params.get('safety.status_topic','/safety/status'), 10)
        self.create_subscription(Bool, self.params.get('safety.pause_topic','/safety/pause'), self._on_pause, 10)
        self.create_subscription(Bool, self.params.get('safety.resume_topic','/safety/resume'), self._on_resume, 10)
        ft_topic = self.params.get('safety.ft_topic',''); 
        if ft_topic: self.create_subscription(WrenchStamped, ft_topic, self._on_wrench, 10)
        col_topic = self.params.get('safety.collision_topic','')
        if col_topic: self.create_subscription(Bool, col_topic, self._on_collision, 10)
        self.force_lim = float(self.params.get('safety.force_limit_n', 35.0))
        self.torque_lim = float(self.params.get('safety.torque_limit_nm', 3.0))
        self.retreat = self.params.get('safety.retreat', {'dz':0.05,'duration':1.0})
        backend = self.params.get('executor.backend','twist_delta')
        if backend == 'follow_joint_trajectory':
            self.backend = FollowJTBackend(self,
                self.params.get('executor.follow_joint_trajectory.action_name','/jt_controller/follow_joint_trajectory'),
                self.params.get('executor.follow_joint_trajectory.joint_names',['J1','J2','J3','J4','J5','J6']),
                self.params.get('executor.follow_joint_trajectory.max_joint_step_rad',0.03),
                self.params.get('executor.follow_joint_trajectory.gripper_topic','/soarm/gripper_cmd'))
        elif backend == 'canopen_frame':
            self.backend = CANOpenFrameBackend(self,
                self.params.get('executor.canopen_frame.topic','/canopen/master/send_frame'),
                self.params.get('executor.canopen_frame.mapping_yaml','/opt/ros/params/canopen_mapping.yaml'))
        else:
            self.backend = TwistDeltaBackend(self,
                self.params.get('executor.twist_delta.cmd_topic','/soarm/ee_delta_cmd'),
                self.params.get('executor.twist_delta.gripper_topic','/soarm/gripper_cmd'))
        self.timer = self.create_timer(1.0/max(1.0,self.rate_hz), lambda: None)

    def _publish_status(self, s:str):
        m = String(); m.data = s; self.status_pub.publish(m)
    def _on_pause(self, msg: Bool):
        # 外部暂停信号触发：标记状态并告知监控
        if msg.data: self.paused = True; self._publish_status('paused:external')
    def _on_resume(self, msg: Bool):
        if msg.data: self.paused = False; self._publish_status('ok')
    def _on_collision(self, msg: Bool):
        # 碰撞检测触发时立即退避
        if msg.data: self.paused = True; self._publish_status('paused:collision'); self._do_retreat()
    def _on_wrench(self, msg: WrenchStamped):
        f = msg.wrench.force; t = msg.wrench.torque
        if (abs(f.x)+abs(f.y)+abs(f.z) > self.force_lim) or (abs(t.x)+abs(t.y)+abs(t.z) > self.torque_lim):
            if not self.paused:
                self.paused = True; self._publish_status('paused:overload'); self._do_retreat()
    def _do_retreat(self):
        try:
            dz = float(self.retreat.get('dz',0.05)); self.backend.retreat(dz, float(self.retreat.get('duration',1.0)))
        except Exception as e:
            self.get_logger().warn(f'retreat failed: {e}')
    def execute(self, act: Action):
        # 控制输入限幅后交给后端执行；如暂停则直接忽略
        if self.paused: return
        act.dx  = np.clip(act.dx,  -self.max_xyz, self.max_xyz)
        act.dy  = np.clip(act.dy,  -self.max_xyz, self.max_xyz)
        act.dz  = np.clip(act.dz,  -self.max_xyz, self.max_xyz)
        act.droll  = np.clip(act.droll,  -self.max_rpy, self.max_rpy)
        act.dpitch = np.clip(act.dpitch, -self.max_rpy, self.max_rpy)
        act.dyaw   = np.clip(act.dyaw,   -self.max_rpy, self.max_rpy)
        self.backend.send(act)
