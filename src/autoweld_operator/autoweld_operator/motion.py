"""Single-segment MoveIt client. Planning and operator-approved execution are separate calls."""
import math
import time
import hashlib
import json

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict
from rclpy.signals import SignalHandlerOptions
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose
from scipy.spatial.transform import Rotation
from dobot_msgs_v4.srv import GetAngle, GetPose, RobotMode
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import Constraints, DisplayTrajectory, JointConstraint, RobotState
from moveit_msgs.srv import GetCartesianPath, GetMotionPlan, GetPlanningScene, GetPositionFK, GetPositionIK

from autoweld_calibration.ros_pose import parse_robot_return
from .workflow import utc

JOINTS = [f'joint{i}' for i in range(1,7)]
GROUP, BASE, TIP = 'cr5_group', 'base_link', 'welding_tcp'
STANDOFF_M = .015


def message_pose(mat):
    p = Pose()
    p.position.x, p.position.y, p.position.z = mat[:3,3].tolist()
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = Rotation.from_matrix(mat[:3,:3]).as_quat().tolist()
    return p


def pose_matrix(p):
    mat = np.eye(4)
    mat[:3,:3] = Rotation.from_quat([p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w]).as_matrix()
    mat[:3,3] = [p.position.x,p.position.y,p.position.z]
    return mat


def mapped(names, values):
    if len(set(names)) != len(names) or len(names) != len(values) or not set(JOINTS).issubset(names):
        raise ValueError('MoveIt 关节名称与 CR5 不符')
    out = np.asarray([values[names.index(k)] for k in JOINTS], dtype=float)
    if not np.isfinite(out).all():
        raise ValueError('关节数据无效')
    return out


def state(joints):
    s = RobotState()
    s.is_diff = True
    s.joint_state.name = JOINTS
    s.joint_state.position = joints.tolist()
    return s


def checked(response, operation='MoveIt'):
    if response.error_code.val != 1:
        detail = ''
        if response.error_code.val == -18:
            detail = ('：INVALID_LINK_NAME（模型中无效的 link）。本工作台需要 welding_tcp。'
                      '请核对当前 MoveIt 是否通过 robot.launch.py welding_tcp:=true 启动；'
                      '不要重复启动驱动，现场停稳并安全下使能后再更换 launch。')
        raise RuntimeError(f'{operation} 失败，错误码 {response.error_code.val}{detail}')
    return response


def path_error(sampled, target):
    """Distance to an ordered TCP polyline with shortest-arc orientation interpolation."""
    delta = np.diff(target[:,:3,3], axis=0)
    relative = sampled[:,:3,3][:,None] - target[:-1,:3,3]
    fraction = np.clip(np.sum(relative*delta, axis=2)/np.maximum(np.sum(delta*delta,axis=1),1e-18),0,1)
    distance = np.linalg.norm(relative-fraction[:,:,None]*delta,axis=2)
    ids = distance.argmin(axis=1)
    row = np.arange(len(sampled))
    rotations = Rotation.from_matrix(target[:,:3,:3])
    rot_step = (rotations[:-1].inv()*rotations[1:]).as_rotvec()
    goal = rotations[ids]*Rotation.from_rotvec(rot_step[ids]*fraction[row,ids,None])
    angles = (goal.inv()*Rotation.from_matrix(sampled[:,:3,:3])).magnitude()
    return float(distance[row,ids].max()*1000), float(np.degrees(angles).max())


def prepare_trajectory(trajectory, expected_start, cartesian):
    jt = trajectory.joint_trajectory
    if list(jt.joint_names) != JOINTS or len(jt.points) < 2 or trajectory.multi_dof_joint_trajectory.points:
        raise ValueError('控制器需要按 joint1…joint6 排列的完整轨迹')
    joints = np.asarray([p.positions for p in jt.points],dtype=float)
    if joints.shape != (len(jt.points),6) or not np.isfinite(joints).all():
        raise ValueError('规划轨迹关节值异常')
    if np.max(abs(joints[0]-expected_start)) > .01:
        raise ValueError('规划轨迹起点与请求状态不一致')
    delta = np.max(abs(np.diff(joints,axis=0)),axis=1)
    if cartesian and delta.max() > math.radians(10):
        raise ValueError('笛卡尔轨迹存在关节跳变')
    times = np.array([p.time_from_start.sec+p.time_from_start.nanosec*1e-9 for p in jt.points])
    dt = np.diff(times)
    if times[0] < 0 or np.any(dt<=0):
        raise ValueError('MoveIt 返回无效时间参数')
    # MoveIt may end with a sub-millisecond remainder. Pad that interval locally:
    # stretching the whole trajectory by its ratio can turn seconds into hours.
    scale = max(1., float(np.max(delta/dt))/.12)
    for p in jt.points:
        if p.velocities:
            if len(p.velocities)!=6 or not np.isfinite(p.velocities).all():
                raise ValueError('无效关节速度')
            scale = max(scale, max(map(abs,p.velocities))/.12)
    intervals = np.maximum(dt*scale, .10)
    velocity = np.diff(joints,axis=0)/intervals[:,None]
    dv = np.diff(np.vstack([np.zeros(6),velocity,np.zeros(6)]),axis=0)
    mid_dt = (np.r_[0.,intervals]+np.r_[intervals,0.])/2
    intervals *= max(1., np.sqrt(np.max(abs(dv)/mid_dt[:,None])/.25))
    adjusted = times[0]*scale + np.r_[0.,np.cumsum(intervals)]
    for p,t in zip(jt.points,adjusted):
        ns = round(t*1e9)
        p.time_from_start = Duration(sec=ns//10**9,nanosec=ns%10**9)
        # The CR5 adapter consumes only positions and time. Derivatives from the
        # original time grid are no longer valid after this local padding.
        p.velocities = []
        p.accelerations = []
    seconds = adjusted[-1]
    if seconds >= 110:
        raise ValueError('轨迹超过 DOBOT 单段执行时间预算，请缩短该段或调整起始姿态')
    return float(seconds)


class Motion:
    def __enter__(self):
        self.context = Context()
        rclpy.init(context=self.context,signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node('autoweld_operator_client',context=self.context)
        self.spin = SingleThreadedExecutor(context=self.context)
        self.spin.add_node(self.node)
        self.clients = {}
        return self

    def __exit__(self,*args):
        self.spin.shutdown()
        self.node.destroy_node()
        self.context.shutdown()

    def wait(self, future, seconds):
        self.spin.spin_until_future_complete(future,timeout_sec=seconds)
        if not future.done() or future.result() is None:
            raise TimeoutError('ROS 请求超时；执行中的设备状态需现场核实')
        return future.result()

    def call(self, typ, name, request, timeout=10):
        if name not in self.clients:
            self.clients[name] = self.node.create_client(typ,name)
        client = self.clients[name]
        if not client.wait_for_service(timeout_sec=3):
            raise RuntimeError(f'服务不可用：{name}')
        return self.wait(client.call_async(request),timeout)

    def robot(self, typ, request):
        reply = self.call(typ,'/dobot_bringup_ros2/srv/'+typ.__name__,request)
        if reply.res != 0:
            raise RuntimeError(f'{typ.__name__} 返回 {reply.res}')
        return reply.robot_return

    def read_robot(self):
        req = GetPose.Request()
        req.user, req.tool = 0,0
        mode = int(self.robot(RobotMode,RobotMode.Request()).strip().strip('{}'))
        return dict(mode=mode, pose=parse_robot_return(self.robot(GetPose,req)), timestamp_utc=utc())

    def angles(self):
        return np.radians(parse_robot_return(self.robot(GetAngle,GetAngle.Request())))

    def scene(self):
        req = GetPlanningScene.Request()
        req.components.components = 1|2|4|16|32|64|128|256
        return self.call(GetPlanningScene,'/get_planning_scene',req).scene

    @staticmethod
    def scene_key(scene):
        # Current joint values/timestamps change at rest. Compare collision geometry and ACM.
        content = [scene.world, scene.allowed_collision_matrix, *scene.robot_state.attached_collision_objects,
                   *scene.fixed_frame_transforms, *scene.link_padding, *scene.link_scale]
        def geometry(value):
            if isinstance(value, dict):
                return {k: geometry(v) for k,v in value.items() if k != 'stamp'}
            if isinstance(value, list):
                return [geometry(v) for v in value]
            return value
        data = [geometry(message_to_ordereddict(v)) for v in content]
        return hashlib.sha256(json.dumps(data,sort_keys=True).encode()).hexdigest()

    def fk(self,joints,links):
        req = GetPositionFK.Request()
        req.header.frame_id = BASE
        req.robot_state = state(joints)
        req.fk_link_names = links
        result = checked(self.call(GetPositionFK,'/compute_fk',req), 'FK '+','.join(links))
        if list(result.fk_link_names) != links or any(p.header.frame_id != BASE for p in result.pose_stamped):
            raise ValueError('FK 返回的坐标系不符')
        return [pose_matrix(p.pose) for p in result.pose_stamped]

    def plan(self, path, tcp, simulated_start=None):
        scene = self.scene()
        js = scene.robot_state.joint_state
        start = mapped(list(js.name),list(js.position)) if simulated_start is None else simulated_start
        flange, tip = self.fk(start,['Link6',TIP])
        if not np.allclose(np.linalg.inv(flange)@tip,tcp,atol=1e-6):
            raise ValueError('MoveIt 的 welding_tcp 与当前标定不符')
        pre, post = path[0].copy(), path[-1].copy()
        pre[:3,3] -= STANDOFF_M*pre[:3,2]
        post[:3,3] -= STANDOFF_M*post[:3,2]
        ik = GetPositionIK.Request()
        ik.ik_request.group_name = GROUP
        ik.ik_request.ik_link_name = TIP
        ik.ik_request.robot_state = state(start)
        ik.ik_request.pose_stamped.header.frame_id = BASE
        ik.ik_request.pose_stamped.pose = message_pose(pre)
        ik.ik_request.avoid_collisions = True
        ik.ik_request.timeout.sec = 2
        target = checked(self.call(GetPositionIK,'/compute_ik',ik), 'IK '+TIP).solution.joint_state
        q_pre = mapped(list(target.name),list(target.position))
        req = GetMotionPlan.Request()
        motion = req.motion_plan_request
        motion.group_name = GROUP
        motion.start_state = state(start)
        motion.allowed_planning_time = 5.
        motion.max_velocity_scaling_factor = motion.max_acceleration_scaling_factor = .02
        goal = Constraints()
        for name,value in zip(JOINTS,q_pre):
            goal.joint_constraints.append(JointConstraint(joint_name=name,position=float(value),
                tolerance_above=.0005,tolerance_below=.0005,weight=1.))
        motion.goal_constraints = [goal]
        approach = checked(self.call(GetMotionPlan,'/plan_kinematic_path',req).motion_plan_response).trajectory
        t1 = prepare_trajectory(approach,start,False)
        q1 = np.array(approach.joint_trajectory.points[-1].positions)
        cart = GetCartesianPath.Request()
        cart.group_name,cart.link_name,cart.header.frame_id = GROUP,TIP,BASE
        cart.start_state = state(q1)
        cart.waypoints = [message_pose(p) for p in [*path,post]]
        cart.max_step,cart.revolute_jump_threshold = .002, math.radians(10)
        cart.max_velocity_scaling_factor = cart.max_acceleration_scaling_factor = .02
        cart.avoid_collisions = True
        result = checked(self.call(GetCartesianPath,'/compute_cartesian_path',cart,30))
        if not math.isfinite(result.fraction) or result.fraction < 1.:
            raise ValueError(f'笛卡尔路径仅完成 {result.fraction:.1%}，请调整扫描姿态或弧段')
        trace = result.solution
        t2 = prepare_trajectory(trace,q1,True)
        fk_points = np.array([self.fk(np.array(p.positions),[TIP])[0] for p in trace.joint_trajectory.points])
        desired = np.stack([pre,*path,post])
        follow_mm, follow_deg = path_error(fk_points,desired)
        cover_mm, cover_deg = path_error(desired,fk_points)
        audit = dict(max_tcp_error_mm=max(follow_mm,cover_mm), max_tcp_error_deg=max(follow_deg,cover_deg),
                     fk_samples=len(fk_points))
        if audit['max_tcp_error_mm']>1 or audit['max_tcp_error_deg']>2:
            raise ValueError(f'规划 TCP 与目标曲线偏差过大：{audit}')
        final = fk_points[-1]
        if (np.linalg.norm(final[:3,3]-post[:3,3])>.001 or
                Rotation.from_matrix(final[:3,:3].T@post[:3,:3]).magnitude()>math.radians(1)):
            raise ValueError('路径末端 FK 校验失败')
        view = DisplayTrajectory(model_id=scene.robot_model_name,trajectory_start=state(start),
                                 trajectory=[approach,trace])
        qos = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        topic = '/display_planned_path'
        publisher = self.node.create_publisher(DisplayTrajectory,topic,qos)
        deadline = time.monotonic()+1.5
        while True:
            endpoints = self.node.get_subscriptions_info_by_topic(topic)
            rviz_ready = publisher.get_subscription_count() > 0 and any(
                endpoint.node_name in ('rviz', 'rviz2') for endpoint in endpoints)
            if rviz_ready or time.monotonic() >= deadline:
                break
            time.sleep(.05)
        audit['preview_subscribers'] = publisher.get_subscription_count()
        publisher.publish(view)
        acknowledged = publisher.wait_for_all_acked(rclpy.duration.Duration(seconds=1))
        audit['rviz_preview_delivered'] = rviz_ready and acknowledged
        return [approach,trace],[t1,t2],self.scene_key(scene),audit

    def execute_phase(self, trajectory, scene_key):
        scene = self.scene()
        if self.scene_key(scene) != scene_key:
            raise ValueError('碰撞场景已变化，请重新规划')
        if not scene.world.collision_objects and not scene.world.octomap.octomap.data:
            raise ValueError('规划场景缺少工件或环境碰撞模型')
        # The current URDF TCP is a frame only. Require modeled end tooling in live scenes.
        if not scene.robot_state.attached_collision_objects:
            raise ValueError('规划场景缺少末端焊枪/相机附着碰撞模型')
        jt = trajectory.joint_trajectory
        if int(self.robot(RobotMode,RobotMode.Request()).strip().strip('{}')) != 5:
            raise ValueError('控制器未处于已使能静止状态')
        if np.max(abs(self.angles()-jt.points[0].positions)) > .01:
            raise ValueError('当前实际关节与已审核轨迹起点不同，请重新规划')
        client = ActionClient(self.node,ExecuteTrajectory,'/execute_trajectory')
        if not client.wait_for_server(timeout_sec=3):
            raise RuntimeError('MoveIt 执行入口不可用')
        handle = self.wait(client.send_goal_async(ExecuteTrajectory.Goal(trajectory=trajectory)),5)
        if not handle.accepted:
            raise RuntimeError('MoveIt 拒绝执行')
        response = self.wait(handle.get_result_async(),125)
        checked(response.result)
        if response.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'动作终态异常：{response.status}')
        err = np.degrees(np.max(abs(self.angles()-jt.points[-1].positions)))
        if err > .5:
            raise ValueError(f'控制器最终关节偏差 {err:.3f}°，停止后续阶段')
        return float(err)
