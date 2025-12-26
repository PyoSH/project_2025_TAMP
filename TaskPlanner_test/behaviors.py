import rclpy
from rclpy.node import Node
import py_trees
import py_trees_ros
from py_trees.blackboard import Blackboard
from my_robot_interfaces.action import MoveArm
from geometry_msgs.msg import Pose
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String, Bool
import numpy as np
import math

# ------------------------------------------------------------------------------
# Helper: Math & Transforms (행렬 연산)
# ------------------------------------------------------------------------------
def quaternion_matrix(q):
    """[x, y, z, w] 쿼터니언을 4x4 회전 행렬로 변환"""
    x, y, z, w = q
    mq = np.array([
        [1 - 2*y*y - 2*z*z, 2*x*y - 2*z*w,     2*x*z + 2*y*w,     0],
        [2*x*y + 2*z*w,     1 - 2*x*x - 2*z*z, 2*y*z - 2*x*w,     0],
        [2*x*z - 2*y*w,     2*y*z + 2*x*w,     1 - 2*x*x - 2*y*y, 0],
        [0,                 0,                 0,                 1]
    ])
    return mq

def pose_to_matrix(pose_msg):
    """geometry_msgs/Pose -> 4x4 Transformation Matrix"""
    t = [pose_msg.position.x, pose_msg.position.y, pose_msg.position.z]
    q = [pose_msg.orientation.x, pose_msg.orientation.y, pose_msg.orientation.z, pose_msg.orientation.w]
    
    mat = quaternion_matrix(q)
    mat[0, 3] = t[0]
    mat[1, 3] = t[1]
    mat[2, 3] = t[2]
    return mat

def matrix_to_pose(mat):
    """4x4 Transformation Matrix -> geometry_msgs/Pose"""
    from geometry_msgs.msg import Pose
    p = Pose()
    p.position.x = mat[0, 3]
    p.position.y = mat[1, 3]
    p.position.z = mat[2, 3]
    
    # Rotation Matrix -> Quaternion
    tr = np.trace(mat)
    if tr > 0:
        S = math.sqrt(tr + 1.0) * 2
        w = 0.25 * S
        x = (mat[2, 1] - mat[1, 2]) / S
        y = (mat[0, 2] - mat[2, 0]) / S
        z = (mat[1, 0] - mat[0, 1]) / S
    else:
        # (간략화를 위해 나머지 케이스 생략, 실제 구현시 visionMarker.py의 로직 참조 필요)
        # 여기서는 w=1.0 인 Identity로 fallback 방지용 더미 처리
        w, x, y, z = 1.0, 0.0, 0.0, 0.0
        
    p.orientation.x = x
    p.orientation.y = y
    p.orientation.z = z
    p.orientation.w = w
    return p

class PreparePreScanGoal1(py_trees.behaviour.Behaviour):
	
    def __init__(self, name="Prepare PreScan Goal 1"):        
        super().__init__(name)
        # 🔑 Blackboard 클라이언트 생성        
        self.blackboard = self.attach_blackboard_client()
        # 🔑 쓸 key 등록 (이거 안 하면 silent bug 생김)        
        self.blackboard.register_key(            
            key="prescan_goal_1",            
            access=py_trees.common.Access.WRITE
        )
    def update(self):        
        goal = MoveArm.Goal()        
        goal.pose.position.x = 0.38        
        goal.pose.position.y = -0.2        
        goal.pose.position.z = 0.6       
        goal.pose.orientation.x = 0.0
        goal.pose.orientation.y = 1.0 # 아래를 바라보는 방향 (Indy7 기준)
        goal.pose.orientation.z = 0.0
        goal.pose.orientation.w = 0.0 
        self.blackboard.prescan_goal_1 = goal        
    	
        return py_trees.common.Status.SUCCESS

class PreparePreScanGoal2(py_trees.behaviour.Behaviour):
    
    def __init__(self, name="Prepare PreScan Goal 2"):
        super().__init__(name)        
        
        self.blackboard = self.attach_blackboard_client()            
        self.blackboard.register_key(            
            key="prescan_goal_2",            
            access=py_trees.common.Access.WRITE        
        )
    def update(self):        
        goal = MoveArm.Goal()        
        goal.pose.position.x = 0.38        
        goal.pose.position.y = 0.3        
        goal.pose.position.z = 0.6        
        goal.pose.orientation.x = 0.0
        goal.pose.orientation.y = 1.0 # 아래를 바라보는 방향 (Indy7 기준)
        goal.pose.orientation.z = 0.0
        goal.pose.orientation.w = 0.0
        self.blackboard.prescan_goal_2 = goal        
        return py_trees.common.Status.SUCCESS

class PrepareSearchGoal(py_trees.behaviour.Behaviour):
    """초기 탐색 포즈(Bird-eye View)를 Action Goal로 만들어 블랙보드에 저장"""
    def __init__(self, name="Prepare Search Goal"):
        super().__init__(name)
        self.blackboard = self.attach_blackboard_client()
        self.blackboard.register_key(key="search_goal", access=py_trees.common.Access.WRITE)

    def update(self):
        goal = MoveArm.Goal()
        goal.pose.position.x = 0.0
        goal.pose.position.y = -0.5
        goal.pose.position.z = 0.6
        goal.pose.orientation.x = 0.0
        goal.pose.orientation.y = 1.0 # 아래를 바라보는 방향 (Indy7 기준)
        goal.pose.orientation.z = 0.0
        goal.pose.orientation.w = 0.0
        
        self.blackboard.search_goal = goal
        return py_trees.common.Status.SUCCESS
    
class PreparePlaceGoal(py_trees.behaviour.Behaviour):
    """(Bird-eye View)를 Action Goal로 만들어 블랙보드에 저장"""
    def __init__(self, name="Prepare Search Goal"):
        super().__init__(name)
        self.blackboard = self.attach_blackboard_client()
        self.blackboard.register_key(key="search_goal", access=py_trees.common.Access.WRITE)

    def update(self):
        goal = MoveArm.Goal()
        goal.pose.position.x = 0.3
        goal.pose.position.y = 0.4
        goal.pose.position.z = 0.6
        goal.pose.orientation.x = 0.0
        goal.pose.orientation.y = 1.0 # 아래를 바라보는 방향 (Indy7 기준)
        goal.pose.orientation.z = 0.0
        goal.pose.orientation.w = 0.0
        
        self.blackboard.search_goal = goal
        return py_trees.common.Status.SUCCESS

import copy

class PreparePickGoal(py_trees.behaviour.Behaviour):
    """스캔된 물체(pose_object)의 X, Y를 유지하고 Z축 오프셋을 더해 상공 포즈 생성"""
    def __init__(self, name="Prepare Pick Goal", z_offset=0.2):
        super().__init__(name)
        self.z_offset = z_offset
        self.blackboard = self.attach_blackboard_client()
        # 읽기 권한: 스캔 결과, 쓰기 권한: 이동 목표
        self.blackboard.register_key(key="pose_object", access=py_trees.common.Access.READ)
        self.blackboard.register_key(key="pick_goal", access=py_trees.common.Access.WRITE)

    def update(self):
        # 1. 블랙보드에서 인식된 물체 포즈 가져오기
        try:
            target_pose = self.blackboard.pose_object
        except KeyError:
            self.node.get_logger().error(f"[{self.name}] 'pose_object' not found in blackboard!")
            return py_trees.common.Status.FAILURE

        if target_pose is None:
            return py_trees.common.Status.RUNNING

        # 2. 새로운 Goal 생성 및 Z값 수정 (상공 위치)
        hover_goal = MoveArm.Goal()
        hover_goal.pose = copy.deepcopy(target_pose)
        hover_goal.pose.position.z += self.z_offset  # Z축 상공 오프셋 추가
        
        # 3. 결과 저장
        self.blackboard.pick_goal = hover_goal
        self.node.get_logger().info(f"[{self.name}] Pick Hover Goal prepared at Z+={self.z_offset}")
        return py_trees.common.Status.SUCCESS


class PreparePlaceGoal(py_trees.behaviour.Behaviour):
    """스캔된 목표지점(pose_target)의 X, Y를 유지하고 Z축 오프셋을 더해 상공 포즈 생성"""
    def __init__(self, name="Prepare Place Goal", z_offset=0.2):
        super().__init__(name)
        self.z_offset = z_offset
        self.blackboard = self.attach_blackboard_client()
        # 읽기 권한: 스캔 결과, 쓰기 권한: 이동 목표
        self.blackboard.register_key(key="pose_target", access=py_trees.common.Access.READ)
        self.blackboard.register_key(key="place_goal", access=py_trees.common.Access.WRITE)

    def update(self):
        # 1. 블랙보드에서 인식된 타겟 포즈 가져오기
        try:
            target_pose = self.blackboard.pose_target
        except KeyError:
            self.node.get_logger().error(f"[{self.name}] 'pose_target' not found in blackboard!")
            return py_trees.common.Status.FAILURE

        if target_pose is None:
            return py_trees.common.Status.RUNNING

        # 2. 새로운 Goal 생성 및 Z값 수정 (상공 위치)
        hover_goal = MoveArm.Goal()
        hover_goal.pose = copy.deepcopy(target_pose)
        hover_goal.pose.position.z += self.z_offset
        
        # 3. 결과 저장
        self.blackboard.place_goal = hover_goal
        self.node.get_logger().info(f"[{self.name}] Place Hover Goal prepared at Z+={self.z_offset}")
        return py_trees.common.Status.SUCCESS
# ------------------------------------------------------------------------------
# Behavior 1: Robot Movement (ActionMove)
# 상수형과 robotAction.py 다룰 때 이야기 할 부분. 
# 1. 어떤 좌표계로 목표 pose를 줘야 하는가? 
# ------------------------------------------------------------------------------
class ActionMove(py_trees.behaviour.Behaviour):
    def __init__(self, name, node: Node, target_pose_key):
        super().__init__(name)
        self.node = node
        self.target_pose_key = target_pose_key
        self.blackboard = Blackboard()
        
        # Publishers & Subscribers
        self.pub_cmd = self.node.create_publisher(PoseStamped, '/robot/cmd_pose', 10)
        # 상태 확인은 bt_main에서 통합 구독하거나, 여기서 개별 구독할 수 있음.
        # 여기서는 편의상 robotAction.py의 상태를 확인하는 Listener가 있다고 가정하거나
        # 별도 토픽을 구독합니다.
        self.sub_status = self.node.create_subscription(String, '/robot/status', self.status_callback, 10)
        self.robot_status = "IDLE"

    def status_callback(self, msg):
        self.robot_status = msg.data

    def initialise(self):
        # 블랙보드에서 목표 좌표 가져오기
        target_pose = self.blackboard.get(self.target_pose_key)
        
        if target_pose is None:
            self.node.get_logger().error(f"[{self.name}] No target pose in blackboard!")
            self.robot_status = "ERROR"
            return

        self.node.get_logger().info(f"[{self.name}] Sending Move Command...")
        
        # 메시지 생성 및 발행
        msg = PoseStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "world" # ?????? 혹은 indy_mount_link
        msg.pose = target_pose
        self.pub_cmd.publish(msg)
        
        # 명령을 보냈으므로 잠시 대기 상태로 간주 (status가 IDLE->MOVING으로 변할 시간)
        self.robot_status = "MOVING_WAIT" 

    def update(self):
        if self.robot_status == "ERROR":
            return py_trees.common.Status.FAILURE
            
        # 명령 직후 상태 전이 대기
        if self.robot_status == "MOVING_WAIT":
            return py_trees.common.Status.RUNNING
            
        # 로봇이 움직이는 중
        if self.robot_status == "MOVING":
            return py_trees.common.Status.RUNNING
            
        # 로봇이 IDLE로 돌아오면 이동 완료
        if self.robot_status == "IDLE":
            return py_trees.common.Status.SUCCESS
            
        return py_trees.common.Status.RUNNING


# ------------------------------------------------------------------------------
# Behavior 2: Gripper Control (ActionGripper)
# ------------------------------------------------------------------------------
class ActionGripper(py_trees.behaviour.Behaviour):
    def __init__(self, name, node: Node, command):
        super().__init__(name)
        self.node = node
        self.command = command # "open" or "close"
        
        self.pub_grip = self.node.create_publisher(String, '/robot/cmd_grip', 10)
        self.sub_status = self.node.create_subscription(String, '/robot/status', self.status_callback, 10)
        self.robot_status = "IDLE"

    def status_callback(self, msg):
        self.robot_status = msg.data

    def initialise(self):
        self.node.get_logger().info(f"[{self.name}] Gripper Command: {self.command}")
        msg = String()
        msg.data = self.command
        self.pub_grip.publish(msg)
        self.robot_status = "GRIPPING_WAIT"

    def update(self):
        if self.robot_status == "GRIPPING_WAIT" or self.robot_status == "GRIPPING":
            return py_trees.common.Status.RUNNING
        
        if self.robot_status == "IDLE":
            return py_trees.common.Status.SUCCESS
            
        return py_trees.common.Status.FAILURE


# ------------------------------------------------------------------------------
# Behavior 3: Vision Enable/Disable (ActionVisionEnable)
# ------------------------------------------------------------------------------
class ActionVisionEnable(py_trees.behaviour.Behaviour):
    def __init__(self, name, node: Node, enable: bool):
        super().__init__(name)
        self.node = node
        self.enable = enable
        self.pub_active = self.node.create_publisher(Bool, '/detect_now', 10)

    def update(self):
        msg = Bool()
        msg.data = self.enable
        self.pub_active.publish(msg)
        # 스위치 역할이므로 즉시 성공 반환
        return py_trees.common.Status.SUCCESS

class Perceive_test(py_trees.behaviour.Behaviour):
    """/base_pose_obj 토픽을 기다려 마커 위치를 MoveArm.Goal 형태로 저장"""
    def __init__(self, name, node: Node, what2see="/base_pose_obj"):
        super().__init__(name)
        self.node = node
        self.blackboard = self.attach_blackboard_client()
        self.blackboard.register_key(key="target_goal", access=py_trees.common.Access.WRITE)
        self.obj_pose = None
        # 구독 설정
        self.sub = self.node.create_subscription(PoseStamped, what2see, self.cb, 10)

    def cb(self, msg):
        self.obj_pose = msg.pose
        self.obj_pose.position.z += 0.24
        self.obj_pose.orientation.x = 0.0
        self.obj_pose.orientation.y = 1.0
        self.obj_pose.orientation.z = 0.0
        self.obj_pose.orientation.w = 0.0

    def update(self):
        if self.obj_pose is None:
            self.node.get_logger().info("마커 신호를 기다리는 중...", throttle_duration_sec=1.0)
            return py_trees.common.Status.RUNNING
        
        # 인식된 포즈를 액션 Goal 형태로 변환하여 저장
        goal = MoveArm.Goal()
        goal.pose = self.obj_pose
        self.blackboard.target_goal = goal
        print(self.obj_pose.position)
        
        self.node.get_logger().info("마커 위치 획득 완료!")
        return py_trees.common.Status.SUCCESS

    def terminate(self, new_status):
        self.obj_pose = None # 다음 호출을 위해 초기화

# ------------------------------------------------------------------------------
# Behavior 4: Perception & Compute (PerceiveAndCompute)
# ------------------------------------------------------------------------------
class PerceiveAndCompute(py_trees.behaviour.Behaviour):
    """
    1. 로봇의 현재 Pose (Base(indy0) -> EE) 수신
    2. 마커의 절대 Pose (BASE(indy0) -> Camera -> Marker) 수신
    4. Blackboard 업데이트
    """
    def __init__(self, name, node: Node):
        super().__init__(name)
        self.node = node
        self.blackboard = Blackboard()
        
        # Data Buffers
        self.robot_pose = None
        self.obj_base_pose = None
        self.tgt_base_pose = None
        
        # Subscribers
        self.create_subs() 

    def create_subs(self):
        qos = 10
        self.node.create_subscription(PoseStamped, '/robot_current_pose', self.robot_cb, qos)
        self.node.create_subscription(PoseStamped, '/base_pose_obj', self.obj_cb, qos)
        self.node.create_subscription(PoseStamped, '/base_pose_tgt', self.tgt_cb, qos)

    def robot_cb(self, msg): self.robot_pose = msg.pose
    def obj_cb(self, msg): self.obj_base_pose = msg.pose
    def tgt_cb(self, msg): self.tgt_base_pose = msg.pose

    def update(self):
        # 1. 데이터 수신 확인 (타임아웃 로직은 생략)
        if self.robot_pose is None:
            self.node.get_logger().warn("Waiting for Robot Pose...")
            return py_trees.common.Status.RUNNING
            
        if self.obj_base_pose is None or self.tgt_base_pose is None:
            self.node.get_logger().warn("Waiting for Vision Markers...")
            return py_trees.common.Status.RUNNING

        # 2. 좌표 변환 수행
        try:
            # T_cam_obj & T_cam_tgt
            T_base_obj = pose_to_matrix(self.obj_base_pose)
            T_base_tgt = pose_to_matrix(self.tgt_base_pose)

            # 3. Blackboard 저장
            self.blackboard.set("pose_object", matrix_to_pose(T_base_obj))
            self.blackboard.set("pose_target", matrix_to_pose(T_base_tgt))
            
            self.node.get_logger().info("Mapping Completed. Poses updated to Blackboard.")
            return py_trees.common.Status.SUCCESS

        except Exception as e:
            self.node.get_logger().error(f"Computation Error: {e}")
            return py_trees.common.Status.FAILURE


# ------------------------------------------------------------------------------
# Behavior 5: Check Object Held (Condition)
# ------------------------------------------------------------------------------
class CheckObjectHeld(py_trees.behaviour.Behaviour):
    def __init__(self, name, node: Node):
        super().__init__(name)
        self.node = node
        self.is_held = True # 초기값 (SITL용)

    def update(self):
        # 실제 환경: 센서 데이터 확인
        # SITL 환경: 그리퍼가 닫혀있으면 성공으로 가정하거나,
        # 외부에서 이 변수를 조작하여 실패 케이스 테스트 가능
        
        # 예시: 복구 동작 테스트를 위해 10% 확률로 실패하게 하거나 등등
        # 여기서는 항상 잡고 있다고 가정 (Happy Path)
        if self.is_held:
            return py_trees.common.Status.SUCCESS
        else:
            self.node.get_logger().warn("Object LOST!")
            return py_trees.common.Status.FAILURE
    

class SetDummyPose(py_trees.behaviour.Behaviour):
    """
    실제 비전 인식 대신, 테스트용 좌표를 Blackboard에 저장하는 노드
    """
    def __init__(self, name="Set Dummy Pose"):
        super(SetDummyPose, self).__init__(name)
        # Blackboard 클라이언트 설정 및 쓸 키 등록
        self.blackboard = self.attach_blackboard_client()
        self.blackboard.register_key(key="target_pose", access=py_trees.common.Access.WRITE)

    def update(self):
        # 1. 테스트용 임의 포즈 생성 (Gazebo 내 로봇이 도달 가능한 범위여야 함)
        dummy_pose = Pose()
        dummy_pose.position.x = 0.5  # Indy7 앞쪽 40cm
        dummy_pose.position.y = 0.0
        dummy_pose.position.z = 0.1  # 높이 50cm
        dummy_pose.orientation.x = 0.0
        dummy_pose.orientation.y = 1.0
        dummy_pose.orientation.z = 0.0
        dummy_pose.orientation.w = 0.0

        # 2. Action Goal 객체 생성 및 Pose 대입
        # MoveArm.action 파일에 정의된 필드명(pose)을 사용해야 합니다.
        action_goal = MoveArm.Goal()
        action_goal.pose = dummy_pose

        # 3. Blackboard에 'Goal 객체'를 저장
        self.blackboard.target_pose = action_goal
        
        self.logger.info("MoveArm.Goal 객체를 Blackboard에 저장했습니다.")
        return py_trees.common.Status.SUCCESS
    
