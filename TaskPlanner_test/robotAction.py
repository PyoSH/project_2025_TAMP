import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from geometry_msgs.msg import Pose
from my_robot_interfaces.action import MoveArm

# pymoveit2 라이브러리 임포트
from pymoveit2.moveit2 import MoveIt2

class RobotActionServer(Node):
    def __init__(self):
        super().__init__('robot_action_server')

        # 1. Indy7 로봇 및 환경 설정 값
        self.joint_names = ['joint0', 'joint1', 'joint2', 'joint3', 'joint4', 'joint5']
        self.base_link = 'link0'
        self.ee_link = 'tcp'
        self.group_name = 'indy_manipulator'

        # 2. pymoveit2 인터페이스 초기화
        self.moveit2 = MoveIt2(
            node=self,
            joint_names=self.joint_names,
            base_link_name=self.base_link,
            end_effector_name=self.ee_link,
            group_name=self.group_name,
            use_move_group_action=True
        )

        # 속도를 최대의 20%로 제한 (안전한 동작)
        self.moveit2.max_velocity = 0.05 
        # 가속도를 최대의 20%로 제한 (부드러운 동작)
        self.moveit2.max_acceleration = 0.05

        # 3. 사전에 설정된 주변 장애물 환경 구축 (Planning Scene)
        # 예: 로봇이 놓인 테이블이나 주변 구조물을 등록합니다.
        self.setup_static_environment()

        # 4. BT(bt_main)로부터 목표를 받기 위한 액션 서버
        self._bt_action_server = ActionServer(
            self, 
            MoveArm, 
            'move_to_pose', 
            self.execute_callback
        )

        self.get_logger().info('pymoveit2 기반 Indy7 정적 환경 경로 계획 서버가 준비되었습니다.')

    def setup_static_environment(self):
        """로봇 주변의 고정된 장애물을 Planning Scene에 등록합니다."""
        # 예시: 로봇 아래의 작업 테이블
        self.moveit2.add_collision_box(
            id="work_table",
            size=(2.0, 1.6, 0.01), # 가로, 세로, 높이
            position=(0.0, 0.0, -0.01), # 로봇 베이스 기준 위치
            quat_xyzw=(0.0, 0.0, 0.0, 1.0),
            frame_id=self.base_link
        )
        
        # 예시: 로봇 뒤쪽의 벽면 또는 안전 펜스
        self.moveit2.add_collision_box(
            id="safety_wall",
            size=(0.1, 1.35, 0.4),
            position=(0.55, 0.15, 0.2),
            quat_xyzw=(0.0, 0.0, 0.707, 0.707),
            frame_id=self.base_link
        )
        # # 예시: 로봇 뒤쪽의 벽면 또는 안전 펜스
        self.moveit2.add_collision_box(
            id="safety_wall2",
            size=(0.06, 1.5, 1.0),
            position=(0.65, 0.0, 0.5),
            quat_xyzw=(0.0, 0.0, 0.0, 1.0),
            frame_id=self.base_link
        )
        self.get_logger().info('주변 정적 장애물 환경 설정이 완료되었습니다.')

    async def execute_callback(self, goal_handle):
        """bt_main에서 전달한 목표 지점으로 이동을 시도합니다."""
        target_pose = goal_handle.request.pose
        self.get_logger().info(f'bt_main으로부터 새로운 목표 수신: {target_pose.position}')

        # 5. pymoveit2를 이용한 이동 명령
        # downward_orientation = [0.0, 1.0, 0.0, 0.0]
        # # 경로 이동 중에만 적용될 자세 제약 설정
        # self.moveit2.set_path_orientation_constraint(
        #     quat_xyzw=downward_orientation,
        #     frame_id=self.base_link,
        #     tolerance=0.2,      # 약 5.7도 정도의 여유를 줌 (너무 낮으면 경로 생성 실패 확률 높음)
        #     weight=1.0
        # )

        # 등록된 static_environment를 회피하며 최적의 경로를 생성(Planning)하고 실행합니다.
        self.moveit2.move_to_pose(
            pose=target_pose,
            frame_id=self.base_link,
            tolerance_position=0.010,   # meter 단위
            tolerance_orientation=0.01
        )

        # 6. 이동 완료 대기 및 결과 확인
        success = self.moveit2.wait_until_executed()

        result = MoveArm.Result()
        if success:
            self.get_logger().info('목표 지점 도달 성공!')
            result.success = True
            goal_handle.succeed()
        else:
            self.get_logger().error('경로 계획 실패 또는 이동 중 오류 발생 (장애물 간섭 확인 필요)')
            result.success = False
            goal_handle.abort()

        return result

def main(args=None):
    rclpy.init(args=args)
    node = RobotActionServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()