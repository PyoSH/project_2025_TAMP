from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='octomap_server',
            executable='octomap_server_node',
            name='octomap_server',
            output='screen',
            parameters=[{
                'resolution': 0.05,           # 격자 크기 (5cm)
                'frame_id': 'world',          # TF Tree의 최상위 프레임
                'base_frame_id': 'link0',      # 로봇 끝단 또는 베이스
                'sensor_model.max_range': 2.5, # 카메라의 유효 측정 거리
                'latch': False,                # 실시간 업데이트를 위해 False 권장
                'filter_ground': False,        # 바닥 제거 여부 (필요 시 True)
            }],
            remappings=[
                # 실제 카메라 포인트클라우드 토픽명으로 수정하세요
                ('cloud_in', '/indy_eye_camera/points') 
            ]
        )
    ])