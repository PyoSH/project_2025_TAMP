import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 1. 비전 마커 노드 실행
        Node(
            package='TaskPlanner_test',
            executable='vision_marker',
            name='vision_marker_node',
            output='screen'
        ),

        # 2. 로봇 액션 서버 노드 실행
        Node(
            package='TaskPlanner_test',
            executable='robot_action',
            name='robot_action_node',
            output='screen'
        ),

        # 3. BT 메인 노드 실행
        # 일반적으로 다른 노드들이 준비된 후 BT가 실행되는 것이 좋으므로 
        # 가장 마지막에 배치합니다.
        Node(
            package='TaskPlanner_test',
            executable='bt_main',
            name='bt_main_node',
            output='screen'
        )
    ])