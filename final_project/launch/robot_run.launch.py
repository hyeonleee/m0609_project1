from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='final_project',      # 패키지 이름
            executable='robot_motion_node',      # setup.py에서 정한 실행 이름
            name='robot_motion_node',       # 노드 이름
            output='screen'               # 로그를 터미널에 출력
        )
    ])
