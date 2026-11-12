import os
from ament_index_python.packages import get_package_share_directory

from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_demo_launch
from launch_ros.actions import Node  # 커스텀 노드를 실행하기 위해 추가!

def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("smart", package_name="smart_star_moveit_config").to_moveit_configs()
    
    # 1. 기본 데모 런치 설정(RViz, MoveGroup 등)을 'ld'라는 변수에 담습니다.
    ld = generate_demo_launch(moveit_config)
    
    # 2. 추가하고 싶은 커스텀 노드(작업 영역 퍼블리셔)를 정의합니다.
    workspace_node = Node(
        package='smart',
        executable='publish_workspace_mesh', # 주의: setup.py에 등록한 실행 이름과 똑같아야 합니다!
        name='workspace_mesh_publisher',
        output='screen'
    )
    
    # 3. [추가] MoveIt Servo 노드를 정의합니다.

    # 4. 기존 데모 런치 꾸러미에 우리의 노드를 슬쩍 끼워 넣습니다.
    ld.add_action(workspace_node)
    
    return ld
