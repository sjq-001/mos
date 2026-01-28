from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess, TimerAction
import os

def generate_launch_description():
    # 定义节点
    gazebo_sim = Node(
        package='ur5e_simulation',
        executable='ur5e_gazebo_launch',
        output='screen'
    )
    
    trajectory_gen = Node(
        package='trajectory_controllers',
        executable='trajectory_generator',
        output='screen',
        parameters=[{'trajectory_type': 's_curve'}]
    )
    
    # 各个控制器节点
    adaptive_pid = Node(
        package='trajectory_controllers',
        executable='adaptive_fuzzy_pid',
        output='screen',
        namespace='pid'
    )
    
    standard_mpc = Node(
        package='trajectory_controllers',
        executable='mpc_controller',
        output='screen',
        namespace='mpc'
    )
    
    transformer_mpc = Node(
        package='trajectory_controllers',
        executable='transformer_mpc',
        output='screen',
        namespace='transformer'
    )
    
    ghost_mpc = Node(
        package='trajectory_controllers',
        executable='ghost_mpc_controller',
        output='screen',
        namespace='ghost'
    )
    
    # 性能测试节点
    performance_tester = Node(
        package='trajectory_controllers',
        executable='ghost_mpc_tester',
        output='screen'
    )
    
    # 数据记录节点
    data_logger = ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '-a', '-o', 'ghost_mpc_experiment'],
        output='screen'
    )
    
    # 按顺序启动
    return LaunchDescription([
        # 先启动仿真环境
        gazebo_sim,
        
        # 等待Gazebo启动
        TimerAction(
            period=5.0,
            actions=[trajectory_gen]
        ),
        
        # 依次启动各个控制器进行测试
        TimerAction(
            period=10.0,
            actions=[adaptive_pid]
        ),
        
        TimerAction(
            period=20.0,
            actions=[standard_mpc]
        ),
        
        TimerAction(
            period=30.0,
            actions=[transformer_mpc]
        ),
        
        TimerAction(
            period=40.0,
            actions=[ghost_mpc]
        ),
        
        # 启动测试和记录
        TimerAction(
            period=50.0,
            actions=[performance_tester, data_logger]
        )
    ])
