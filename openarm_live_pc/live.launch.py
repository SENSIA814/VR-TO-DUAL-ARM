"""Live physical-arm inspection: Pinocchio FK, MoveIt scene, no execution."""
from pathlib import Path
import json

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, EmitEvent
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

from openarm_live_pc.model import build_description, build_semantics


def generate_launch_description():
    root=Path(__file__).resolve().parent
    (root/'log').mkdir(exist_ok=True)
    urdf=build_description()
    semantic,exclusions=build_semantics(urdf)
    urdf_path=root/'log/openarm_v2_live.urdf'
    urdf_path.write_text(urdf)
    (root/'log/openarm_v2_live.srdf').write_text(semantic)
    (root/'log/fixed_geometry_exclusions.json').write_text(json.dumps(exclusions,indent=2))
    # Load OMPL's standard configurations without loading the archive's pick_ik
    # settings. This phase needs FK from actual joint feedback, not pose-goal IK.
    builder=MoveItConfigsBuilder('openarm',package_name='openarm_bimanual_moveit_config')
    builder.planning_pipelines(pipelines=['ompl'],default_planning_pipeline='ompl')
    planning=builder._MoveItConfigsBuilder__moveit_configs.planning_pipelines
    params={
        'robot_description':urdf,
        'robot_description_semantic':semantic,
        'robot_description_kinematics':{},
        'allow_trajectory_execution':False,
        'moveit_manage_controllers':False,
        'moveit_controller_manager':'moveit_simple_controller_manager/MoveItSimpleControllerManager',
        'use_sim_time':False,
        'publish_robot_description':True,
        'publish_robot_description_semantic':True,
        'publish_planning_scene':True,
        'publish_geometry_updates':True,
        'publish_state_updates':True,
        'publish_transforms_updates':True,
        'disable_capabilities':'move_group/MoveGroupExecuteTrajectoryAction move_group/MoveGroupExecuteService move_group/MoveGroupMoveAction',
        **planning,
    }
    feedback=ExecuteProcess(cmd=['/usr/bin/python3','-m','openarm_live_pc.feedback_node','--ros-args',
                                 '-p','urdf_path:='+str(urdf_path),
                                 '-p',['host:=',LaunchConfiguration('host')],
                                 '-p',['user:=',LaunchConfiguration('user')]],output='screen')
    rviz=Node(package='rviz2',executable='rviz2',name='openarm_live_inspection',
              parameters=[params],arguments=['-d',str(root/'live.rviz'),'-stylesheet',str(root/'dark.qss')],
              condition=IfCondition(LaunchConfiguration('rviz')),output='log')
    move_group=Node(package='moveit_ros_move_group',executable='move_group',parameters=[params],output='log')
    return LaunchDescription([
        DeclareLaunchArgument('rviz',default_value='true'),
        DeclareLaunchArgument('host',default_value='192.168.1.135'),
        DeclareLaunchArgument('user',default_value='sunrise'),
        RegisterEventHandler(OnProcessExit(target_action=feedback,
                             on_exit=[EmitEvent(event=Shutdown(reason='反馈节点已退出'))])),
        RegisterEventHandler(OnProcessExit(target_action=rviz,
                             on_exit=[EmitEvent(event=Shutdown(reason='RViz 窗口已关闭'))])),
        RegisterEventHandler(OnProcessExit(target_action=move_group,
                             on_exit=[EmitEvent(event=Shutdown(reason='MoveIt 场景进程已退出'))])),
        feedback,
        move_group,
        rviz,
    ])
