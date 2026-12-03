"""Pinocchio IK + MoveIt + SSH trajectory bridge, initially DISABLED."""
import importlib.util
import os
from pathlib import Path
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,ExecuteProcess,RegisterEventHandler,EmitEvent,OpaqueFunction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from openarm_motion.planning_limits import START_STATE_MAX_BOUNDS_ERROR
from openarm_motion_pc.teach_points import load_points, points_file


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('simulation',default_value='false'),
        DeclareLaunchArgument('rviz',default_value='true'),
        DeclareLaunchArgument('panel',default_value='true'),
        DeclareLaunchArgument('vr',default_value='false'),
        DeclareLaunchArgument('operator',default_value='planning',choices=['planning','continuous']),
        OpaqueFunction(function=launch_session),
    ])


def launch_session(context):
    root=Path(__file__).resolve().parent
    spec=importlib.util.spec_from_file_location('prepare',root/'prepare.py');module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    vr_session=IfCondition(LaunchConfiguration('vr')).evaluate(context)
    continuous=LaunchConfiguration('operator').perform(context)=='continuous'
    if continuous and vr_session:
        raise ValueError('VR 和连续示教回放需要各自独立启动')
    simulated=IfCondition(LaunchConfiguration('simulation')).evaluate(context)
    taught_points={}
    if not vr_session and not continuous:
        try:
            taught_points=load_points(points_file(root/'log/hand_guiding',simulated),simulated)
        except (OSError,ValueError) as exc:
            print(f'示教点文件读取失败，仍可使用普通规划：{exc}',flush=True)
    urdf,srdf,config=module.prepare(float(os.environ.get('OPENARM_GRAVITY_SCALE','0')),vr_session=vr_session,taught_points=taught_points)
    # Humble's default IK constraint sampler is single-tip. The composite
    # both_arms group uses the two Pinocchio subgroup solvers, while MoveIt
    # collision checking/planning and the controller operate on all 14 joints.
    kin={g:dict(kinematics_solver='openarm_pinocchio_ik/PinocchioIK',kinematics_solver_timeout=.15,
                kinematics_solver_search_resolution=.005) for g in ['left_arm','right_arm']}
    for g,sides in [('left_arm',['left']),('right_arm',['right'])]:
        kin[g]['kinematics_solver_ik_links']=[f'openarm_{side}_ee_base_link' for side in sides]
        names=[n for n in config['arm_names'] if '_'+sides[0]+'_' in n]
        kin[g]['nominal_lower']=[config['joints'][n]['nominal_lower'] for n in names]
        kin[g]['nominal_upper']=[config['joints'][n]['nominal_upper'] for n in names]
    builder=MoveItConfigsBuilder('openarm',package_name='openarm_bimanual_moveit_config').planning_pipelines(pipelines=['ompl'])
    planning=builder._MoveItConfigsBuilder__moveit_configs.planning_pipelines
    planning['ompl']['start_state_max_bounds_error']=START_STATE_MAX_BOUNDS_ERROR
    planning['ompl']['planner_configs']['RRTConnectkConfigDefault']={'type':'geometric::RRTConnect','range':0.0}
    for g in ['left_arm','right_arm','both_arms']:planning['ompl'][g]={'planner_configs':['RRTConnectkConfigDefault'],'longest_valid_segment_fraction':.005}
    description=dict(robot_description=urdf,robot_description_semantic=srdf,robot_description_kinematics=kin)
    limits={n:dict(has_velocity_limits=True,max_velocity=j['planning_velocity'],has_acceleration_limits=True,max_acceleration=j['planning_acceleration']) for n,j in config['joints'].items()}
    controllers={'controller_names':['both_arms_joint_trajectory_controller','left_gripper_controller','right_gripper_controller']}
    for name,joints in zip(controllers['controller_names'],[config['arm_names'],[config['gripper_names'][0]],[config['gripper_names'][1]]]):
        controllers[name]=dict(type='FollowJointTrajectory',action_ns='follow_joint_trajectory',default=True,joints=joints)
    params={**description,**planning,'robot_description_planning':{'joint_limits':limits},'use_sim_time':False,
            'allow_trajectory_execution':True,'moveit_manage_controllers':False,
            'moveit_controller_manager':'moveit_simple_controller_manager/MoveItSimpleControllerManager',
            'moveit_simple_controller_manager':controllers,
            'trajectory_execution.allowed_execution_duration_scaling':2.,'trajectory_execution.allowed_goal_duration_margin':10.,
            'trajectory_execution.allowed_start_tolerance':.02,
            'publish_robot_description_semantic':True,'publish_planning_scene':True,'publish_geometry_updates':True,
            'publish_state_updates':True,'publish_transforms_updates':True}
    bridge=ExecuteProcess(cmd=['/usr/bin/python3','-m','openarm_motion.bridge','--ros-args','-p','root:='+str(root),
                          '-p','host:='+os.environ.get('S600_HOST','192.168.1.135'),
                          '-p','user:='+os.environ.get('S600_USER','sunrise'),
                          '-p',['simulation:=',LaunchConfiguration('simulation')]],output='screen')
    move=Node(package='moveit_ros_move_group',executable='move_group',parameters=[params],output='log')
    validator=Node(package='openarm_pinocchio_ik',executable='openarm_state_validator',
                   parameters=[description],output='log')
    rviz_file=root.parent/'openarm_vr/vr.rviz' if vr_session else root/'motion.rviz'
    if continuous:
        rviz_file=root.parent/'openarm_live_pc/live.rviz'
    if vr_session and simulated:
        view=yaml.safe_load(rviz_file.read_text())
        for display in view['Visualization Manager']['Displays']:
            if display['Class']=='rviz_default_plugins/RobotModel':
                display.update(Enabled=False,Value=False)
            if display['Class']=='moveit_rviz_plugin/RobotState':
                display['Robot Alpha']=1.
        rviz_file=root/'log/vr_simulation.rviz'
        rviz_file.write_text(yaml.safe_dump(view,allow_unicode=True,sort_keys=False))
    rviz=Node(package='rviz2',executable='rviz2',name='openarm_motion_rviz',parameters=[description],
              remappings=[('/openarm/inspection_markers','/openarm/motion_marker')] if continuous else [],
              arguments=['-d',str(rviz_file),'-stylesheet',str(root.parent/'openarm_live_pc/dark.qss')],condition=IfCondition(LaunchConfiguration('rviz')),output='log')
    panel_cmd=['/usr/bin/python3','-m','openarm_motion.panel']
    if continuous:
        panel_cmd.append('--continuous')
    panel=ExecuteProcess(cmd=panel_cmd,condition=IfCondition(LaunchConfiguration('panel')),output='log')
    vr_control=ExecuteProcess(cmd=['/usr/bin/python3','-m','openarm_vr.control'],condition=IfCondition(LaunchConfiguration('vr')),output='log')
    vr_operator_module='openarm_vr.panel' if IfCondition(LaunchConfiguration('rviz')).evaluate(context) else 'openarm_vr.ready_button'
    vr_operator=ExecuteProcess(cmd=['/usr/bin/python3','-m',vr_operator_module],condition=IfCondition(LaunchConfiguration('vr')),output='log')
    actions=[]
    for process in [bridge,move,validator,rviz,panel,vr_control,vr_operator]:
        actions.append(RegisterEventHandler(OnProcessExit(target_action=process,on_exit=[EmitEvent(event=Shutdown(reason='OpenArm session component exited'))])))
    return actions+[bridge,move,validator,rviz,panel,vr_control,vr_operator]
