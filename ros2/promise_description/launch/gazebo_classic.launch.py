"""ROS 2 Jazzy + Gazebo Classic 11: the same rover, controllers, topics and RViz view as gazebo.launch.py.

Needs Gazebo Classic 11, gazebo_ros_pkgs (ros2 branch) and gazebo_ros2_control built and sourced; see the README.
"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable,DeclareLaunchArgument,IncludeLaunchDescription,RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    share=Path(get_package_share_directory('promise_description'))
    gazebo_ros=Path(get_package_share_directory('gazebo_ros'))
    description=xacro.process_file(str(share/'urdf/promise.gazebo_classic.urdf.xacro')).toxml()
    gui_arg=DeclareLaunchArgument('gui',default_value='true',description='Start the gzclient window')
    gazebo=IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gazebo_ros/'launch/gazebo.launch.py')),launch_arguments={'world':str(share/'worlds/moon_classic.world'),'gui':LaunchConfiguration('gui')}.items())
    rsp=Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[{'robot_description':description,'use_sim_time':True}])
    spawn=Node(package='gazebo_ros',executable='spawn_entity.py',arguments=['-topic','robot_description','-entity','promise','-z','0.92','-timeout','240'],output='screen')
    # One spawner, so activation requests queue instead of racing while Gazebo loads sensors.
    controllers=[Node(package='controller_manager',executable='spawner',arguments=['joint_state_broadcaster','wheel_controller','steering_controller','mast_controller','--controller-manager-timeout','120','--switch-timeout','60'])]
    drive=Node(package='promise_description',executable='drive.py',parameters=[{'use_sim_time':True}])
    lidar_filter=Node(package='promise_description',executable='lidar_filter.py',parameters=[{'use_sim_time':True,'profile':str(share/'config/os1_rev8_profile.json'),'reliable':True}])
    rviz_arg=DeclareLaunchArgument('rviz',default_value='true',description='Start RViz with config/promise.rviz')
    rviz=Node(package='rviz2',executable='rviz2',arguments=['-d',str(share/'config/promise.rviz')],parameters=[{'use_sim_time':True}],condition=IfCondition(LaunchConfiguration('rviz')))
    # Gazebo rewrites package:// mesh URIs to model://, resolved against this path.
    resources=AppendEnvironmentVariable('GAZEBO_MODEL_PATH',str(share.parent))
    return LaunchDescription([gui_arg,rviz_arg,resources,gazebo,rsp,spawn,RegisterEventHandler(OnProcessExit(target_action=spawn,on_exit=controllers)),drive,lidar_filter,rviz])
