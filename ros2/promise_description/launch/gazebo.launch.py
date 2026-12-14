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
    gz_share=Path(get_package_share_directory('ros_gz_sim'))
    description=xacro.process_file(str(share/'urdf/promise.gazebo.urdf.xacro')).toxml()
    gz_args=DeclareLaunchArgument('gz_args',default_value='-r '+str(share/'worlds/moon.sdf')+' --gui-config '+str(share/'config/gazebo_gui.config'))
    gazebo=IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gz_share/'launch/gz_sim.launch.py')),launch_arguments={'gz_args':LaunchConfiguration('gz_args')}.items())
    rsp=Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[{'robot_description':description,'use_sim_time':True}])
    spawn=Node(package='ros_gz_sim',executable='create',arguments=['-topic','robot_description','-name','promise','-z','0.92'],output='screen')
    # One spawner, so activation requests queue instead of racing while Gazebo loads sensors.
    controllers=[Node(package='controller_manager',executable='spawner',arguments=['joint_state_broadcaster','wheel_controller','steering_controller','mast_controller','--controller-manager-timeout','120','--switch-timeout','60'])]
    bridge=Node(package='ros_gz_bridge',executable='parameter_bridge',parameters=[{'config_file':str(share/'config/bridge.yaml'),'use_sim_time':True}])
    drive=Node(package='promise_description',executable='drive.py',parameters=[{'use_sim_time':True}])
    info=Node(package='promise_description',executable='stereo_info.py',parameters=[{'use_sim_time':True}])
    lidar_filter=Node(package='promise_description',executable='lidar_filter.py',parameters=[{'use_sim_time':True,'profile':str(share/'config/os1_rev8_profile.json')}])
    # Robot model, filtered OS1 cloud and the stereo_left image, in base_link (no odometry is published).
    rviz_arg=DeclareLaunchArgument('rviz',default_value='true',description='Start RViz with config/promise.rviz')
    rviz=Node(package='rviz2',executable='rviz2',arguments=['-d',str(share/'config/promise.rviz')],parameters=[{'use_sim_time':True}],condition=IfCondition(LaunchConfiguration('rviz')))
    # Gazebo rewrites package:// mesh URIs to model://, resolved against this path.
    resources=AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH',str(share.parent))
    return LaunchDescription([rviz_arg,gz_args,resources,gazebo,rsp,bridge,spawn,RegisterEventHandler(OnProcessExit(target_action=spawn,on_exit=controllers)),drive,info,lidar_filter,rviz])
