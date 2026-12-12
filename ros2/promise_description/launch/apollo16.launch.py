"""PROMISE in an Apollo 16 lunar world (Gazebo Classic 11 + ROS 2 Jazzy).

Loads an apollo16_worlds world with its sun/earth ephemeris, frame provider and lunar lighting, and spawns PROMISE
(urdf/promise.gazebo_classic.urdf.xacro) with this package's controllers, cmd_vel adapter, lidar filter and RViz
view. PROMISE's visuals use the worlds' physically lit rover shader material with the NASA model's colours.

Needs a workspace that builds and runs the Apollo 16 worlds (apollo16_worlds and the packages its own launch files
use), on top of Gazebo Classic, gazebo_ros_pkgs and gazebo_ros2_control; see the README.

    ros2 launch promise_description apollo16.launch.py                      # Apollo16-Origin, 2048 DEM
    ros2 launch promise_description apollo16.launch.py site:=SiteAA resolution:=4096
"""
import json,os,re,shutil,subprocess,tempfile,xml.etree.ElementTree as ET
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,ExecuteProcess,OpaqueFunction,RegisterEventHandler,SetEnvironmentVariable,TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def lunar_lit_sdf(share,description):
    """PROMISE as SDF, with every visual on the Apollo 16 worlds' physically lit rover shader and its own NASA colour.

    The worlds light the scene with real solar irradiance (sunIntensity ~1361 W/m^2) and a camera exposure to match,
    so plain Collada materials render saturated white. URDF <gazebo> extensions apply one material to every visual of
    a link, so the materials are set here on the converted SDF instead.
    """
    colours=json.loads((share/'config/visual_colours.json').read_text())
    with tempfile.NamedTemporaryFile('w',suffix='.urdf',delete=False) as f:f.write(description)
    # Gazebo Classic's gz (next to gzserver), not ROS's gz-tools for modern Gazebo. It prints the model, then aborts in
    # a static destructor on Ubuntu 24.04 builds of Gazebo 11.15.1, so keep stdout and ignore the exit code.
    gz=str(Path(shutil.which('gzserver')).parent/'gz')
    sdf=subprocess.run(['stdbuf','-o0',gz,'sdf','-p',f.name],capture_output=True,text=True).stdout
    model=ET.fromstring(sdf[sdf.index('<sdf'):])
    for visual in model.iter('visual'):
        uri=visual.find('geometry/mesh/uri')
        if uri is None:continue
        rgb,emissive=colours[Path(uri.text).stem]
        material=ET.SubElement(visual,'material');ET.SubElement(ET.SubElement(material,'script'),'name').text='krex2'
        for tag,value in [('ambient',rgb),('diffuse',rgb),('specular','0.08 0.08 0.08 1')]+([('emissive',rgb)] if emissive else []):
            ET.SubElement(material,tag).text=value
    # Exposure for the real solar irradiance, as the worlds' GUI camera uses; without it the camera images saturate.
    # The plugin must precede libgazebo_ros_camera.so in the sensor.
    for sensor in model.iter('sensor'):
        if sensor.get('type')!='camera':continue
        sim=ET.Element('plugin',name=sensor.get('name')+'_camera_sim',filename='libIRGCameraSimSensorPlugin.so')
        for tag,value in [('topic_uid',sensor.get('name')),('exposure','0.0007'),('energy_conversion','100.18'),('gamma','1.0')]:
            ET.SubElement(sim,tag).text=value
        sensor.insert(list(sensor).index(sensor.find('plugin')),sim)
    path=Path(tempfile.gettempdir())/'promise_apollo16.sdf';path.write_text(ET.tostring(model,encoding='unicode'));return path


def follow_world(world):
    """Copy of the Apollo 16 world whose gzclient camera follows PROMISE from ahead and to its left.

    The Apollo 16 worlds are set on 1972-04-22, with a low morning sun in the east (+x); from this side the camera
    looks down-sun at the lit side of the rover instead of at its silhouette.
    """
    text=world.read_text()
    camera=("<camera name='user_camera'><pose>6.5 4.0 3.8 0 0.33 -2.59</pose><view_controller>orbit</view_controller>"
            "<projection_type>perspective</projection_type><track_visual><name>promise</name><static>false</static>"
            "<use_model_frame>true</use_model_frame><xyz>6.5 4.0 2.8</xyz><inherit_yaw>true</inherit_yaw>"
            "<min_dist>3</min_dist><max_dist>12</max_dist></track_visual></camera>")
    text=re.sub(r"<camera name='user_camera'>.*?</camera>",camera,text,count=1,flags=re.S)
    path=Path(tempfile.gettempdir())/('promise_'+world.name);path.write_text(text);return path


def setup(context):
    share=Path(get_package_share_directory('promise_description'))
    worlds=Path(get_package_share_directory('apollo16_worlds'))
    site,resolution=LaunchConfiguration('site').perform(context),LaunchConfiguration('resolution').perform(context)
    world=worlds/'worlds'/f'Apollo16-{site}-tiles-{resolution}.world'
    if LaunchConfiguration('follow').perform(context)=='true':world=follow_world(world)
    ephemeris=worlds/'config'/f'Apollo16-{site}-frame_provider_config_file.yaml'
    description=xacro.process_file(str(share/'urdf/promise.gazebo_classic.urdf.xacro')).toxml()
    sim={'use_sim_time':True}
    # gzserver is started directly (not through gazebo_ros), so the mesh path must be on GAZEBO_MODEL_PATH, and the
    # rmagine system plugin must be loaded for the world's embree map plugin.
    model_path=os.pathsep.join([str(share.parent),os.environ.get('GAZEBO_MODEL_PATH','')])
    server=ExecuteProcess(cmd=['gzserver','--verbose',str(world),'-s','libgazebo_ros_init.so','-s','libgazebo_ros_factory.so',
                               '-s','libgazebo_ros_force_system.so','-s','librmagine_embree_sensors_gzregister.so'],output='screen',
                          additional_env={'GAZEBO_MODEL_PATH':model_path})
    client=ExecuteProcess(cmd=['gzclient','--verbose'],output='screen',additional_env={'GAZEBO_MODEL_PATH':model_path},
                          condition=IfCondition(LaunchConfiguration('gui')))
    rsp=Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[{'robot_description':description,**sim}])
    pose=sum(([f'-{k}',LaunchConfiguration(k).perform(context)] for k in ('x','y','z','Y')),[])
    # Delay the spawn (spawn_delay), so the 80 m heightmap and tiles finish loading first.
    spawn=Node(package='gazebo_ros',executable='spawn_entity.py',output='screen',
               arguments=['-file',str(lunar_lit_sdf(share,description)),'-entity','promise','-timeout','240',*pose])
    controllers=Node(package='controller_manager',executable='spawner',arguments=['joint_state_broadcaster','wheel_controller',
                     'steering_controller','mast_controller','--controller-manager-timeout','120','--switch-timeout','60'])
    return [
        server,client,rsp,TimerAction(period=LaunchConfiguration('spawn_delay'),actions=[spawn]),
        RegisterEventHandler(OnProcessExit(target_action=spawn,on_exit=[controllers])),
        # Ephemeris frames for the sun and earth models (IRGCelestialBodyPlugin) and the lunar shader parameters.
        Node(package='irg_frame_provider',executable='irg_frame_provider',namespace='promise',arguments=[str(ephemeris)],
             ros_arguments=['--log-level','warn'],parameters=[sim],output='both'),
        Node(package='irg_tools',executable='global_params',name='global_params',parameters=[sim,{'link_tracks.load_image':
             str(worlds/'models/irg_skeleton/dem/materials/textures/white.png')}],output='both'),
        Node(package='irg_gazebo_tools',executable='ephemeris_shader_param_publisher.py',parameters=[sim],output='both'),
        # The world's GlobalShaderParam plugin caches shader parameters while gzserver starts; rebuild the cache once loaded.
        TimerAction(period=60.0,actions=[ExecuteProcess(cmd=['ros2','topic','pub','-1','/gazebo/global_shader_param',
            'irg_gazebo_plugins/ShaderParamUpdate','{ shader_type: 0, param_name: "", param_value: 0 }'],output='both')]),
        Node(package='promise_description',executable='drive.py',parameters=[sim]),
        Node(package='promise_description',executable='lidar_filter.py',parameters=[{**sim,'profile':str(share/'config/os1_rev8_profile.json'),'reliable':True}]),
        Node(package='rviz2',executable='rviz2',arguments=['-d',str(share/'config/promise.rviz')],parameters=[sim],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    args=[('site','Origin','Apollo 16 site: Origin or SiteAA'),('resolution','2048','DEM resolution: 2048, 4096 or 8192'),
          ('gui','true','Start gzclient'),('rviz','true','Start RViz with config/promise.rviz'),
          ('x','0.0','Spawn x [m]'),('y','0.0','Spawn y [m]'),('z','1.5','Spawn height of base_link [m], above the terrain'),
          ('Y','0.0','Spawn yaw [rad]'),('spawn_delay','5.0','Seconds to wait before spawning the rover'),
          ('follow','true','Start the gzclient camera next to PROMISE and follow it')]
    return LaunchDescription([*(DeclareLaunchArgument(n,default_value=d,description=t) for n,d,t in args),
        # The Moon DEM's GDAL projection is not an Earth datum; PROJ refuses the conversion unless told to ignore that.
        SetEnvironmentVariable('PROJ_IGNORE_CELESTIAL_BODY','YES'),OpaqueFunction(function=setup)])
