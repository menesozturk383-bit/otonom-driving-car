from launch import LaunchDescription
from launch_ros.actions import Node

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node
from launch.actions import SetEnvironmentVariable
import subprocess

def generate_launch_description():
    project_dir = "eo_sim"
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_eosim_path = get_package_share_directory('eo_sim')


    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args':PathJoinSubstitution([
            pkg_eosim_path,
            'worlds',
          'world.sdf'
        ])}.items(),
    )

    sdf_file  =  os.path.join(pkg_eosim_path, 'models', 'car', 'model.sdf')
    with open(sdf_file, 'r') as infp:
            robot_desc = infp.read()

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='both',
        parameters=[
            {'use_sim_time': True},
            {'robot_description': robot_desc},
        ]
    )

    bridge = Node(
    
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': os.path.join(pkg_eosim_path, 'config', 'ros_gz_bridge.yaml'),
            'qos_overrides./tf_static.publisher.durability': 'transient_local',
        }],
        output='screen'
    )
 
    # RViz
    # rviz = Node(
    #     package='rviz2',
    #     executable='rviz2',
    #     #arguments=['-d', os.path.join(pkg_ros_gz_sim_demos, 'rviz', 'camera.rviz')],
    #     #condition=IfCondition(LaunchConfiguration('rviz'))
    # )


    image_view = Node(package="rqt_image_view",
                      executable  ="rqt_image_view",
                      arguments=["/lane_debug_image"])
    
    image_view_2 = Node(package="rqt_image_view",
                      executable  ="rqt_image_view",
                      arguments=["/front_camera_serit"])

    
    control = Node(package='eo_sim',
         namespace='eo_sim',
         executable='control',
    )
 
    # line_detection = Node(package='eo_sim',
    #      namespace='eo_sim',
    #      executable='line_detection',
    #)
    # klavyekontrol = Node(package='eosim',
    #     namespace='eosim',
    #     executable='klavyekontrol',
       
    #     )
        
    # levha_tespit = Node(package='eosim',
    #     namespace='eosim',
    #     executable='levha_tespit',
       
    #     )
        
    # serittespit = Node(package='eosim',
    #     namespace='eosim',
    #     executable='serittespit',
       
    #     )
    
    # yol_ortalama = Node(package='eo_sim',
    #        namespace='eo_sim',
    #        executable='yol_ortalama',
       
    #       )
    
    # ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 1 map my_frame 

    # tf =  Node(package="tf2_ros",executable="static_transform_publisher",arguments=["0 0 0 0 0 0 1 map chasis"])
    if 'IGN_GAZEBO_RESOURCE_PATH' in os.environ:
        model_path =  os.environ['IGN_GAZEBO_RESOURCE_PATH'] + ':' + pkg_eosim_path
                      #os.environ["GAZEBO_MODEL_PATH"] = gazebo_models_path
    else:
        model_path =  pkg_eosim_path
    
    # Klavye kontrol node'u için ayrı bir terminal başlatmak
    # subprocess.Popen(['gnome-terminal', '--', 'ros2', 'run', 'eo_sim', 'klavyekontrol'])   
    return LaunchDescription([
        SetEnvironmentVariable(name='GAZEBO_MODEL_PATH', value=model_path),
        gz_sim,bridge,
         robot_state_publisher,
       image_view,
       # control kapali,
      image_view_2 

       #klavyekontrol,serittespit,levha_tespit,
       #DeclareLaunchArgument('rviz', default_value='true',
        #                      description='Open RViz.'),rviz        
    ])
 