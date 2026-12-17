"""Launch único de Sprint 4 para simulación y robot real."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def build_nodes(context):
    entorno = LaunchConfiguration('entorno').perform(context)
    modo = LaunchConfiguration('modo').perform(context)
    namespace = LaunchConfiguration('namespace').perform(context).strip('/')
    robot_id = int(LaunchConfiguration('robot_id').perform(context))
    armed = LaunchConfiguration('arm').perform(context).lower() == 'true'
    use_sim_time = entorno == 'sim'
    pkg = get_package_share_directory('eurobot_gazebo')
    actions = []

    if entorno not in ('sim', 'real'):
        raise RuntimeError("entorno debe ser 'sim' o 'real'")
    if modo not in ('odometria', 'vision'):
        raise RuntimeError("modo debe ser 'odometria' o 'vision'")
    if not namespace:
        raise RuntimeError('namespace no puede estar vacío')

    if use_sim_time:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                pkg + '/launch/eurobot_world.launch.py'),
            launch_arguments={
                'aruco': str(robot_id),
                'namespace': namespace,
                'gui': LaunchConfiguration('gui'),
            }.items()))

    if modo == 'odometria':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                pkg + '/launch/navigation.launch.py'),
            launch_arguments={
                'use_sim_time': str(use_sim_time).lower(),
                'localization': str(use_sim_time).lower(),
                'namespace': namespace,
                'map': pkg + '/maps/eurobot.yaml',
                'params_file': pkg + '/config/nav2_params.yaml',
                'cmd_vel_topic': '/' + namespace + '/cmd_vel',
                'odom_topic': '/' + namespace + '/odom',
                'rviz': LaunchConfiguration('gui'),
            }.items()))
        actions.append(Node(
            package='eurobot_gazebo', executable='navegacion_odometria',
            name='sprint4_navegacion_odometria', output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'armed': armed}],
        ))
    else:
        actions.append(Node(
            package='eurobot_gazebo', executable='detect_aruco_cenital',
            name='detector_aruco_cenital', output='screen',
            parameters=[{
                'robot_id': robot_id,
                'image_topic': LaunchConfiguration('camera_topic'),
                'front_edge': ParameterValue(
                    LaunchConfiguration('front_edge'), value_type=int),
                'use_sim_time': use_sim_time,
            }],
        ))
        actions.append(Node(
            package='eurobot_gazebo', executable='navegacion_visual_real_suave',
            namespace='/' + namespace, name='sprint4_navegacion_visual',
            output='screen', parameters=[{
                'robot_id': robot_id,
                'cmd_vel_topic': '/' + namespace + '/cmd_vel',
                'armed': armed,
                'use_sim_time': use_sim_time,
            }],
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('entorno', default_value='sim',
                              choices=['sim', 'real'], description='sim o real'),
        DeclareLaunchArgument('modo', default_value='vision',
                              choices=['odometria', 'vision'],
                              description='odometria o vision'),
        DeclareLaunchArgument('namespace', default_value='robot3'),
        DeclareLaunchArgument('robot_id', default_value='59',
                              choices=[str(i) for i in range(51, 60)]),
        DeclareLaunchArgument('camera_topic', default_value='/overhead_camera/image_raw'),
        DeclareLaunchArgument('front_edge', default_value='3'),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('arm', default_value='false',
                              choices=['true', 'false'],
                              description='Arma explícitamente el controlador de movimiento'),
        OpaqueFunction(function=build_nodes),
    ])
