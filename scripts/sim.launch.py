import os
from pathlib import Path
import xacro
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, EmitEvent
from launch.substitutions import LaunchConfiguration
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node

def generate_launch_description():
    root=Path(__file__).resolve().parents[1]
    simdev=Path(os.environ.get('SIM_DEV_ROOT',root.parent))
    model=simdev/'RM2027-RV/src/rv_systems/urdf/26_sentry_tunnel.urdf.xacro'
    urdf=xacro.process_file(str(model)).toxml()
    process=ExecuteProcess(cmd=[str(root/'build/sentry_sim'),'--ros-args','-p','use_sim_time:=true',
                            '-p',f'config:={root}/build/sentry_sim.yaml',
                            '-p',['detector:=',LaunchConfiguration('detector')],
                            '-r','/tf:=/sim/vision/tf','-r','/tf_static:=/sim/vision/tf_static'],
                       cwd=str(root),output='screen')
    return LaunchDescription([
        DeclareLaunchArgument("detector", default_value="traditional", choices=["traditional", "yolo"]),
        Node(package='robot_state_publisher',executable='robot_state_publisher',name='test_rv_robot_state',
             parameters=[{'robot_description':urdf,'use_sim_time':True,'publish_frequency':100.}],
             remappings=[('/tf','/sim/vision/tf'),('/tf_static','/sim/vision/tf_static')]),
        process,
        RegisterEventHandler(OnProcessExit(target_action=process, on_exit=[EmitEvent(event=Shutdown(reason='TEST-RV exited'))]))])
