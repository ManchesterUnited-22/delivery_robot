import atexit
import os
import shutil
import sys
import tempfile

from ament_index_python.packages import (
    get_package_share_directory
)

from launch import LaunchDescription

from launch.actions import (
    ExecuteProcess,
    RegisterEventHandler,
    TimerAction,
    LogInfo,
    EmitEvent
)

from launch.event_handlers import OnProcessExit
from launch.events import Shutdown

from launch_ros.actions import Node

from delivery_robot.campus import (
    WORLD,
    START,
    create_world
)


def generate_launch_description():

    # =====================================================
    # PACKAGE PATH
    # =====================================================

    package_dir = get_package_share_directory(
        "delivery_robot"
    )

    robot_file = os.path.join(
        package_dir,
        "models",
        "delivery_robot",
        "delivery_robot.sdf"
    )

    # =====================================================
    # GENERATE CAMPUS WORLD
    # =====================================================

    directory = tempfile.mkdtemp(
        prefix="delivery_campus_"
    )

    atexit.register(
        shutil.rmtree,
        directory,
        ignore_errors=True
    )

    world_file = create_world(directory)

    # =====================================================
    # GAZEBO SIM
    # =====================================================

    gz = ExecuteProcess(
        cmd=[
            "gz",
            "sim",
            "-r",
            world_file
        ],
        output="screen"
    )

    # =====================================================
    # SPAWN ROBOT
    # =====================================================

    spawn = Node(
        package="ros_gz_sim",
        executable="create",

        arguments=[
            "-world", WORLD,
            "-name", "delivery_robot",
            "-file", robot_file,

            "-x", str(START[0]),
            "-y", str(START[1]),
            "-z", "0.2",
            "-Y", "0.0"
        ],

        output="screen"
    )

    # =====================================================
    # CLOCK BRIDGE
    # =====================================================

    clock = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",

        arguments=[
            f"/world/{WORLD}/clock"
            "@rosgraph_msgs/msg/Clock"
            "[gz.msgs.Clock"
        ],

        remappings=[
            (
                f"/world/{WORLD}/clock",
                "/clock"
            )
        ],

        output="screen"
    )

    # =====================================================
    # SENSOR BRIDGES
    # =====================================================

    topics = [

        "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",

        "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",

        "/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",

        "/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",

        "/gps@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat",

        "/model/delivery_robot/odometry"
        "@nav_msgs/msg/Odometry[gz.msgs.Odometry",

    ]

    bridges = [

        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=[item],
            output="screen"
        )

        for item in topics
    ]

    # =====================================================
    # GLOBAL PATH PLANNER - A STAR
    # =====================================================

    a_star = Node(
        package="delivery_robot",
        executable="a_star_node",

        parameters=[
            {
                "use_sim_time": True
            }
        ],

        output="screen"
    )

    # =====================================================
    # LOCAL PATH PLANNER - DWA
    # =====================================================

    dwa = Node(
        package="delivery_robot",
        executable="dwa_node",

        parameters=[
            {
                "use_sim_time": True
            }
        ],

        output="screen"
    )

    # =====================================================
    # MISSION CONTROLLER
    # =====================================================

    mission = ExecuteProcess(
        cmd=[
            sys.executable,
            "-m",
            "delivery_robot.mission_node",
            "--ros-args",
            "-p",
            "use_sim_time:=true"
        ],

        output="screen"
    )

    # =====================================================
    # START AFTER SUCCESSFUL ROBOT SPAWN
    # =====================================================

    def after_spawn(event, context):

        if event.returncode != 0:

            return [

                LogInfo(
                    msg="Spawn robot that bai"
                ),

                EmitEvent(
                    event=Shutdown(
                        reason="Spawn failed"
                    )
                )

            ]

        return [

            TimerAction(
                period=3.0,

                actions=[
                    a_star,
                    dwa,
                    mission
                ]
            )

        ]

    # =====================================================
    # LAUNCH DESCRIPTION
    # =====================================================

    return LaunchDescription([

        gz,

        clock,

        *bridges,

        RegisterEventHandler(
            OnProcessExit(
                target_action=spawn,
                on_exit=after_spawn
            )
        ),

        spawn

    ])