#!/usr/bin/env python3
"""Launch do CoppeliaSim + mapa + Nav2 (A* + DWB + suavização + segurança)."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    project_dir = Path(__file__).resolve().parent

    # Usa o mesmo ambiente virtual do projeto, quando disponível.
    venv_python = project_dir / ".venv" / "bin" / "python"
    python_exec = str(venv_python) if venv_python.exists() else "python3"

    bridge_file = project_dir / "robo_bridge.py"
    map_file = project_dir / "publicar_mapa.py"
    params_file = project_dir / "nav2_params.yaml"
    bt_file = project_dir / "navigate_to_pose_smooth.xml"
    bt_through_file = project_dir / "navigate_through_poses_smooth.xml"

    required_files = [bridge_file, map_file, params_file, bt_file, bt_through_file]
    missing = [str(path) for path in required_files if not path.is_file()]
    if missing:
        raise RuntimeError(
            "Arquivos necessários ausentes na pasta do projeto:\n  - "
            + "\n  - ".join(missing)
        )

    # Todos os comandos do Nav2 seguem esta cadeia:
    # controller/behavior -> cmd_vel_nav -> velocity_smoother
    # -> cmd_vel_smoothed -> collision_monitor -> /cmd_vel -> robo_bridge.
    nav2_nodes = [
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=[str(params_file)],
        ),
        Node(
            package="nav2_smoother",
            executable="smoother_server",
            name="smoother_server",
            output="screen",
            parameters=[str(params_file)],
        ),
        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            output="screen",
            parameters=[str(params_file)],
            remappings=[("cmd_vel", "cmd_vel_nav")],
        ),
        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            output="screen",
            parameters=[str(params_file)],
            remappings=[("cmd_vel", "cmd_vel_nav")],
        ),
        Node(
            package="nav2_velocity_smoother",
            executable="velocity_smoother",
            name="velocity_smoother",
            output="screen",
            parameters=[str(params_file)],
            remappings=[("cmd_vel", "cmd_vel_nav")],
        ),
        Node(
            package="nav2_collision_monitor",
            executable="collision_monitor",
            name="collision_monitor",
            output="screen",
            parameters=[str(params_file)],
        ),
        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            parameters=[
                str(params_file),
                {
                    "default_nav_to_pose_bt_xml": str(bt_file),
                    "default_nav_through_poses_bt_xml": str(bt_through_file),
                },
            ],
            remappings=[
                ("navigate_to_pose", "navigate_to_pose_nav"),
            ],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[
                {
                    "use_sim_time": False,
                    "autostart": True,
                    "bond_timeout": 10.0,
                    "node_names": [
                        "controller_server",
                        "smoother_server",
                        "planner_server",
                        "behavior_server",
                        "velocity_smoother",
                        "collision_monitor",
                        "bt_navigator",
                    ],
                }
            ],
        ),
    ]

    return LaunchDescription(
        [
            # Primeiro sobe a ponte, que inicia/zera a simulação e publica TF/odom/sensores.
            ExecuteProcess(
                cmd=[python_exec, str(bridge_file)],
                name="robo_bridge",
                output="screen",
            ),
            # O mapa é publicado com QoS transient-local.
            ExecuteProcess(
                cmd=[python_exec, str(map_file)],
                name="publicar_mapa",
                output="screen",
            ),
            # Dá tempo para a ponte e o mapa começarem antes da configuração dos costmaps.
            TimerAction(
                period=2.0,
                actions=[
                    *nav2_nodes,
                    ExecuteProcess(
                        cmd=[
                            python_exec,
                            str(project_dir / "registrador_trajetorias.py"),
                        ],
                        name="registrador_trajetorias",
                        output="screen",
                    ),
                ],
            ),
        ]
    )


if __name__ == "__main__":
    # O arquivo é destinado a `ros2 launch`; este bloco apenas permite checagem sintática.
    pass
