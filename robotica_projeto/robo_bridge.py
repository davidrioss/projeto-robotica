#!/usr/bin/env python3
"""Ponte ROS 2 <-> CoppeliaSim para o robô diferencial do projeto.

Geometria mantida do cenário:
- Chassi: /Cuboid; frente física no eixo local -X.
- Centro do eixo: (+0.02325, 0, -0.03397) em relação ao /Cuboid.
- Rodas: raio 0.0375 m; entre-eixos 0.235 m.
- Sensores ultrassônicos: detecção pelo +Z local do sensor.

O base_link ROS fica no centro do eixo, com +X para frente e +Y para a esquerda.
"""

from __future__ import annotations

import math
import threading
import time
from typing import Iterable

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Range
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from coppeliasim_zmqremoteapi_client import RemoteAPIClient


# Geometria confirmada no cenário
ROBOT_BASE_PATH = "/Cuboid"
MOTOR_RIGHT_PATH = "/MOTOR_DIREITO"
MOTOR_LEFT_PATH = "/MOTOR_ESQUERDO"

SENSOR_PATHS = {
    "meio": "/SENSOR_MEIO",
    "direito": "/SENSOR_DIREITO",
    "diag_direito": "/SENSOR_DIAG_DIREITO",
    "esquerdo": "/SENSOR_ESQUERDO",
    "diag_esquerdo": "/SENSOR_DIAG_ESQUERDO",
}

WHEEL_RADIUS = 0.0375
WHEEL_BASE = 0.235
AXLE_CENTER_OFFSET_COPPELIA = (0.02325, 0.0, -0.03397)

RIGHT_MOTOR_SIGN = 1.0
LEFT_MOTOR_SIGN = 1.0

# Sincronizados com nav2_params.yaml reconstruído
MAX_LINEAR_SPEED = 0.12
MAX_ANGULAR_SPEED = 0.25
MAX_WHEEL_ANGULAR_SPEED = 18.0
MOTOR_MAX_FORCE = 2.5
COMMAND_TIMEOUT = 0.50

SENSOR_MIN_RANGE = 0.10
SENSOR_MAX_RANGE = 0.40
SENSOR_FOV = 0.20

LOOP_RATE_HZ = 20.0
ODOM_QOS_DEPTH = 20
SENSOR_QOS_DEPTH = 10


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_from_yaw(yaw: float) -> tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def rotate_vector_by_quaternion(
    quaternion_xyzw: Iterable[float], vector: Iterable[float]
) -> tuple[float, float, float]:
    """Rotaciona um vetor por um quaternion Coppelia [x,y,z,w]."""
    qx, qy, qz, qw = (float(v) for v in quaternion_xyzw)
    vx, vy, vz = (float(v) for v in vector)

    norm = math.sqrt(qx*qx + qy*qy + qz*qz + qw*qw)
    if norm < 1e-12:
        raise ValueError("Quaternion nulo retornado pelo CoppeliaSim")
    qx, qy, qz, qw = qx/norm, qy/norm, qz/norm, qw/norm

    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)

    return (
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    )


class RoboBridge(Node):
    def __init__(self) -> None:
        super().__init__("robo_bridge")

        # O callback de comando fica em grupo separado do timer que faz chamadas
        # remotas. Assim, uma leitura lenta do Coppelia não bloqueia /cmd_vel.
        self.command_group = MutuallyExclusiveCallbackGroup()
        self.simulation_group = MutuallyExclusiveCallbackGroup()
        self.command_lock = threading.Lock()

        self.client = RemoteAPIClient()
        self.sim = self.client.require("sim")

        self.base = self._get_required_object(ROBOT_BASE_PATH)
        self.motor_d = self._get_required_object(MOTOR_RIGHT_PATH)
        self.motor_e = self._get_required_object(MOTOR_LEFT_PATH)
        self.sensor_handles = {
            name: self._get_required_object(path)
            for name, path in SENSOR_PATHS.items()
        }

        # Evita que velocidades gravadas no arquivo da cena causem um tranco.
        self._set_wheels(0.0, 0.0)
        sim_state = self.sim.getSimulationState()
        if sim_state == self.sim.simulation_stopped:
            self.sim.startSimulation()
        elif (
            hasattr(self.sim, "simulation_paused")
            and sim_state == self.sim.simulation_paused
        ):
            self.sim.resumeSimulation()
        self._set_wheels(0.0, 0.0)

        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.last_cmd_monotonic = time.monotonic()

        self.last_pose: tuple[float, float, float] | None = None
        self.last_sim_time: float | None = None
        self.last_loop_monotonic: float | None = None
        self.loop_duration_ema = 0.0
        self.loop_warning_last = 0.0
        self.sensor_warning_last = 0.0

        self.pub_odom = self.create_publisher(Odometry, "/odom", ODOM_QOS_DEPTH)
        self.pub_sensors = {
            name: self.create_publisher(Range, f"/sensors/{name}", SENSOR_QOS_DEPTH)
            for name in SENSOR_PATHS
        }

        self.tf_static = StaticTransformBroadcaster(self)
        self.tf_dynamic = TransformBroadcaster(self)
        self._publish_static_transforms()

        self.sub_cmd = self.create_subscription(
            Twist,
            "/cmd_vel",
            self.cmd_callback,
            10,
            callback_group=self.command_group,
        )
        self.timer = self.create_timer(
            1.0 / LOOP_RATE_HZ,
            self.update_loop,
            callback_group=self.simulation_group,
        )

        self.get_logger().info(
            "RoboBridge pronta: executor multithread; "
            f"loop={LOOP_RATE_HZ:.1f} Hz, raio={WHEEL_RADIUS:.4f} m, "
            f"entre-eixos={WHEEL_BASE:.3f} m, 5 sensores."
        )

    def _get_required_object(self, path: str) -> int:
        try:
            return int(self.sim.getObject(path))
        except Exception as exc:
            raise RuntimeError(
                f"Objeto {path} não encontrado no CoppeliaSim. "
                "Confira o alias no cenário."
            ) from exc

    def _set_wheels(self, right: float, left: float) -> None:
        self.sim.setJointTargetForce(self.motor_d, MOTOR_MAX_FORCE)
        self.sim.setJointTargetForce(self.motor_e, MOTOR_MAX_FORCE)
        self.sim.setJointTargetVelocity(self.motor_d, float(right))
        self.sim.setJointTargetVelocity(self.motor_e, float(left))

    def _publish_static_transforms(self) -> None:
        transforms: list[TransformStamped] = []

        # O cenário já fornece as coordenadas do mapa; não há AMCL neste projeto.
        map_odom = TransformStamped()
        map_odom.header.stamp = self.get_clock().now().to_msg()
        map_odom.header.frame_id = "map"
        map_odom.child_frame_id = "odom"
        map_odom.transform.rotation.w = 1.0
        transforms.append(map_odom)

        axle_x, axle_y, axle_z = AXLE_CENTER_OFFSET_COPPELIA

        for name, handle in self.sensor_handles.items():
            pos = self.sim.getObjectPosition(handle, self.base)
            quat = self.sim.getObjectQuaternion(handle, self.base)

            sensor_x = -(float(pos[0]) - axle_x)
            sensor_y = -(float(pos[1]) - axle_y)
            sensor_z = float(pos[2]) - axle_z

            beam_coppelia = rotate_vector_by_quaternion(
                quat, (0.0, 0.0, 1.0)
            )
            beam_ros_x = -beam_coppelia[0]
            beam_ros_y = -beam_coppelia[1]
            if math.hypot(beam_ros_x, beam_ros_y) < 1e-6:
                raise RuntimeError(
                    f"Sensor {name} não possui direção de detecção planar válida"
                )

            sensor_yaw = math.atan2(beam_ros_y, beam_ros_x)
            q = quaternion_from_yaw(sensor_yaw)

            tf_sensor = TransformStamped()
            tf_sensor.header.stamp = self.get_clock().now().to_msg()
            tf_sensor.header.frame_id = "base_link"
            tf_sensor.child_frame_id = f"sensor_{name}"
            tf_sensor.transform.translation.x = sensor_x
            tf_sensor.transform.translation.y = sensor_y
            tf_sensor.transform.translation.z = sensor_z
            (
                tf_sensor.transform.rotation.x,
                tf_sensor.transform.rotation.y,
                tf_sensor.transform.rotation.z,
                tf_sensor.transform.rotation.w,
            ) = q
            transforms.append(tf_sensor)

        self.tf_static.sendTransform(transforms)

    def cmd_callback(self, msg: Twist) -> None:
        v = float(msg.linear.x)
        w = float(msg.angular.z)
        if not math.isfinite(v) or not math.isfinite(w):
            v, w = 0.0, 0.0

        v = max(-MAX_LINEAR_SPEED, min(MAX_LINEAR_SPEED, v))
        w = max(-MAX_ANGULAR_SPEED, min(MAX_ANGULAR_SPEED, w))

        with self.command_lock:
            self.cmd_v = v
            self.cmd_w = w
            self.last_cmd_monotonic = time.monotonic()

    def _get_command(self) -> tuple[float, float]:
        with self.command_lock:
            age = time.monotonic() - self.last_cmd_monotonic
            if age > COMMAND_TIMEOUT:
                return 0.0, 0.0
            return self.cmd_v, self.cmd_w

    def _read_base_link_pose(self) -> tuple[float, float, float, float]:
        base_pos = self.sim.getObjectPosition(self.base, -1)
        base_quat = self.sim.getObjectQuaternion(self.base, -1)

        axle_offset_world = rotate_vector_by_quaternion(
            base_quat, AXLE_CENTER_OFFSET_COPPELIA
        )
        x = float(base_pos[0]) + axle_offset_world[0]
        y = float(base_pos[1]) + axle_offset_world[1]
        z = float(base_pos[2]) + axle_offset_world[2]

        forward_world = rotate_vector_by_quaternion(
            base_quat, (-1.0, 0.0, 0.0)
        )
        yaw = normalize_angle(
            math.atan2(forward_world[1], forward_world[0])
        )
        return x, y, z, yaw

    def _publish_odometry_and_tf(self) -> None:
        x, y, z, yaw = self._read_base_link_pose()
        sim_time = float(self.sim.getSimulationTime())

        vx = 0.0
        wz = 0.0
        if self.last_pose is not None and self.last_sim_time is not None:
            dt = sim_time - self.last_sim_time
            if 1e-4 < dt < 0.5:
                dx = x - self.last_pose[0]
                dy = y - self.last_pose[1]
                dyaw = normalize_angle(yaw - self.last_pose[2])
                vx = (dx * math.cos(yaw) + dy * math.sin(yaw)) / dt
                wz = dyaw / dt

        self.last_pose = (x, y, yaw)
        self.last_sim_time = sim_time

        # Timestamp obtido depois da chamada remota que leu a pose.
        stamp = self.get_clock().now().to_msg()
        q = quaternion_from_yaw(yaw)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = "odom"
        tf_msg.child_frame_id = "base_link"
        tf_msg.transform.translation.x = x
        tf_msg.transform.translation.y = y
        tf_msg.transform.translation.z = z
        (
            tf_msg.transform.rotation.x,
            tf_msg.transform.rotation.y,
            tf_msg.transform.rotation.z,
            tf_msg.transform.rotation.w,
        ) = q
        self.tf_dynamic.sendTransform(tf_msg)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.position.z = z
        (
            odom.pose.pose.orientation.x,
            odom.pose.pose.orientation.y,
            odom.pose.pose.orientation.z,
            odom.pose.pose.orientation.w,
        ) = q
        odom.twist.twist.linear.x = float(vx)
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.angular.z = float(wz)

        # Incerteza pequena, mas não nula, para odometria obtida da simulação.
        odom.pose.covariance[0] = 0.0025
        odom.pose.covariance[7] = 0.0025
        odom.pose.covariance[14] = 0.01
        odom.pose.covariance[21] = 0.01
        odom.pose.covariance[28] = 0.01
        odom.pose.covariance[35] = 0.01
        odom.twist.covariance[0] = 0.01
        odom.twist.covariance[7] = 0.01
        odom.twist.covariance[35] = 0.02
        self.pub_odom.publish(odom)

    def _publish_sensors(self) -> None:
        for name, handle in self.sensor_handles.items():
            result = self.sim.readProximitySensor(handle)
            detected = int(result[0]) > 0
            distance = float(result[1]) if detected else SENSOR_MAX_RANGE

            if not math.isfinite(distance):
                distance = SENSOR_MAX_RANGE

            # O timestamp é capturado após a leitura remota de CADA sensor,
            # evitando carimbar todos com o horário anterior às cinco chamadas.
            stamp = self.get_clock().now().to_msg()

            msg = Range()
            msg.header.stamp = stamp
            msg.header.frame_id = f"sensor_{name}"
            msg.radiation_type = Range.ULTRASOUND
            msg.field_of_view = SENSOR_FOV
            msg.min_range = SENSOR_MIN_RANGE
            msg.max_range = SENSOR_MAX_RANGE
            msg.range = max(
                SENSOR_MIN_RANGE,
                min(SENSOR_MAX_RANGE, distance),
            )
            msg.variance = 0.0004
            self.pub_sensors[name].publish(msg)

    def update_loop(self) -> None:
        loop_start = time.monotonic()

        try:
            v, w = self._get_command()

            # Cinemática diferencial: +X para frente e +Z anti-horário.
            right = RIGHT_MOTOR_SIGN * (
                v + 0.5 * WHEEL_BASE * w
            ) / WHEEL_RADIUS
            left = LEFT_MOTOR_SIGN * (
                v - 0.5 * WHEEL_BASE * w
            ) / WHEEL_RADIUS

            peak = max(abs(right), abs(left))
            if peak > MAX_WHEEL_ANGULAR_SPEED:
                scale = MAX_WHEEL_ANGULAR_SPEED / peak
                right *= scale
                left *= scale

            self._set_wheels(right, left)
            self._publish_odometry_and_tf()
            self._publish_sensors()

        except Exception as exc:
            # Falha de comunicação: estado seguro.
            try:
                self._set_wheels(0.0, 0.0)
            except Exception:
                pass
            self.get_logger().error(f"Falha na atualização da ponte: {exc}")

        finally:
            elapsed = time.monotonic() - loop_start
            if self.loop_duration_ema == 0.0:
                self.loop_duration_ema = elapsed
            else:
                self.loop_duration_ema = (
                    0.9 * self.loop_duration_ema + 0.1 * elapsed
                )

            now_mono = time.monotonic()
            if (
                self.loop_duration_ema > (1.0 / LOOP_RATE_HZ) * 0.8
                and now_mono - self.loop_warning_last > 5.0
            ):
                self.get_logger().warning(
                    "Ciclo da ponte lento: duração média "
                    f"{self.loop_duration_ema * 1000.0:.1f} ms "
                    f"(meta {(1000.0 / LOOP_RATE_HZ):.1f} ms)."
                )
                self.loop_warning_last = now_mono


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor(num_threads=2)

    try:
        node = RoboBridge()
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            try:
                node._set_wheels(0.0, 0.0)
            except Exception:
                pass
            executor.remove_node(node)
            node.destroy_node()
        executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
