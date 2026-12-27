
#!/usr/bin/env python3

import csv
import json
import math
import time
from datetime import datetime
from pathlib import Path
from threading import Lock

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as PathMsg
from tf2_ros import Buffer, TransformListener, TransformException


class RegistradorTrajetorias(Node):

    def __init__(self):
        super().__init__("registrador_trajetorias")

        self.pasta = Path(__file__).resolve().parent / "resultados"
        self.pasta.mkdir(parents=True, exist_ok=True)

        self.csv_file = self.pasta / "historico_trajetorias.csv"

        self.campos = [
            "missao", "status", "recebimento", "chegada",
            "tempo_segundos", "inicio_x", "inicio_y",
            "destino_x", "destino_y", "distancia_reta_m",
            "distancia_planejada_m", "distancia_real_m",
            "velocidade_media_m_s"
        ]

        if not self.csv_file.exists() or self.csv_file.stat().st_size == 0:
            with open(self.csv_file, "w", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=self.campos)
                writer.writeheader()

        self.grupo = ReentrantCallbackGroup()
        self.lock = Lock()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.odom_x = None
        self.odom_y = None

        self.missao = 0
        self.ativa = False
        self.destino = None
        self.inicio = None
        self.inicio_monotonic = None
        self.recebimento = None
        self.ultimo_ponto = None

        self.distancia_real = 0.0
        self.distancia_planejada = None
        self.tempo_dentro_tolerancia = None

        self.tolerancia_chegada = 0.20
        self.tempo_confirmacao = 1.0

        self.create_subscription(
            PoseStamped,
            "/goal_pose",
            self.goal_callback,
            10,
            callback_group=self.grupo
        )

        self.create_subscription(
            Odometry,
            "/odom",
            self.odom_callback,
            20,
            callback_group=self.grupo
        )

        self.create_subscription(
            PathMsg,
            "/plan",
            self.plan_callback,
            10,
            callback_group=self.grupo
        )

        self.create_timer(
            0.2,
            self.verificar_chegada,
            callback_group=self.grupo
        )

        self.get_logger().info(
            "Registrador ativo. Monitorando objetivos do RViz2 em /goal_pose."
        )

    @staticmethod
    def yaw_from_quaternion(q):
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

    def transformar_xy(self, x, y, frame_origem):
        if frame_origem == "map":
            return x, y

        transform = self.tf_buffer.lookup_transform(
            "map",
            frame_origem,
            Time()
        )

        t = transform.transform.translation
        yaw = self.yaw_from_quaternion(
            transform.transform.rotation
        )

        xm = t.x + math.cos(yaw) * x - math.sin(yaw) * y
        ym = t.y + math.sin(yaw) * x + math.cos(yaw) * y

        return xm, ym

    def goal_callback(self, msg):
        try:
            destino_x, destino_y = self.transformar_xy(
                msg.pose.position.x,
                msg.pose.position.y,
                msg.header.frame_id or "map"
            )
        except TransformException as e:
            self.get_logger().error(
                f"Não foi possível transformar o objetivo para map: {e}"
            )
            return

        with self.lock:
            if self.odom_x is None:
                self.get_logger().warning(
                    "Objetivo recebido, mas ainda não existe odometria."
                )
                return

            if self.ativa:
                self.finalizar("SUBSTITUIDO")

            try:
                inicio_x, inicio_y = self.transformar_xy(
                    self.odom_x,
                    self.odom_y,
                    "odom"
                )
            except TransformException as e:
                self.get_logger().error(
                    f"Não foi possível transformar a odometria: {e}"
                )
                return

            self.missao += 1
            self.ativa = True

            self.destino = (destino_x, destino_y)
            self.inicio = (inicio_x, inicio_y)

            self.recebimento = datetime.now().astimezone()
            self.inicio_monotonic = time.monotonic()

            self.ultimo_ponto = (self.odom_x, self.odom_y)

            self.distancia_real = 0.0
            self.distancia_planejada = None
            self.tempo_dentro_tolerancia = None

            distancia = math.hypot(
                destino_x - inicio_x,
                destino_y - inicio_y
            )

            self.get_logger().info(
                f"MISSÃO {self.missao:03d} INICIADA | "
                f"Destino: ({destino_x:.2f}, {destino_y:.2f}) | "
                f"Distância reta: {distancia:.2f} m"
            )

    def odom_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        with self.lock:
            if self.ativa:
                if self.ultimo_ponto is not None:
                    dx = x - self.ultimo_ponto[0]
                    dy = y - self.ultimo_ponto[1]
                    self.distancia_real += math.hypot(dx, dy)

                self.ultimo_ponto = (x, y)

            self.odom_x = x
            self.odom_y = y

    def plan_callback(self, msg):
        if len(msg.poses) < 2:
            return

        distancia = 0.0

        for i in range(1, len(msg.poses)):
            a = msg.poses[i - 1].pose.position
            b = msg.poses[i].pose.position

            distancia += math.hypot(
                b.x - a.x,
                b.y - a.y
            )

        ultimo = msg.poses[-1].pose.position

        with self.lock:
            if not self.ativa or self.destino is None:
                return

            erro = math.hypot(
                ultimo.x - self.destino[0],
                ultimo.y - self.destino[1]
            )

            if erro < 0.30:
                self.distancia_planejada = distancia

    def verificar_chegada(self):
        with self.lock:
            if not self.ativa or self.odom_x is None:
                return

            try:
                x, y = self.transformar_xy(
                    self.odom_x,
                    self.odom_y,
                    "odom"
                )
            except TransformException:
                return

            erro = math.hypot(
                self.destino[0] - x,
                self.destino[1] - y
            )

            if erro <= self.tolerancia_chegada:
                if self.tempo_dentro_tolerancia is None:
                    self.tempo_dentro_tolerancia = time.monotonic()

                elif (
                    time.monotonic() - self.tempo_dentro_tolerancia
                    >= self.tempo_confirmacao
                ):
                    self.finalizar("CONCLUIDO")
            else:
                self.tempo_dentro_tolerancia = None

    def finalizar(self, status):
        if not self.ativa:
            return

        chegada = datetime.now().astimezone()
        tempo = time.monotonic() - self.inicio_monotonic

        inicio_x, inicio_y = self.inicio
        destino_x, destino_y = self.destino

        distancia_reta = math.hypot(
            destino_x - inicio_x,
            destino_y - inicio_y
        )

        distancia_planejada = (
            self.distancia_planejada
            if self.distancia_planejada is not None
            else distancia_reta
        )

        velocidade_media = (
            self.distancia_real / tempo if tempo > 0 else 0.0
        )

        registro = {
            "missao": self.missao,
            "status": status,
            "recebimento": self.recebimento.isoformat(timespec="seconds"),
            "chegada": chegada.isoformat(timespec="seconds"),
            "tempo_segundos": round(tempo, 3),
            "inicio_x": round(inicio_x, 4),
            "inicio_y": round(inicio_y, 4),
            "destino_x": round(destino_x, 4),
            "destino_y": round(destino_y, 4),
            "distancia_reta_m": round(distancia_reta, 3),
            "distancia_planejada_m": round(distancia_planejada, 3),
            "distancia_real_m": round(self.distancia_real, 3),
            "velocidade_media_m_s": round(velocidade_media, 3)
        }

        with open(self.csv_file, "a", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=self.campos)
            writer.writerow(registro)
            f.flush()

        json_file = self.pasta / f"missao_{self.missao:03d}.json"

        with open(json_file, "w") as f:
            json.dump(registro, f, indent=4, ensure_ascii=False)

        self.get_logger().info(
            f"MISSÃO {self.missao:03d} {status} | "
            f"Planejada: {distancia_planejada:.2f} m | "
            f"Real: {self.distancia_real:.2f} m | "
            f"Velocidade média: {velocidade_media:.3f} m/s | "
            f"Tempo: {tempo:.2f} s"
        )

        self.ativa = False
        self.destino = None
        self.inicio = None
        self.ultimo_ponto = None
        self.tempo_dentro_tolerancia = None


def main(args=None):
    rclpy.init(args=args)

    node = RegistradorTrajetorias()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
