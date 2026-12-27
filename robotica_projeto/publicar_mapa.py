#!/usr/bin/env python3

from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Pose


def ler_pgm(caminho):
    with open(caminho, "rb") as f:
        def token():
            while True:
                c = f.read(1)
                if not c:
                    raise ValueError("PGM inválido.")
                if c == b"#":
                    f.readline()
                    continue
                if not c.isspace():
                    break
            dados = bytearray(c)
            while True:
                c = f.read(1)
                if not c or c.isspace():
                    break
                dados.extend(c)
            return dados.decode()

        formato = token()
        if formato != "P5":
            raise ValueError("O mapa precisa estar no formato PGM P5.")

        largura = int(token())
        altura = int(token())
        max_valor = int(token())

        if max_valor != 255:
            raise ValueError("Valor máximo PGM esperado: 255.")

        pixels = f.read(largura * altura)

    if len(pixels) != largura * altura:
        raise ValueError("Arquivo PGM incompleto.")

    return largura, altura, pixels


class PublicadorMapa(Node):
    def __init__(self):
        super().__init__("publicador_mapa")

        self.declare_parameter("arquivo_yaml", "mapa.yaml")
        yaml_path = Path(self.get_parameter("arquivo_yaml").value).resolve()

        if not yaml_path.exists():
            raise FileNotFoundError(f"Não encontrei {yaml_path}")

        config = {}
        for linha in yaml_path.read_text().splitlines():
            linha = linha.strip()
            if not linha or linha.startswith("#"):
                continue
            chave, valor = linha.split(":", 1)
            config[chave.strip()] = valor.strip()

        pgm_path = yaml_path.parent / config["image"]
        resolucao = float(config["resolution"])
        origem = config["origin"].strip("[]").split(",")
        origem_x, origem_y = float(origem[0]), float(origem[1])

        largura, altura, pixels = ler_pgm(pgm_path)

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.pub = self.create_publisher(OccupancyGrid, "/map", qos)

        msg = OccupancyGrid()
        msg.header.frame_id = "map"
        msg.info.map_load_time = self.get_clock().now().to_msg()
        msg.info.resolution = resolucao
        msg.info.width = largura
        msg.info.height = altura
        msg.info.origin.position.x = origem_x
        msg.info.origin.position.y = origem_y
        msg.info.origin.orientation.w = 1.0

        # O PGM começa no topo; OccupancyGrid começa em baixo.
        dados = []
        for y in range(altura - 1, -1, -1):
            inicio = y * largura
            for pixel in pixels[inicio:inicio + largura]:
                if pixel <= 50:
                    dados.append(100)   # ocupado
                elif pixel >= 200:
                    dados.append(0)     # livre
                else:
                    dados.append(-1)    # desconhecido

        msg.data = dados
        self.msg = msg

        self.timer = self.create_timer(1.0, self.publicar)
        self.get_logger().info(
            f"Mapa carregado: {largura}x{altura}, "
            f"resolução {resolucao:.2f} m/célula."
        )

    def publicar(self):
        self.msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self.msg)


def main():
    rclpy.init()
    node = PublicadorMapa()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
