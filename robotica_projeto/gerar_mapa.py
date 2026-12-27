#!/usr/bin/env python3

import math
from pathlib import Path

from coppeliasim_zmqremoteapi_client import RemoteAPIClient


# ============================================================
# CONFIGURAÇÕES DO MAPA
# ============================================================

RESOLUCAO = 0.05  # metros por célula

ARQUIVO_PGM = Path("mapa.pgm")
ARQUIVO_YAML = Path("mapa.yaml")

# Altura aproximada do centro das formas físicas da cena.
# A inspeção identificou as paredes e os pilares principais
# em Z=0.10 m e duplicações visuais em Z=0.30 m.
ALTURA_OBSTACULOS = 0.10
TOLERANCIA_Z = 0.08

NOMES_OBSTACULOS = (
    "20cmHighWall",
    "20cmHighPillar",
    "canteiro",
)


def conectar():
    print("Conectando ao CoppeliaSim...")
    client = RemoteAPIClient()
    sim = client.require("sim")
    print("Conexão estabelecida.")
    return sim


def obter_limites_mapa(sim):
    floor = sim.getObject("/Floor")

    pos = sim.getObjectPosition(floor, sim.handle_world)
    size, _ = sim.getShapeBB(floor)

    # O piso é quadrado (5 x 5 m), portanto a rotação de
    # -90 graus não altera seus limites XY.
    xmin = pos[0] - size[0] / 2
    xmax = pos[0] + size[0] / 2
    ymin = pos[1] - size[1] / 2
    ymax = pos[1] + size[1] / 2

    return xmin, xmax, ymin, ymax


def selecionar_obstaculos(sim):
    formas = sim.getObjectsInTree(
        sim.handle_scene,
        sim.sceneobject_shape,
        0
    )

    obstaculos = []

    for handle in formas:
        nome = sim.getObjectAlias(handle, 2)

        # Ignora as cópias exclusivamente visuais.
        if "visible" in nome.lower():
            continue

        # Considera somente paredes e pilares.
        if not any(padrao in nome for padrao in NOMES_OBSTACULOS):
            continue

        pos = sim.getObjectPosition(handle, sim.handle_world)

        # Evita duplicar as formas que aparecem em Z=0.30 m.
        if abs(pos[2] - ALTURA_OBSTACULOS) > TOLERANCIA_Z:
            continue

        tamanho, pose_bbox = sim.getShapeBB(handle)
        orientacao = sim.getObjectOrientation(
            handle,
            sim.handle_world
        )

        obstaculos.append({
            "handle": handle,
            "nome": nome,
            "x": pos[0],
            "y": pos[1],
            "z": pos[2],
            "sx": tamanho[0],
            "sy": tamanho[1],
            "yaw": orientacao[2],
            "offset_x": pose_bbox[0],
            "offset_y": pose_bbox[1],
        })

    return obstaculos


def marcar_obstaculo(grid, largura, altura, xmin, ymin, obstaculo):
    """
    Rasteriza um retângulo orientado na grade.
    grid[y][x] = 1 significa célula ocupada.
    """

    x = obstaculo["x"]
    y = obstaculo["y"]
    yaw = obstaculo["yaw"]

    # Considera eventual deslocamento do centro da bounding box.
    ox = obstaculo["offset_x"]
    oy = obstaculo["offset_y"]

    centro_x = x + math.cos(yaw) * ox - math.sin(yaw) * oy
    centro_y = y + math.sin(yaw) * ox + math.cos(yaw) * oy

    sx = obstaculo["sx"]
    sy = obstaculo["sy"]

    # Raio da diagonal: limita a região que precisa ser testada.
    raio = math.sqrt((sx / 2) ** 2 + (sy / 2) ** 2)

    ix_min = max(0, int((centro_x - raio - xmin) / RESOLUCAO))
    ix_max = min(largura - 1, int((centro_x + raio - xmin) / RESOLUCAO))

    iy_min = max(0, int((centro_y - raio - ymin) / RESOLUCAO))
    iy_max = min(altura - 1, int((centro_y + raio - ymin) / RESOLUCAO))

    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)

    for iy in range(iy_min, iy_max + 1):
        for ix in range(ix_min, ix_max + 1):

            # Centro da célula em coordenadas do mundo.
            px = xmin + (ix + 0.5) * RESOLUCAO
            py = ymin + (iy + 0.5) * RESOLUCAO

            dx = px - centro_x
            dy = py - centro_y

            # Transforma o ponto para o referencial local
            # do obstáculo.
            local_x = cos_yaw * dx + sin_yaw * dy
            local_y = -sin_yaw * dx + cos_yaw * dy

            if (
                abs(local_x) <= sx / 2
                and abs(local_y) <= sy / 2
            ):
                grid[iy][ix] = 1


def salvar_pgm(grid, largura, altura):
    """
    PGM binário:
      0   = obstáculo (preto)
      254 = área livre (branco)

    A grade interna começa em Y mínimo; o PGM é gravado
    de cima para baixo, por isso as linhas são invertidas.
    """

    with ARQUIVO_PGM.open("wb") as arquivo:
        cabecalho = f"P5\n{largura} {altura}\n255\n"
        arquivo.write(cabecalho.encode("ascii"))

        for iy in range(altura - 1, -1, -1):
            linha = bytearray(
                0 if grid[iy][ix] else 254
                for ix in range(largura)
            )
            arquivo.write(linha)


def salvar_yaml(xmin, ymin, largura, altura):
    conteudo = f"""image: {ARQUIVO_PGM.name}
resolution: {RESOLUCAO}
origin: [{xmin:.4f}, {ymin:.4f}, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
mode: trinary
"""

    ARQUIVO_YAML.write_text(conteudo, encoding="utf-8")


def main():
    sim = conectar()

    xmin, xmax, ymin, ymax = obter_limites_mapa(sim)

    largura = round((xmax - xmin) / RESOLUCAO)
    altura = round((ymax - ymin) / RESOLUCAO)

    print("\n========== CONFIGURAÇÃO DO MAPA ==========")
    print(f"Limites X: {xmin:.2f} até {xmax:.2f} m")
    print(f"Limites Y: {ymin:.2f} até {ymax:.2f} m")
    print(f"Resolução: {RESOLUCAO:.3f} m/célula")
    print(f"Dimensões: {largura} x {altura} células")

    obstaculos = selecionar_obstaculos(sim)

    if not obstaculos:
        raise RuntimeError(
            "Nenhuma parede ou pilar foi encontrado. "
            "Verifique os nomes dos objetos na cena."
        )

    print(f"\nObstáculos selecionados: {len(obstaculos)}")

    grid = [
        [0 for _ in range(largura)]
        for _ in range(altura)
    ]

    for obstaculo in obstaculos:
        marcar_obstaculo(
            grid,
            largura,
            altura,
            xmin,
            ymin,
            obstaculo
        )

    celulas_ocupadas = sum(sum(linha) for linha in grid)
    total_celulas = largura * altura

    salvar_pgm(grid, largura, altura)
    salvar_yaml(xmin, ymin, largura, altura)

    print("\n========== RESULTADO ==========")
    print(f"Formas físicas consideradas: {len(obstaculos)}")
    print(f"Células ocupadas: {celulas_ocupadas}")
    print(f"Células livres: {total_celulas - celulas_ocupadas}")
    print(f"Mapa PGM: {ARQUIVO_PGM.resolve()}")
    print(f"Configuração YAML: {ARQUIVO_YAML.resolve()}")
    print("\nGeração concluída.")


if __name__ == "__main__":
    main()
