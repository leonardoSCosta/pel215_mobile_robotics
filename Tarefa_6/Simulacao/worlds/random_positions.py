"""
Gera posições aleatórias para os obstáculos no mapa
"""
from random import Random
if __name__ == "__main__":
    rng = Random()
    positions = "environmentMap->setObstacles({\n"
    for i in range(1, 25 + 1):
        position = [(rng.randint(0, 200) - 100)/10,
                    0.44,
                    (rng.randint(0, 200) - 100)/10]
        print("OilBarrel {\n  translation ",
              position[0], position[1], position[2],
              "\n name \"oil barrel", i, "\"\n}")
        positions += "\tPosition({}, {}),\n".format(position[0], position[2])
    positions = positions[0:-2]
    positions += "});"
    print(positions)
