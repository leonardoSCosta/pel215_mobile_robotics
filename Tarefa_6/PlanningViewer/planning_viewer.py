"""
Plota o gráfico em 3D do campo potencial
"""
import matplotlib.pyplot as plt
from matplotlib import cm
from matplotlib.ticker import LinearLocator, FormatStrFormatter
from mpl_toolkits.mplot3d import axes3d, Axes3D #<-- Note the capitalization! 

import numpy as np

if __name__ == "__main__":
    data = np.fromfile(
        '../Simulacao/controllers/robotController/map_data.bin', dtype=float)
    x_size = int(data[0])
    y_size = int(data[1])
    robot = data[2:4]

    fig, ax = plt.subplots(subplot_kw={"projection": "3d"})

    # Organiza os dados
    X = np.arange(0, x_size, 1)
    Y = np.arange(0, y_size, 1)
    X, Y = np.meshgrid(X, Y)
    Z = data[4:]
    Z = Z.reshape(x_size, y_size)

    # Plota o campo potencial
    surf = ax.plot_surface(Y, X, Z, cmap=cm.Spectral, linewidth=0,
                           antialiased=True)

    # Customiza os eixos
    ax.set_zlim(-np.min(Z), np.max(Z))
    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.set_zlabel('U(q)')
    ax.zaxis.set_major_locator(LinearLocator(10))
    ax.zaxis.set_major_formatter(FormatStrFormatter('%.0f'))
    plt.subplots_adjust(left=0, bottom=0, right=1, top=1, wspace=0, hspace=0)

    # Adiciona a barra de cor com a relação entre cores e valores
    fig.colorbar(surf, shrink=0.5, aspect=5,
                 boundaries=list(range(0, int(np.max(Z)+1), 1)))

    plt.show()
