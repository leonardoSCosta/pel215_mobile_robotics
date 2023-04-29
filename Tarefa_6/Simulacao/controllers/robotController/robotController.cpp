// File:          robotController.cpp
// Date:
// Description:
// Author:
// Modifications:
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <utility>
#include <webots/Robot.hpp>
#include <webots/Motor.hpp>
#include <webots/Supervisor.hpp>

#include <limits>
#include <string>
#include <iostream>
#include <math.h>
#include <vector>
#include <numeric>

// All the webots classes are defined in the "webots" namespace
using namespace webots;

/**
 * @brief Classe para movimentação do robô omnidirecional
 */
class RobotMotion
{
    Motor *motors[4]; /**< Objetos dos motores */

    double robotAngle; /**< Ângulo do robô [rad] */
    double theta; /**< Direção da movimentação [rad] */
    double v; /**< Velocidade de movimentação [m/s] */
    double w; /**< Velocidade de rotação [rad/s] */

    double a; /**< Distância (y) do centro do robô ao centro da roda [m] */
    double b; /**< Distância (x) do centro do robô ao centro da roda [m] */
    double R; /**< Raio da roda do robô [m] */

    /**
     * @brief Cálculo da cinemática inversa
     *
     * @param _w[4] - Velocidade de rotação das rodas [rad/s]
     */
    void calculateVelocities(double _w[4])
    {
        int signVy[] = {-1, 1, 1, -1}, signABw[] = {-1, 1, -1, 1};
        double Vx = v * cos(theta), Vy = v * sin(theta);

        for (uint n = 0; n < 4; ++n)
        {
            _w[n] = (Vx + signVy[n] * Vy + signABw[n] * a * w + signABw[n] * b * w) / R;
            // Limita a velocidade máxima enviada para o motor
            _w[n] = abs(_w[n] + 0.01) / (_w[n] + 0.01) * fmin(abs(_w[n]), motors[n]->getMaxVelocity());
        }
    }

public:
    /**
     * @brief Construtor da classe
     *
     * @param _m1 - Objeto do motor 1
     * @param _m2 - Objeto do motor 2
     * @param _m3 - Objeto do motor 3
     * @param _m4 - Objeto do motor 4
     */
    RobotMotion(Motor *_m1, Motor *_m2, Motor *_m3, Motor *_m4)
    {
        motors[0] = _m1;
        motors[1] = _m2;
        motors[2] = _m3;
        motors[3] = _m4;

        for(uint n = 0; n < 4; ++n)
        {
            motors[n]->setPosition(std::numeric_limits<double>::infinity());
        }

        theta = 0;
        v = w = 0;
        a = 235.5e-3;
        b = 150.0e-3;
        R = 50.0e-3;

        robotAngle = 0;
    }

    /**
     * @brief Define o ângulo de movimentação
     *
     * @param _angle - Ângulo em graus
     */
    void setMotionAngle(double _angle)
    {
        theta = M_PI * _angle / 180.0 - robotAngle;
    }

    /**
     * @brief Inicializa o ângulo inicial do robô
     *
     * @param _angle
     */
    void setInitialAngle(double _angle)
    {
        robotAngle = M_PI * _angle / 180.0;
    }

    /**
     * @brief Define a velocide de translação e rotação
     *
     * @param _v - Velocidade de translação [m/s]
     * @param _w - Velocidade de rotação [rad/s]
     */
    void setVelocity(double _v, double _w)
    {
        v = _v;
        w = _w;
    }

    /**
     * @brief Movimenta o robô
     */
    void move()
    {
        double vel[4];
        calculateVelocities(vel);

        for(uint n = 0; n < 4; ++n)
        {
            motors[n]->setVelocity(vel[n]);
        }
    }
};

/**
 * @brief Posição 2D
 */
class Position
{
public:
        double x;
        double y;

        Position()
        {
            x = y = 0;
        }
        Position(double _x, double _y)
        {
            x = _x;
            y = _y;
        }

        /**
         * @brief Atribui a posição
         *
         * @param _x
         * @param _y
         */
        void setPos(int _x, int _y)
        {
            x = _x;
            y = _y;
        }

        /**
         * @brief Calcula a distância para outra posição
         *
         * @param _other
         *
         * @return
         */
        double distanceTo(const Position &_other)
        {
            return sqrt(pow(x - _other.x, 2) + pow(y - _other.y, 2));
        }
};

/**
 * @brief Classe que representa uma célula do mapa
 */
class Cell : public Position
{
    double U; /**< Valor do campo da célula */
public:
    static constexpr double maxU = 8000; /**< Valor máximo do campo */

    /**
     * @brief Construtor da classe
     *
     */
    Cell()
    {
        U = 0;
    }

    Cell(double _u)
    {
        U = _u;
    }

    /**
     * @brief Retorna o campo
     *
     * @return
     */
    double getU() const
    {
        return U;
    }

    /**
     * @brief Atualiza o valor do campo da célula
     *
     * @param _Uatt - Valor de atração
     * @param _Urep - Valor de repulsão
     */
    void updateU(double _Uatt, double _Urep)
    {
        U = _Uatt + _Urep;
        if(U > maxU)
            U = maxU;
    }
};


/**
 * @brief Classe que representa o mapa do ambiente
 */
class Map
{
    std::vector<std::vector<Cell>> map; /**< Mapa do ambiente. */
    int width;       /**< Largura real do mapa. */
    int height;      /**< Altura real do mapa. */
    double cellSize; /**< Tamanho da célula. */
    int ySize;       /**< Número de linhas do mapa. */
    int xSize;       /**< Número de colunas do mapa. */

    std::vector<Position> obstacleList; /**< Lista com a posição dos obstáculos */
    Position targetPosition;            /**< Posição destino */
    Position robotPosition;             /**< Posição do robô */
    bool changed;                       /**< Indica se mudou alguma coisa no mapa */

    std::FILE *mapData; /**< Arquivo binário com os dados do mapa. */

public:
    /**
     * @brief Construtor da classe
     *
     * @param _width - Largura do ambiente [m]
     * @param _height - Altura do ambiente [m]
     * @param _cellSize - Tamanho da célula [m]
     */
    Map(int _width, int _height, double _cellSize)
    {
        width = _width;
        height = _height;
        cellSize = _cellSize;

        ySize = height / cellSize;
        xSize = width / cellSize;

        map.resize(xSize);
        for(int c = 0; c < xSize; ++c)
        {
            map.at(c).resize(ySize);
        }
        std::cout << "Map size = " << map.size() << " x "
            << map.at(0).size() << std::endl;

        // Inicializa a posição das células
        for(int x = 0; x < xSize; ++x)
        {
            for(int y = 0; y < ySize; ++y)
            {
                map.at(x).at(y).setPos(x, y);
            }
        }
        obstacleList.clear();

        changed = false;
    }

    /**
     * @brief Tamanho do Y do mapa
     *
     * @return
     */
    int getYSize() const
    {
        return ySize;
    }

    /**
     * @brief Tamanho do X do mapa
     *
     * @return
     */
    int getXSize() const
    {
        return xSize;
    }

    /**
     * @brief Retorna a posição de destino
     *
     * @return
     */
    Position getTarget() const
    {
        return targetPosition;
    }

    /**
     * @brief Retorna a quantidade de obstáculos
     *
     * @return
     */
    int nObstacles() const
    {
        return obstacleList.size();
    }

    /**
     * @brief Retorna o obstáculo de índice _n
     *
     * @param _n
     *
     * @return
     */
    Position getObstacle(int _n) const
    {
        return obstacleList.at(_n);
    }

    /**
     * @brief Escreve os dados do mapa num arquivo binário para mostrar em
     * outro programa
     */
    void writeData()
    {
        mapData = fopen("map_data.bin", "wb");

        if(mapData != nullptr)
        {
            double r = ySize, c = xSize, rX = robotPosition.x,
                   rY = robotPosition.y;
            fwrite(&r, sizeof(r), 1, mapData);
            fwrite(&c, sizeof(c), 1, mapData);

            fwrite(&rX, sizeof(rX), 1, mapData);
            fwrite(&rY, sizeof(rY), 1, mapData);

            for(int x = 0; x < xSize; ++x)
            {
                for(int y = 0; y < ySize; ++y)
                {
                    double U = map.at(x).at(y).getU();
                    fwrite(&U, sizeof(U), 1, mapData);
                }
            }
            fclose(mapData);
        }
    }

    /**
     * @brief Converte o valor de uma coordenada para escala do mapa
     *
     * Obs: Esse cálculo só é valido se o mapa tiver uma largura igual a
     * altura, caso contrário, é necessário saber se a coordenada é do X ou do
     * Y.
     *
     * @param value - Valor da coordenada na escala real
     *
     * @return
     */
    int toMapScale(double value)
    {
        if(value < 0)
            return ceil(value * ySize / height);
        return floor(value * ySize / height);
    }

    /**
     * @brief Atribui uma nova lista de obstáculos
     *
     * @param _obstaclesPos
     */
    void setObstacles(std::vector<Position> _obstaclesPos)
    {
        obstacleList.clear();
        for(size_t n = 0; n < _obstaclesPos.size(); ++n)
        {
            obstacleList.push_back(Position(toMapScale(_obstaclesPos.at(n).y + width/2.0),
                        toMapScale(_obstaclesPos.at(n).x + height/2.0)));

        }
        changed = true;
    }

    /**
     * @brief Muda a posição de destino
     *
     * @param _target
     */
    void setTargetPosition(Position _target)
    {
        targetPosition.x = toMapScale(_target.x + width/2.0);
        targetPosition.y = toMapScale(_target.y + height/2.0);
        std::cout << "Goal set to (" << targetPosition.x << ", " << targetPosition.y << ")\n";
        changed = true;
    }

    /**
     * @brief Atualiza a posição do robô
     *
     * @param robotX - Coordenada X do robô na escala real
     * @param robotY - Coordenada Y do robô na escala real
     */
    void setRobotPosition(double robotX, double robotY)
    {
        robotPosition.x = toMapScale(robotX + width/2.0);
        robotPosition.y = toMapScale(robotY + height/2.0);
    }

    /**
     * @brief Retorna a posição do robô
     *
     * @return
     */
    Position getRobotPosition()
    {
        return robotPosition;
    }

    /**
     * @brief Atualiza o campo de uma célula do mapa
     *
     * @param _x
     * @param _y
     * @param _Uatt - Valor de atração
     * @param _Urep - Valor de repulsão
     */
    void updateCell(int _x, int _y, double _Uatt, double _Urep)
    {
        if(_x < xSize && _x >= 0 && _y < ySize && _y >= 0)
        {
            map.at(_x).at(_y).updateU(_Uatt, _Urep);
        }
    }

    /**
     * @brief Retorna o campo de uma célula
     *
     * @param _x
     * @param _y
     *
     * @return
     */
    double getCellU(int _x, int _y) const
    {
        if(_x < xSize && _x >= 0 && _y < ySize && _y >= 0)
        {
            return map.at(_x).at(_y).getU();
        }
        return Cell::maxU;
    }

    /**
     * @brief Mostra o mapa no terminal
     */
    void showMap()
    {
        for(int x = 0; x < xSize; ++x)
        {
            std::cout << "| ";
            for(int y = 0; y < ySize; ++y)
            {
                std::cout << round(map.at(x).at(y).getU() * 100) / 100.0
                    << " ";
            }
            std::cout << " |\n";
        }
    }

    /**
     * @brief Retorna se o mapa mudou
     *
     * @return
     */
    bool hasChanged() const
    {
        return changed;
    }
};

/**
 * @brief Classe que implementa a navegação por campos potenciais
 */
class PotentialField
{
    static constexpr double katt = 6.3; /**< Constante de atração */
    static constexpr double krep = 1000.0; /**< Constante de repulsão */
    static constexpr double rho0 = 10; /**< Raio de influência dos obstáculos */
public:
    Map *environmentMap; /**< Mapa do ambiente */

    /**
     * @brief Construtor
     */
    PotentialField()
    {
        environmentMap = new Map(20, 20, 0.4);

        environmentMap->setObstacles({
                Position(0.7, -2.9),
                Position(2.4, 2.8),
                Position(-6.7, -7.4),
                Position(-2.9, -0.8),
                Position(1.6, 1.3),
                Position(8.0, -0.7),
                Position(-2.7, 1.4),
                Position(-2.0, -6.2),
                Position(-0.7, 3.1),
                Position(-4.0, 7.3),
                Position(7.2, -2.0),
                Position(5.8, -0.3),
                Position(7.6, 4.7),
                Position(-7.5, 9.1),
                Position(5.4, -9.8),
                Position(-3.9, -8.0),
                Position(-9.9, 5.0),
                Position(-5.3, 8.2),
                Position(8.1, 5.4),
                Position(-1.5, 4.6),
                Position(3.6, -1.9),
                Position(-9.0, 7.8),
                Position(-1.8, -7.3),
                Position(9.2, 1.5),
                Position(7.4, 4.0)});

    }

    /**
     * @brief Destrutor
     */
    ~PotentialField()
    {
        delete environmentMap;
    }

    /**
     * @brief Atualiza o mapa (calcula o campo potencial de cada célula)
     */
    void updateMap()
    {
        double Uatt = 0, Urep = 0, rhoQ = 0;
        for(int x = 0; x < environmentMap->getXSize(); ++x)
        {
            for(int y = 0; y < environmentMap->getYSize(); ++y)
            {
                Uatt = 0.5 * katt *
                    (pow(x - environmentMap->getTarget().x, 2) +
                     pow(y - environmentMap->getTarget().y, 2));
                Urep = 0;
                for(int n = 0; n < environmentMap->nObstacles(); ++n)
                {
                    Position obst = environmentMap->getObstacle(n);
                    rhoQ = sqrt(pow(x - obst.x, 2) + pow(y - obst.y, 2));

                    if(rhoQ < rho0)
                    {
                        Urep += 0.5 * krep * pow(1.0 / rhoQ - 1.0 / rho0, 2);
                    }
                }

                environmentMap->updateCell(x, y, Uatt, Urep);
            }
        }
        environmentMap->writeData();
    }

    /**
     * @brief Calcula a velocidade e direção de movimentação do robô
     *
     * @param v
     * @param theta [graus]
     */
    void getVelocity(double &v, double &theta)
    {
        if(environmentMap->hasChanged())
        {
            updateMap();
        }
        Position botPos = environmentMap->getRobotPosition();
        Cell lowest(environmentMap->getCellU(round(botPos.x),
                    round(botPos.y)));
        lowest.x = botPos.x;
        lowest.y = botPos.y;

        for(int x = botPos.x - 1; x <= botPos.x + 1; ++x)
        {
            for(int y = botPos.y - 1; y <= botPos.y +1; ++y)
            {
                if(x == botPos.x && y == botPos.y)
                    continue;
                if(environmentMap->getCellU(x, y) < lowest.getU())
                {
                    lowest.x = x;
                    lowest.y = y;
                    lowest.updateU(0, environmentMap->getCellU(x, y));
                }
            }
        }
        v = environmentMap->getCellU(round(botPos.x), round(botPos.y));
        if(v > 0.5)
            v = 0.5;
        static bool showMsg = false;
        if(v <= 0 && !showMsg)
        {
            std::cout << "Arrived! Current position (X, Y) = (" << botPos.x <<
                ", " << botPos.y << ")\n";
            showMsg = true;
        }
        theta = atan2(lowest.y - botPos.y, lowest.x - botPos.x) * 180.0/M_PI;
    }
};

int main(int argc, char **argv)
{
    // create the Robot instance.
    Supervisor *robot = new Supervisor();
    Node *robotNode = robot->getSelf();

    RobotMotion robotMotion(robot->getMotor("wheel2"), robot->getMotor("wheel1"),
                            robot->getMotor("wheel4"), robot->getMotor("wheel3"));
    robotMotion.setVelocity(0, 0);

    PotentialField navigation;
    navigation.environmentMap->setTargetPosition(Position(8, 3));

    // get the time step of the current world.
    int timeStep = (int)robot->getBasicTimeStep();

    // Main loop:
    // - perform simulation steps until Webots is stopping the controller
    double robotAngle = 0, v = 0, theta = 0;
    while(robot->step(timeStep) != -1)
    {
        const double *position = robotNode->getPosition();
        const double *rotation = robotNode->getOrientation();

        robotAngle = atan2(rotation[0], rotation[6]) * 180.0/M_PI;
        robotMotion.setInitialAngle(robotAngle);

        navigation.environmentMap->setRobotPosition(position[2], position[0]);
        navigation.getVelocity(v, theta);

        robotMotion.setVelocity(v, 0);
        robotMotion.setMotionAngle(theta);
        robotMotion.move();
    };

    // Enter here exit cleanup code.
    delete robot;
    return 0;
}
