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
#include <webots/DistanceSensor.hpp>

#include <limits>
#include <string>
#include <iostream>
#include <math.h>
#include <vector>
#include <numeric>

// All the webots classes are defined in the "webots" namespace
using namespace webots;

/**
 * @brief Flags para debug
 */
#define ALL_SENSORS   // Indica se deve utilizar todos os sensores
#define MOVE_ROBOT    // Indica se deve mover o robô
// #define PRINT_INFO // Mostra informações no terminal

/**
 * @brief Quantidade de sensores em cada lado do robô
 */
#ifndef ALL_SENSORS
#define SENSORS_PER_SIDE 1
#else
#define SENSORS_PER_SIDE 8
#endif

/**
 * @brief Definição do índice de cada roda.
 */
typedef enum WHEELS
{
    FRONT_RIGHT = 0,
    BACK_RIGHT,
    BACK_LEFT ,
    FRONT_LEFT,
    N_WHEELS
}WHEELS;

/**
 * @brief Comportamentos do robô para navegar pelo ambiente.
 */
typedef enum ROBOT_BEHAVIOR
{
    MOVE = 0,
    AVOID_OBSTACLE
}ROBOT_BEHAVIOR;

/**
 * @brief Retorna o sinal de um valor
 *
 * @param value
 *
 * @return -1 ou +1
 */
int sign(double value)
{
    // Soma 1e-10 para evitar divisão por zero
    return (int)(abs(value+1e-10)/(value+1e-10));
}

/**
 * @brief Controla a movimentação do robô.
 */
class RobotMotion
{
    Motor *motors[N_WHEELS];/**< Motores do robô */

public:

    /**
     * @brief Inicializa o ponteiro de cada roda.
     *
     * @param nWheel - Índice da roda.
     * @param motor - Referência para o motor da roda.
     */
    void setWheel(WHEELS nWheel, Motor *motor)
    {
        motors[nWheel] = motor;
        // Necessário para fazer o controle dos motores por velocidade
        motors[nWheel]->setPosition(std::numeric_limits<double>::infinity());
    }

    /**
     * @brief Faz com que o robô ande para frente.
     *
     * @param velocity - Velocidade da manobra em m/s.
     */
    void moveForward(double velocity)
    {
        for(short int n = FRONT_RIGHT; n < N_WHEELS; ++n)
        {
            motors[n]->setVelocity(velocity);
        }
    }

    /**
     * @brief Faz com que o robô ande de ré.
     *
     * @param velocity - Velocidade da manobra em m/s.
     */
    void moveBackward(double velocity)
    {
        for(short int n = FRONT_RIGHT; n < N_WHEELS; ++n)
        {
            motors[n]->setVelocity(-velocity);
        }
    }

    /**
     * @brief Faz com que o robô ande de ré para a direita.
     *
     * @param velocity - Velocidade da manobra em m/s.
     */
    void turnBackRight(double velocity)
    {
        for(short int n = 0; n < BACK_LEFT; ++n)
        {
            motors[n]->setVelocity(-velocity);
        }
        for(short int n = BACK_LEFT; n < N_WHEELS; ++n)
        {
            motors[n]->setVelocity(-velocity - 2);
        }
    }

    /**
     * @brief Faz com que o robô ande de ré para a esquerda.
     *
     * @param velocity - Velocidade da manobra em m/s.
     */
    void turnBackLeft(double velocity)
    {
        for(short int n = FRONT_RIGHT; n < BACK_LEFT; ++n)
        {
            motors[n]->setVelocity(-velocity - 2);
        }
        for(short int n = BACK_LEFT; n < N_WHEELS; ++n)
        {
            motors[n]->setVelocity(-velocity);
        }
    }

    /**
     * @brief Faz com que o robo gire para a direita.
     *
     * @param velocity - Velocidade da manobra em m/s.
     */
    void turnRight(double velocity)
    {
        for(short int n = FRONT_RIGHT; n < BACK_LEFT; ++n)
        {
            motors[n]->setVelocity(velocity);
        }
        for(short int n = BACK_LEFT; n < N_WHEELS; ++n)
        {
            motors[n]->setVelocity(2 + velocity);
        }
    }

    /**
     * @brief Faz com que o robô gire para a esquerda.
     *
     * @param velocity - Velocidade da manobra em m/s.
     */
    void turnLeft(double velocity)
    {
        for(short int n = 0; n < BACK_LEFT; ++n)
        {
            motors[n]->setVelocity(2 + velocity);
        }
        for(short int n = BACK_LEFT; n < N_WHEELS; ++n)
        {
            motors[n]->setVelocity(velocity);
        }
    }

    /**
     * @brief Faz o robô girar no próprio eixo
     *
     * @param velocity - Velocidade da manobra em m/s.
     */
    void rotate(double velocity)
    {
        for(short int n = 0; n < BACK_LEFT; ++n)
        {
            motors[n]->setVelocity(-velocity);
        }
        for(short int n = BACK_LEFT; n < N_WHEELS; ++n)
        {
            motors[n]->setVelocity(velocity);
        }
    }

    /**
     * @brief Faz o robô parar.
     */
    void stop()
    {
        for(int n = 0; n < N_WHEELS; ++n)
        {
            motors[n]->setVelocity(0);
        }
    }

};

using Type = webots::DistanceSensor::Type;
/**
 * @brief Modela os sensore de ultrassom como um vetor com módulo e ângulo.
 */
class SensorDirection
{
    std::vector<double> previousValues;/**< Vetor para cálculo da média dos
                                         valores lidos pelo sensor. */
    double sensorModule;/**< Valor médio da leitura do sensor. */
    double sensorAngle;/**< Ângulo de posição do sensor no robô em graus. */
    webots::DistanceSensor::Type type;/**< Tipo do sensor utilizado. */

public:
    /**
     * @brief Constrói um objeto sensor.
     *
     * @param angle - Posição angular do sensor no robô.
     */
    SensorDirection(double angle = 0, Type _type = Type::GENERIC)
    {
        previousValues.clear();
        sensorModule = 0;
        sensorAngle = angle;
        type = _type;
    }

    /**
     * @brief Atualiza a leitura atual(módulo) do sensor fazendo a média entre
     * as últimas n amostras.
     *
     * @param module - Leitura atual.
     */
    void updateModule(double module)
    {
        const short int nSamples = 1;
        previousValues.insert(previousValues.begin(), module);

        if(previousValues.size() > nSamples)
        {
            previousValues.pop_back();
        }

        sensorModule = std::accumulate(previousValues.begin(),
                                       previousValues.end(), 0) / previousValues.size();
    }

    /**
     * @brief Atualiza o sensor atual (módulo e ângulo)
     *
     * @param direction - Nova direção do sensor.
     */
    void refreshSensor(const SensorDirection &direction)
    {
        this->sensorAngle = direction.getAngle();
        this->sensorModule = direction.getModule();
    }

    /**
     * @brief Retorna o sensor com a menor medida de distância.
     *
     * @param sensors[] - Vetor com os sensores que serão considerados.
     * @param nSensors - Quantidade de sensores que serão considerados.
     *
     * @return - Sensor com a menor distância.
     *
     * @note O sensor faz uma leitura de 0 a 1000, onde:
     *     - 0    = Distância maior que 5m
     *     - 1024 = Distância de aproximadamente 0m
     *  Também é incorporado um ruído gaussiano (1% de desvio) à estas medidas.
     */
    static SensorDirection getClosestSensor(SensorDirection *sensors[],
                                            int nSensors)
    {
        SensorDirection result;

        for(int n = 0; n < nSensors; ++n)
        {
            if(sensors[n]->getModule() > result.getModule())
            {
                result.refreshSensor(*sensors[n]);
            }
        }

        return result;
    }

    /**
     * @brief Retorna o modulo de um conjunto de sensores como um vetor.
     *
     * @param sensors[] - Conjunto de sensores.
     * @param nSensors - Quantidade a ser considerada.
     *
     * @return - Vetor com os modulos.
     */
    static std::vector<double> moduleToVector(SensorDirection *sensors[],
                                              int nSensors)
    {
        std::vector<double> result(nSensors, 0);

        for(short int n = 0; n < nSensors; ++n)
        {
            result[n] = sensors[n]->getModule();
        }
        return result;
    }

    /**
     * @brief Retorna o módulo do sensor (valor médio da leitura).
     *
     * @return
     */
    double getModule() const
    {
        return sensorModule;
    }

    /**
     * @brief Retorna a leitura do sensor em metros.
     *
     * O valor máximo é 5m.
     *
     * @return
     */
    double toMeters() const
    {
        return std::min(-0.0048828125 * sensorModule + 5.0, 5.0);
    }

    /**
     * @brief Retorna o posicionamento angular do sensor em graus.
     *
     * @return
     */
    double getAngle() const
    {
        return sensorAngle;
    }

    /**
     * @brief Retorna a probabilidade de ocupação do sensor para a distância
     * fornecida.
     *
     * @param distance - Distância [m]
     *
     * @return
     */
    double calcBel(double distance, bool detected = true)
    {
        double belief = 0.5;
        // Usado no caso em que o sensor não detecta nenhum obstáculo
        // (leitura == 5m)
        if(!detected)
        {
            return 0.4;
        }

        if(type == Type::SONAR)
        {
            belief = sonarProb(distance);
        }
        else if(type == Type::LASER)
        {
            belief = laserProb(distance);
        }
        return belief;
    }

    /**
     * @brief Calcula a distribuição de probabilidade para o sensor laser
     *
     * @param distance
     *
     * @return
     */
    double laserProb(double distance)
    {
        double belief = 0.5, r = 0.05, z = toMeters();
        if(distance <= z - r/2)
        {
            belief = 0.3;
        }
        else if(distance > z + r/2)
        {
            belief = 0.6;
        }
        else
        {
            belief = 0.8;
        }

        return belief;
    }

    /**
     * @brief Calcula a distribuição de probabilidade para o sensor sonar
     *
     * @param distance
     *
     * @return
     */
    double sonarProb(double distance)
    {
        double d1 = 0.8, d2 = 0.1 + d1, d3 = 0.1 + d1 + d2, z = toMeters();
        double belief = 0.5;

        if(distance <= z - d1)
        {
            belief = 0.4;
        }
        else if(distance > z - d1 && distance <= z + d1)
        {
            belief = 0.8 - ((z+d1) - distance)/((z+d1) - (z-d1)) * (0.8 - 0.4);
        }
        else if(distance > z + d1 && distance <= z + d2)
        {
            belief = 0.8;
        }
        else if(distance > z + d2 && distance <= z + d3)
        {
            belief = 0.6;
        }
        else if(distance > z + d3)
        {
            belief = 0.5;
        }

        return belief;
    }
};

/**
 * @brief Classe que representa uma célula do mapa
 */
class Cell
{
    int x; /**< Posição X da célula. */
    int y; /**< Posição Y da célula. */
    double logBel; /**< Log odds da célula. */
public:

    /**
     * @brief Construtor da classe
     *
     * Inicializa com belief = 0.5 -> log odds = 0
     */
    Cell()
    {
        x = y = 0;
        logBel = log(0.5/(1.0 - 0.5)); // Logaritmo neperiano
    }

    /**
     * @brief Retorna o belief da célula
     *
     * @return
     */
    double getBel() const
    {
        return 1.0 - 1.0/(1.0 + exp(logBel));
    }

    /**
     * @brief Atualiza o belief da célula
     *
     * Lt,i = lt-1,i + inv_sensor_model(mi, xt, zt)
     *
     * @param readingBel - inv_sensor_model(mi, xt, zt)
     */
    void updateBel(double readingBel)
    {
        logBel += log(readingBel/(1.0 - readingBel));
    }

    /**
     * @brief Atribui a posição da célula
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
     * @brief Calcula a distância da célula para uma linha
     *
     * @param p1x - X do primeiro ponto da linha
     * @param p1y - Y do primeiro ponto da linha
     * @param p2x - X do segundo ponto da linha
     * @param p2y - Y do segundo ponto da linha
     * @param module - Retorna o módulo da projeção da célula na linha
     *
     * @return Distância da célula para a linha
     */
    double distanceToLine(int p1x, int p1y, int p2x, int p2y, double &module)
    {
        double v1x, v1y, v2x, v2y;
        v1x =   x - p1x; v1y =   y - p1y;
        v2x = p2x - p1x; v2y = p2y - p1y;

        //proj_u,v = u.v/v.v * v
        //proj_x   = u.v/v.v * v_x
        //proj_y   = u.v/v.v * v_y
        //
        // u = proj_u,v + v_normal
        // v_normal = u - proj_u,v

        if(v2x != 0 || v2y != 0)
        {
            double dotProduct = v1x * v2x + v1y * v2y;
            double lengthSqrd = v2x * v2x + v2y * v2y;

            double projX = v2x * dotProduct/lengthSqrd,
                   projY = v2y * dotProduct/lengthSqrd;

            module = sqrt(pow(projX, 2) + pow(projY, 2)) / sqrt(pow(v2x, 2) + pow(v2y, 2));

            double vNx = v1x - projX, vNy = v1y - projY;
            return sqrt(pow(vNx, 2) + pow(vNy, 2));
        }
        module = 0;
        return 0;
    }
};

/**
 * @brief Classe que representa o mapa do ambiente
 */
class Map
{
    std::vector<std::vector<Cell>> map; /**< Mapa do ambiente. */
    int width; /**< Largura real do mapa. */
    int height; /**< Altura real do mapa. */
    double cellSize; /**< Tamanho da célula. */

    int rowCells; /**< Número de linhas do mapa. */
    int columnCells; /**< Número de colunas do mapa. */

    std::FILE *mapData; /**< Arquivo binário com os dados do mapa. */

    int robotPosX; /**< Posição X do robô no mapa. */
    int robotPosY; /**<  Posição Y do robô no mapa. */
    int robotAngle; /**< Ângulo do robô. */
    std::vector<std::pair<int, int>> sensorPositions; /**< Posição da medição
                                                        do sensor. */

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

        rowCells = height/cellSize;
        columnCells = width/cellSize;

        sensorPositions.resize(SENSORS_PER_SIDE*2);
        map.resize(rowCells);
        for(int c = 0; c < rowCells; ++c)
        {
            map.at(c).resize(columnCells);
        }
        std::cout << "Map size = " << map.size() << " x "
                                   << map.at(0).size() << std::endl;

        // Inicializa a posição das células
        for(int row = 0; row < rowCells; ++row)
        {
            for(int column = 0; column != columnCells; ++column)
            {
                map.at(row).at(column).setPos(row, column);
            }
        }

        robotAngle = robotPosX = robotPosY = 0;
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
            int nSensors = SENSORS_PER_SIDE*2;

            fwrite(&rowCells, sizeof(int), 1, mapData);
            fwrite(&columnCells, sizeof(int), 1, mapData);
            fwrite(&nSensors, sizeof(int), 1, mapData);

            fwrite(&robotPosX, sizeof(int), 1, mapData);
            fwrite(&robotPosY, sizeof(int), 1, mapData);

            for(int n = 0; n < nSensors; ++n)
            {
                fwrite(&sensorPositions.at(n).first, sizeof(int), 1, mapData);
                fwrite(&sensorPositions.at(n).second, sizeof(int), 1, mapData);
            }

            for(int row = 0; row < rowCells; ++row)
            {
                for(int column = 0; column < columnCells; ++column)
                {
                    double belief = map.at(row).at(column).getBel();
                    fwrite(&belief, sizeof(double), 1, mapData);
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
            return ceil(value * rowCells/height);
        return floor(value * rowCells/height);
    }

    /**
     * @brief Faz a atualização das células do mapa baseado na leitura dos
     * sensores e da posição atual do robô
     *
     * @param robotX - Coordenada X do robô na escala real
     * @param robotY - Coordenada Y do robô na escala real
     * @param robotAngle - Ângulo do robô em graus
     * @param frontReadings[SENSORS_PER_SIDE] - Leitura dos sensores frontais
     * @param backReadings[SENSORS_PER_SIDE] - Leitura dos sensores traseiros
     */
    void updateMap(double robotX, double robotY, int robotAngle,
                    SensorDirection *frontReadings[SENSORS_PER_SIDE],
                    SensorDirection *backReadings[SENSORS_PER_SIDE])
    {
        robotX = toMapScale(robotX + width/2);
        robotY = toMapScale(robotY + height/2);

        // Só atualiza quando o robô se mover 1 célula ou girar 20 graus
        if(sqrt(pow(robotX - robotPosX, 2) + pow(robotY - robotPosY, 2)) < 1 &&
                abs(abs(this->robotAngle) - abs(robotAngle)) < 20)
        {
            return;
        }

        robotPosX = robotX;
        robotPosY = robotY;
        this->robotAngle = robotAngle;


        sensorPositions.clear();
        computeSensorReading(frontReadings);
        computeSensorReading(backReadings);

        writeData();
    }

    /**
     * @brief Faz a atualização das células para um conjunto de sensores
     *
     * @param readings[SENSORS_PER_SIDE]
     */
    void computeSensorReading(SensorDirection *readings[SENSORS_PER_SIDE])
    {
        double sensorAngle = 0;
        int sensorEndX = 0, sensorEndY = 0;
        for(int n = 0; n < SENSORS_PER_SIDE; ++n)
        {
            // Projeta a leitura do sensor em X e Y
            sensorAngle = readings[n]->getAngle() - (90.0 - robotAngle);
            sensorEndX = toMapScale(readings[n]->toMeters() * cos(sensorAngle * M_PI/180.0));
            sensorEndY = toMapScale(readings[n]->toMeters() * sin(sensorAngle * M_PI/180.0));

            // Adiciona a leitura do sensor para mostrar no visualizador do mapa
            sensorPositions.push_back(std::pair<int,int>(sensorEndX + robotPosX,
                                                         sensorEndY + robotPosY));

            int directionX = sign(sensorEndX), directionY = sign(sensorEndY);
#ifdef PRINT_INFO
            std::cout << "(rX, rY, sX, sY, sA, sM, sT, dX, dY) = ("
                << robotPosX      << ", " << robotPosY     << ", "
                << sensorEndX  << ", " << sensorEndY << ", " << sensorAngle << ", "
                << readings[n]->toMeters() << ", " << readings[n]->getAngle() << ", "
                << directionX << ", " << directionY << ") -> ";
#endif
            // o offset prolonga a atualização por algumas células a mais
            int row, column, offset = 3;
            for(int perceptionX = 0; abs(perceptionX) <= abs(sensorEndX) + offset; perceptionX += directionX)
            {
                for(int perceptionY = 0; abs(perceptionY) <= abs(sensorEndY) +  offset; perceptionY += directionY)
                {
                    double projModule = 0;
                    row = perceptionY + robotPosY;
                    column = perceptionX + robotPosX;
                    if(row >= rowCells || column >= columnCells || row < 0 || column < 0)
                    {
                        continue;
                    }

                    double distance = map.at(row).at(column).distanceToLine(robotPosY, robotPosX,
                                                                            sensorEndY + robotPosY,
                                                                            sensorEndX + robotPosX,
                                                                            projModule);
                    // Só atualiza as células na reta do sensor
                    if(distance <= 0.0)
                    {
                        double projValue = projModule * readings[n]->toMeters();
#ifdef PRINT_INFO
                        std::cout << "[" << column << "; " << row << "; ";
                        std::cout << readings[n]->calcBel(projValue) << ":" << projValue << "] ";
#endif
                        map.at(row).at(column).updateBel(readings[n]->calcBel(projValue,
                                                                              readings[n]->toMeters() < 5));
                    }
                }
            }
#ifdef PRINT_INFO
            std::cout << "\n";
#endif
        }
    }

    /**
     * @brief Mostra o mapa no terminal
     */
    void showMap()
    {
        for(int row = 0; row < rowCells; ++row)
        {
            std::cout << "| ";
            for(int column = 0; column != columnCells; ++column)
            {
                std::cout << round(map.at(row).at(column).getBel()*100)/100.0 << " ";
            }
            std::cout << " |\n";
        }
    }
};

/**
 * @brief Classe que lida com a leitura dos sensores e toma as decisões de como
 * o robô deve movimentar-se pelo ambiente.
 */
class Navigation
{
    DistanceSensor *frontSensors[SENSORS_PER_SIDE]; /**< Sensores dianteiros. */
    DistanceSensor *backSensors[SENSORS_PER_SIDE]; /**< Sensores traseiros. */

    SensorDirection *frontReading[SENSORS_PER_SIDE]; /**< Leitura dos sensores dianteiros. */
    SensorDirection *backReading[SENSORS_PER_SIDE]; /**< Leitura dos sensores traseiros. */

    RobotMotion *robotMotion; /**< Referência para o objeto de movimentação do robô. */

    bool commandSent; /**< Faz com que o robô não fique mudando de decisão (se
                        deve virar pra direta/esquerda)*/
    ROBOT_BEHAVIOR currentBehavior; /**< Comportamento atual do robô. */
    std::vector<double> lastObstacle; /**< Leitura dos sensores no momento em
                                        que foi detectado um obstáculo. */

    Map *envMap; /**< Mapa do ambiente. */

    // Ordem de leitura dos sensores (3 de cada vez)
    //   0 1 2 3 4 5 6 7
    // 0 x - - x - - x -
    // 1 - x - - x - - x
    // 2 - - x - - x - -
    int currentReading; /**< Controla a leitura dos sensores para evitar crosstalk. */

public:
    /**
     * @brief Inicializa o objeto de navegação.
     *
     * @param robot - Referência para o objeto de movimentação do robô.
     */
    Navigation(RobotMotion *robot)
    {
        currentReading = 0;
        robotMotion = robot;

        commandSent = false;
        currentBehavior = MOVE;
        lastObstacle = std::vector<double>(SENSORS_PER_SIDE, 0);

        double angleStep = 20, angleDelta = 0;
        const double frontStart = 180.0,
                      backStart = 0;

        for(int n = 0; n < SENSORS_PER_SIDE; ++n)
        {
            if(n == 0)
            {
                angleStep = 0;
            }
            else if(n == 1 || n == SENSORS_PER_SIDE - 1)
            {
                angleStep = 40;
            }
            else
            {
                angleStep = 20;
            }
            angleDelta += angleStep;
            frontReading[n] = new SensorDirection(frontStart - angleDelta, Type::LASER);
            backReading[n]  = new SensorDirection(backStart - angleDelta, Type::LASER);

            lastObstacle[n] = 0;
        }

        envMap = new Map(10, 10, 0.1);
    }

    /**
     * @brief Destrói os ponteiros alocados.
     */
    ~Navigation()
    {
        for(int n = 0; n < SENSORS_PER_SIDE; ++n)
        {
            delete frontReading[n];
            delete backReading[n];
        }
        delete envMap;
    }

    /**
     * @brief Recebe e inicializa os sensores dianteiros.
     *
     * @param sensorId - ID do sensor (0 - 8)
     * @param timeStep - Timestep da simulação (utilizado na inicialização do sensor).
     * @param sensor - Sensor que será atribuído.
     */
    void setFrontSensor(int sensorId, int timeStep, DistanceSensor *sensor)
    {
        frontSensors[sensorId] = sensor;
        frontSensors[sensorId]->enable(timeStep);
        //         showLookupTable(sensor);
    }

    /**
     * @brief Mostra a lookup table do sensor
     *
     * A lookup table define como a resposta do sensor é convertida para uma
     * distância em metros.
     *
     * @param sensor
     */
    void showLookupTable(DistanceSensor *sensor)
    {
        const double *lookupTable = sensor->getLookupTable();
        int tableSz = sensor->getLookupTableSize();
        std::cout << "Sensor type = " << sensor->getType() << "\n";

        for(int n = 0; n < tableSz; ++n)
        {
            for(int i = 0; i < 3; ++i)
            {
                std::cout << *(lookupTable + i + n*3) << " ";
            }
            std::cout << "\n";
        }
        std::cout << "\n\n";
    }

    /**
     * @brief Recebe e inicializa os sensores traseiros.
     *
     * @param sensorId - ID do sensor (9 - 15)
     * @param timeStep - Timestep da simulação (utilizado na inicialização do sensor).
     * @param sensor - Sensor que será atribuído.
     */
    void setBackSensor(int sensorId, int timeStep, DistanceSensor *sensor)
    {
        backSensors[sensorId] = sensor;
        backSensors[sensorId]->enable(timeStep);
    }

    /**
     * @brief Faz a leitura dos sensores e calcula a ação de controle quando
     * todos tiverem sido atualizados..
     *
     * @param robotX - Posição X do robô no ambiente.
     * @param robotY - Posição Y do robô no ambiente.
     * @param robotAngle - Ângulo do robô.
     */
    void updateSensorValues(double robotX, double robotY, int robotAngle)
    {
        const short int readingInterval = 3;
        for(short int n = currentReading; n < SENSORS_PER_SIDE; n += readingInterval)
        {
            frontReading[n]->updateModule(frontSensors[n]->getValue());
            backReading[n]->updateModule(backSensors[n]->getValue());
        }

        currentReading++;
        // Todos os sensores foram lidos
        if(currentReading > 2)
        {
            currentReading = 0;
            //             showSensorValues();
            //             envMap->showMap();
        }
        envMap->updateMap(robotX, robotY, robotAngle, frontReading, backReading);
        calculateMotionDirection();
    }

    /**
     * @brief Calcula a ação de controle do robô (para onde ele tem que ir).
     */
    void calculateMotionDirection()
    {
#ifndef MOVE_ROBOT
        robotMotion->moveForward(0);
        return;
#endif
        SensorDirection closestSensor = SensorDirection::getClosestSensor(frontReading, SENSORS_PER_SIDE);
        SensorDirection closestRearSensor = SensorDirection::getClosestSensor(backReading, SENSORS_PER_SIDE);

        int maneuverVelocity = 1;
        if(closestSensor.getModule() > 880 && currentBehavior == MOVE)
        {
            currentBehavior = AVOID_OBSTACLE;
            // Salva as leituras feitas no momento da detecção do obstáculo
            for(short int n = 0; n < SENSORS_PER_SIDE; ++n)
            {
                lastObstacle[n] = frontReading[n]->getModule();
            }
        }

        switch (currentBehavior)
        {
            case MOVE:
                robotMotion->moveForward(4);
                break;

            case AVOID_OBSTACLE:
                avoidObstacle(closestSensor, closestRearSensor,
                        maneuverVelocity);
                break;
        }
    }

    /**
     * @brief Desvia do ultimo obstáculo detectado como estando muito próximo
     *
     * @param closestSensor - Leitura de distância frontal mais próxima.
     * @param closestRearSensor - Leitura de distância traseira mais próxima.
     * @param velocity - Velocidade para executar o desvio.
     */
    void avoidObstacle(SensorDirection closestSensor,
            SensorDirection closestRearSensor, double velocity)
    {
        std::vector<double> currentObstacle = SensorDirection::moduleToVector(frontReading, SENSORS_PER_SIDE);
        double previousSum = std::accumulate(lastObstacle.begin(), lastObstacle.end(), 0),
               currentSum  = std::accumulate(currentObstacle.begin() + 2, currentObstacle.end() - 2, 0);

        if(currentSum >= 0.5 * previousSum)
        {
            if(!commandSent)
            {
                if(closestSensor.getAngle() > 90)
                {
                    robotMotion->rotate(velocity);
                }
                else if(closestSensor.getAngle() <= 90)
                {
                    robotMotion->rotate(-velocity);
                }
                commandSent = true;
            }
        }
        else
        {
            currentBehavior = MOVE;
            commandSent = false;
        }
    }

    /**
     * @brief Mostra o valore dos sensores.
     */
    void showSensorValues()
    {
        std::cout << "Front = [";
        for(int n = 0; n < SENSORS_PER_SIDE; ++n)
        {
            std::cout << frontReading[n]->getModule() << " ";
        }
        std::cout << "] ";

        std::cout << "Back = [";
        for(int n = 0; n < SENSORS_PER_SIDE; ++n)
        {
            std::cout << backReading[n]->getModule() << " ";
        }
        std::cout << "]\n";
    }

};


int main(int argc, char **argv)
{
    // create the Robot instance.
    Supervisor *robot = new Supervisor();
    Node *robotNode = robot->getSelf();

    // get the time step of the current world.
    int timeStep = (int)robot->getBasicTimeStep();

    // Inicializa os objetos de controle do robô e navegação
    RobotMotion robotMotion;
    Navigation robotNavigation(&robotMotion);

    // Inicializa as rodas do robô
    robotMotion.setWheel(FRONT_RIGHT, robot->getMotor("front right wheel"));
    robotMotion.setWheel(BACK_RIGHT, robot->getMotor("back right wheel"));
    robotMotion.setWheel(BACK_LEFT, robot->getMotor("back left wheel"));
    robotMotion.setWheel(FRONT_LEFT, robot->getMotor("front left wheel"));

    // Inicializa os sensores do robô
    for(int n = 0; n < SENSORS_PER_SIDE; ++n)
    {
        robotNavigation.setFrontSensor(n, timeStep,
                robot->getDistanceSensor("so" + std::to_string(n)));
        robotNavigation.setBackSensor(n, timeStep,
                robot->getDistanceSensor("so" + std::to_string(n+SENSORS_PER_SIDE)));
    }

    // Main loop:
    // - perform simulation steps until Webots is stopping the controller
    double robotAngle = 0;
    while (robot->step(timeStep) != -1)
    {
        const double *position = robotNode->getPosition();
        // Retorna a matriz de rotação (R) do robô, a partir daí, basta ler o
        // vetor de rotação correto para pegar o ângulo de orientação do robô
        //     | ux vx wx |
        // R = | uy vy wy |
        //     | uz vz wz |
        const double *rotation = robotNode->getOrientation();

        robotAngle = atan2(rotation[0], rotation[6]) * 180.0/M_PI;
        robotNavigation.updateSensorValues(position[2], position[0], robotAngle);
    };

    // Enter here exit cleanup code.
    delete robot;
    return 0;
}
