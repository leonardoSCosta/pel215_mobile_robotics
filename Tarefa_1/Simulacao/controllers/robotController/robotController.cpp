// File:          robotController.cpp
// Date:
// Description:
// Author:
// Modifications:

#include <webots/Robot.hpp>
#include <webots/Motor.hpp>
#include <webots/DistanceSensor.hpp>

#include <limits>
#include <string>
#include <iostream>
#include <math.h>
#include <vector>
#include <numeric>

// All the webots classes are defined in the "webots" namespace
using namespace webots;

// This is the main program of your controller.
// It creates an instance of your Robot instance, launches its
// function(s) and destroys it at the end of the execution.
// Note that only one instance of Robot should be created in
// a controller program.
// The arguments of the main function can be specified by the
// "controllerArgs" field of the Robot node

/**
 * @brief Quantidade de sensore em cada lado do robô
 */
#define SENSORS_PER_SIDE 8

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

/**
 * @brief Modela os sensore de ultrassom como um vetor com módulo e ângulo.
 */
class SensorDirection
{
    std::vector<double> previousValues;/**< Vetor para cálculo da média dos
                                         valores lidos pelo sensor. */
    double sensorModule;/**< Valor médio da leitura do sensor. */
    double sensorAngle;/**< Ângulo de posição do sensor no robô em graus. */

public:
    /**
     * @brief Constrói um objeto sensor.
     *
     * @param angle - Posição angular do sensor no robô.
     */
    SensorDirection(double angle = 0)
    {
        previousValues.clear();
        sensorModule = 0;
        sensorAngle = angle;
    }

    /**
     * @brief Atualiza a leitura atual(módulo) do sensor fazendo a média entre
     * as últimas n amostras.
     *
     * @param module - Leitura atual.
     */
    void updateModule(double module)
    {
        const short int nSamples = 2;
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
     * @brief Retorna o posicionamento angular do sensor em graus.
     *
     * @return
     */
    double getAngle() const
    {
        return sensorAngle;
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

        const double angleStep = 22.5;
        const double frontStart = 180.0,
                      backStart = 0;

        // Pula o 90 graus
        int skip = 0;
        for(int n = 0; n < SENSORS_PER_SIDE; ++n)
        {
            if(n == 4)
            {
                skip = 1;
            }

            frontReading[n] = new SensorDirection(frontStart - (n + skip) * angleStep);
            backReading[n]  = new SensorDirection(backStart - (n + skip) * angleStep);
            lastObstacle[n] = 0;
        }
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
     */
    void updateSensorValues()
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
            showSensorValues();
        }
        calculateMotionDirection();
    }

    /**
     * @brief Calcula a ação de controle do robô (para onde ele tem que ir).
     */
    void calculateMotionDirection()
    {
        SensorDirection closestSensor = SensorDirection::getClosestSensor(frontReading, SENSORS_PER_SIDE);
        SensorDirection closestRearSensor = SensorDirection::getClosestSensor(backReading, SENSORS_PER_SIDE);

        int maneuverVelocity = 3;
        if(closestSensor.getModule() > 900 && currentBehavior == MOVE)
        {
            std::cout << "Avoid obstacle\n";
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
                robotMotion->moveForward(6);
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
        double previousSum = std::accumulate(lastObstacle.begin(),
                                             lastObstacle.end(), 0),
               currentSum  = std::accumulate(currentObstacle.begin(),
                                             currentObstacle.end(), 0);

        if(currentSum >= 0.8 * previousSum)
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
            std::cout << "Obstacle avoided\n";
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
    Robot *robot = new Robot();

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
    while (robot->step(timeStep) != -1)
    {
        // Read the sensors:
        robotNavigation.updateSensorValues();
    };

    // Enter here exit cleanup code.

    delete robot;
    return 0;
}
