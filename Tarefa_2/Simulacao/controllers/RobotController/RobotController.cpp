// File:          RobotController.cpp
// Date:
// Description:
// Author:
// Modifications:

// You may need to add webots include files such as
// <webots/DistanceSensor.hpp>, <webots/Motor.hpp>, etc.
// and/or to add some other includes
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

/**
 * @brief Quantidade de sensore em cada lado do robô
 */
#define SENSORS_PER_SIDE 8

/**
 * @brief Fundo de escala do sensor
 */
#define SENSOR_MAX_VALUE 1024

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
 * @brief Estados da máquina de estados que controla o robô.
 */
typedef enum ROBOT_STATES
{
    GO_FORWARD = 0,
    TURN_LEFT
}ROBOT_STATES;

/**
 * @brief Classe para implementação do controlador PID
 */
class PID
{
    double kp; /**< Ganho proporcional. */
    double ki; /**< Ganho integral. */
    double kd; /**< Ganho derivativo. */

    unsigned int integralWindow; /**< Janela de integração. Somente as n
                                   ultimas amostras serão somadas. */
    std::vector<double> errorSum; /**< Vetor para armazenar os valores que
                                    serão somados (integrados). */
    double previousError; /**< Error anterior para cálculo da derivada. */
    double error; /**< Erro atual. */

public:
    PID()
    {
        integralWindow = 15;
        previousError  = 0;
        error          = 0;
        kp = ki = kd   = 0;

        errorSum = std::vector<double>(integralWindow, 0);
    }

    /**
     * @brief Configura os ganhos Kp Ki e Kd.
     *
     * @param _kp
     * @param _ki
     * @param _kd
     */
    void setPID(double _kp, double _ki, double _kd)
    {
        kp = _kp;
        ki = _ki;
        kd = _kd;
    }

    /**
     * @brief Calcula o esforço de controle.
     *
     * @param setpoint - Setpoint atual.
     * @param feedback - Realimentação atual (leitura de distância).
     *
     * @return
     */
    double getControlEffort(double setpoint, double feedback)
    {
        error = feedback - setpoint;
        errorSum.insert(errorSum.begin(), error);

        if(errorSum.size() > integralWindow)
        {
            errorSum.pop_back();
        }

        double integral = accumulate(errorSum.begin(), errorSum.end(), 0);
        double u = kp*error + ki*integral + kd*(error - previousError);

        previousError = error;
//         std::cout << "(Err, Int, u) = (" << error << ", " << integral << ", " << u << ")\n";
        return u;
    }
};

class RobotController
{
    PID *rightWallPID; /**< PID para controle da distância que o robô fica da
                         parede da direita. */
    double currentSetpoint; /**< Distância que o robô deve ficar da parede
                              direita. */

    Robot *robot; /**< Objeto do robô para pegar o timestep da simulação. */

    DistanceSensor *frontSensors[SENSORS_PER_SIDE]; /**< Sensores dianteiros. */
    std::vector<double> frontValues; /**< Leitura dos sensores da frente. */
    short int currentReading; /**< Ordem de leitura dos sensores. */

    Motor *motors[N_WHEELS];/**< Motores do robô */

    int turnTimestep; /**< Contador de tempo para fazer o robô girar. */
    bool turnComplete; /**< Indica se o robô deu uma volta completa. */

    int forwardVelocity; /**< Velocidade padrão para o robô ir para frente. */

    ROBOT_STATES currentState; /**< Estado atual da máquina de estados. */

public:
    RobotController(Robot *_robot)
    {
        turnTimestep    = 0;
        turnComplete    = false;
        forwardVelocity = 3;
        currentReading  = 0;
        currentState    = GO_FORWARD;
        currentSetpoint = 200;

        robot = _robot;

        rightWallPID = new PID();
        rightWallPID->setPID(0.03, 0.008, 0);

        frontValues = std::vector<double>(SENSORS_PER_SIDE, 0);
    }

    ~RobotController()
    {
        delete rightWallPID;
    }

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
    }

    /**
     * @brief Faz com que o robô vire
     *
     * @param velocity - Velocidade da manobra em m/s.
     */
    void turn(double velocity)
    {
        for(short int n = FRONT_RIGHT; n < BACK_LEFT; ++n)
        {
            motors[n]->setVelocity(forwardVelocity);
        }
        for(short int n = BACK_LEFT; n < N_WHEELS; ++n)
        {
            // Limita a velocidade máxima
            double totalVelocity = forwardVelocity + velocity;
            if(std::abs(totalVelocity) > 6)
            {
                totalVelocity = 6 * std::abs(totalVelocity + 0.01)/(totalVelocity + 0.01);
            }
            motors[n]->setVelocity(totalVelocity);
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
            motors[n]->setVelocity(velocity);
        }
        for(short int n = BACK_LEFT; n < N_WHEELS; ++n)
        {
            motors[n]->setVelocity(-velocity);
        }
    }

    /**
     * @brief Faz o robô virar 90 graus para a esquerda
     *
     * @return
     */
    bool turn90Degrees()
    {
        int turnConstant = 1400;
        if(!turnComplete)
        {
            turnTimestep += robot->getBasicTimeStep();
            rotate(3);
        }

        if(turnTimestep >= turnConstant)
        {
            turnComplete = true;
            stop();
            std::cout << "Turned 90 degrees\n";
        }

        return turnComplete;
    }

    /**
     * @brief Reseta as variáveis utilizadas para o robô dar um giro de 90
     * graus.
     *
     * Isso é utilizado pra que o robô não fique girando várias vezes.
     */
    void resetTurn()
    {
        turnComplete = false;
        turnTimestep = 0;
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

    /**
     * @brief Faz a leitura dos sensores
     */
    void readSensors()
    {
        const short int readingInterval = 3;
        for(short int n = currentReading; n < SENSORS_PER_SIDE; n += readingInterval)
        {
            frontValues.at(n) = frontSensors[n]->getValue();
        }
        currentReading++;

        // Todos os sensores foram lidos
        if(currentReading > 2)
        {
            currentReading = 0;
//             showSensorValues();
        }
    }

    /**
     * @brief Mostra o valor dos sensores.
     */
    void showSensorValues()
    {
        std::cout << "Front = [";
        for(int n = 0; n < SENSORS_PER_SIDE; ++n)
        {
            std::cout << frontValues.at(n) << " ";
        }
        std::cout << "] ";
    }

    /**
     * @brief Encontra a maior leitura de distância das paredes (direita e
     * esquerda) e ajusta o setpoint caso tenha alguma parede na esquerda.
     *
     * @return Distância da parede da direita.
     */
    double getWallReading()
    {
        double maxRightReading = 0, maxLeftReading = 0;

        for(short int n = 6; n <= 7; ++n)// so6 e so7
        {
            maxRightReading = std::max(maxRightReading, frontValues.at(n));
        }

        for(short int n = 0; n <= 1; ++n)// so0 e so1
        {
            maxLeftReading = std::max(maxLeftReading, frontValues.at(n));
        }

        maxRightReading = SENSOR_MAX_VALUE - maxRightReading;
        maxLeftReading  = SENSOR_MAX_VALUE - maxLeftReading;

        // Ajuste do setpoint
        if(maxLeftReading < 300)
        {
            currentSetpoint = 100;
        }
        else if(maxLeftReading > 500)
        {
            currentSetpoint = 200;
        }

        return maxRightReading;
    }

    /**
     * @brief Checa se o robô vai colidir com alguma parede na frente e muda o
     * estado atual se for colidir.
     */
    void checkFrontCollision()
    {
        // Os sensores so3 e so5 também poderiam ser considerados mas não
        // funcionou muito bem
        double maxReading = 0;

        for(short int n = 3; n <= 4; ++n)// so3 e so4
        {
            maxReading = std::max(maxReading, frontValues.at(n));
        }

        maxReading = SENSOR_MAX_VALUE - maxReading; // Calcula a distância

        if(maxReading < 100 && currentState != TURN_LEFT)
        {
            resetTurn();
            currentState = TURN_LEFT;
            std::cout << "Avoid wall in front (" << maxReading << ")\n";
        }
    }

    /**
     * @brief Função principal, faz a leitura dos sensores, checa se vai
     * acontecer alguma colisão e executa a máquina de estados.
     */
    void run()
    {
        readSensors();
        checkFrontCollision();

        switch(currentState)
        {
            case GO_FORWARD:
            {
                turn(rightWallPID->getControlEffort(currentSetpoint, getWallReading()));
            }break;

            case TURN_LEFT:
            {
                if(turn90Degrees())
                {
                    currentState = GO_FORWARD;
                }
            }break;
        }
    }

};

// This is the main program of your controller.
// It creates an instance of your Robot instance, launches its
// function(s) and destroys it at the end of the execution.
// Note that only one instance of Robot should be created in
// a controller program.
// The arguments of the main function can be specified by the
// "controllerArgs" field of the Robot node
int main(int argc, char **argv)
{
    // create the Robot instance.
    Robot *robot = new Robot();

    // get the time step of the current world.
    int timeStep = (int)robot->getBasicTimeStep();

    // Inicializa os motores do robô
    RobotController robotController(robot);
    robotController.setWheel(FRONT_RIGHT, robot->getMotor("front right wheel"));
    robotController.setWheel(BACK_RIGHT, robot->getMotor("back right wheel"));
    robotController.setWheel(BACK_LEFT, robot->getMotor("back left wheel"));
    robotController.setWheel(FRONT_LEFT, robot->getMotor("front left wheel"));

    // Inicializa os sensores do robô
    for(int n = 0; n < SENSORS_PER_SIDE; ++n)
    {
        robotController.setFrontSensor(n, timeStep,
                robot->getDistanceSensor("so" + std::to_string(n)));
    }

    // Main loop:
    // - perform simulation steps until Webots is stopping the controller
    while (robot->step(timeStep) != -1)
    {
        robotController.run();
    };

    // Enter here exit cleanup code.
    delete robot;
    return 0;
}
