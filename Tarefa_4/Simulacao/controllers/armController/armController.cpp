// File:          armController.cpp
// Date:
// Description:
// Author:
// Modifications:

#include <cmath>
#include <webots/Robot.hpp>
#include <webots/Motor.hpp>
#include <webots/PositionSensor.hpp>

#include <limits>
#include <string>
#include <iostream>
#include <math.h>
#include <vector>
#include <numeric>

// All the webots classes are defined in the "webots" namespace
using namespace webots;
#define N_JOINTS 7
// Para usar a movimentação com o PID é só definir esta macro, mas no final não
// foi necessário
// #define USE_PID

/**
 * @brief Classe para definir uma posição 3D
 */
class Pos
{
public:
    double x;
    double y;
    double z;

    /**
     * @brief Construtor
     *
     * @param _x
     * @param _y
     * @param _z
     */
    Pos(double _x, double _y, double _z)
    {
        x = _x;
        y = _y;
        z = _z;
    }

    /**
     * @brief Atualiza o valor da posição
     *
     * @param _other
     */
    void vUpdate(Pos _other)
    {
        x = _other.x;
        y = _other.y;
        z = _other.z;
    }

    /**
     * @brief Calcula a distância de um ponto para outro
     *
     * @param _other
     *
     * @return
     */
    double distanceTo(Pos _other)
    {
        return sqrt(pow(x - _other.x, 2) + pow(y - _other.y, 2) +
                    pow(z - _other.z, 2));
    }
};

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
        error = setpoint - feedback;
        errorSum.insert(errorSum.begin(), error);

        if(errorSum.size() > integralWindow)
        {
            errorSum.pop_back();
        }

        double integral = accumulate(errorSum.begin(), errorSum.end(), 0);
        double u = kp*error + ki*integral + kd*(error - previousError);

        previousError = error;
        return u;
    }
};

/**
 * @brief Classe que modela uma junta
 */
class Joint
{
    double targetPosition; /**< Posição destino da junta. */
    Motor *jointMotor; /**< Motor da junta. */
    PositionSensor *jointSensor; /**< Sensor da junta. */

public:
#ifdef USE_PID
    PID jointController; /**< Controlador PID para fazer o controle da
                           movimentação da junta. */
#endif

    /**
     * @brief Construtor
     *
     * @param _motor
     * @param _sensor
     * @param _period - Tempo de amostragem da simulação
     */
    Joint(Motor *_motor, PositionSensor *_sensor, int _period)
    {
        targetPosition = 0;
        jointMotor = _motor;
        jointSensor = _sensor;
#ifdef USE_PID
        jointMotor->setPosition(std::numeric_limits<double>::infinity());
        jointController.setPID(1.4, 0.4, 0);
#endif
        jointSensor->enable(_period);
    }

    /**
     * @brief Movimenta a junta para a posição desejada (targetPosition)
     */
    void vMove()
    {
#ifdef USE_PID
        double u = jointController.getControlEffort(targetPosition,
                jointSensor->getValue());
        jointMotor->setVelocity(fmin(u, 2.0)); // vMax = 2
#endif
        jointMotor->setPosition(targetPosition);
    }

    /**
     * @brief Atribui uma nova posição desejada
     *
     * @param _position - Posição em radianos.
     */
    void vSetTargetPosition(double _position)
    {
        if(_position > jointMotor->getMaxPosition())
        {
            std::cout << "Posição inválida MAX! " << _position << ", "
                      << jointMotor->getName() << "\n";
            _position = jointMotor->getMaxPosition();
        }
        else if(_position < jointMotor->getMinPosition())
        {
            std::cout << "Posição inválida MIN! " << _position << ", "
                      << jointMotor->getName() << "\n";
            _position = jointMotor->getMinPosition();
        }

        targetPosition = _position;
    }

    /**
     * @brief Retorna a posição atual da junta
     *
     * @return
     */
    double dGetJointPosition() const
    {
        return jointSensor->getValue();
    }

};

/**
 * @brief Classe que realiza a movimentação do robô
 */
class RobotMotion
{
    Pos *endPosition; /**< Posição destino do robô. */
    Joint *joints[N_JOINTS]; /**< Juntas do robô. */

    /**
     * @brief Faz o cálculo da cinemática inversa
     */
    void vInverseKinematics()
    {
        double theta[N_JOINTS] = {0, 0, 0, 0, -3, -1.22, 1.22};
        const double L1 = 0.190, L2 = 0.190, L3 = 0.139, L4 = 0.2734;
        double R1 = 0, Ra = 0, phi1 = 0, phi2 = 2, phi3 = 0;

        theta[0] = atan2(endPosition->y, endPosition->x);
        if(theta[0] < 0)
            theta[0] += 2.0*M_PI;

        R1 = sqrt(pow(endPosition->x, 2) + pow(endPosition->y, 2));
        phi1 = atan2((endPosition->z - L1), R1);
        theta[1] = - (120.0*M_PI/180.0 - phi1);

        Ra = sqrt(pow(R1 - L2*cos(phi1), 2) +
                  pow(endPosition->z - L1 - L2*sin(phi1), 2));
        phi2 = acos((pow(L4, 2) - pow(Ra, 2) - pow(L3, 2))/(-2*Ra*L3));
        theta[2] = 130.0*M_PI/180.0 - phi2;

        phi3 = acos((pow(Ra, 2) - pow(L4, 2) - pow(L3, 2))/(-2*L4*L3));
        theta[3] = -(phi3 - 40.0*M_PI/180.0);
        if(theta[3] > 0)
            theta[3] = 0;

        std::cout << "Theta = [";
        for(uint n = 0; n < N_JOINTS; ++n)
        {
            std::cout << theta[n] << ", ";
            joints[n]->vSetTargetPosition(theta[n]);
        }
        std::cout << "]\n";
    }

public:

    /**
     * @brief Construtor
     *
     * @param _robot
     */
    RobotMotion(Robot *_robot)
    {

        // Inicializa as juntas e os sensores
        std::string jointNames[N_JOINTS] = {"base", "upperarm", "forearm",
                                            "wrist", "rotational_wrist",
                                            "left_gripper", "right_gripper"};
        std::string sensorNames[N_JOINTS] = {"base_sensor", "upperarm_sensor",
                                             "forearm_sensor", "wrist_sensor",
                                             "rotational_wrist_sensor", "left_gripper_sensor",
                                             "right_gripper_sensor"};
        for(uint n = 0; n < N_JOINTS; ++n)
        {
            joints[n] = new Joint(_robot->getMotor(jointNames[n]),
                                  _robot->getPositionSensor(sensorNames[n]),
                                  _robot->getBasicTimeStep());
        }
        endPosition = new Pos(0, 0, 0.6);
    }

    /**
     * @brief Destrutor
     */
    ~RobotMotion()
    {
        for(uint n = 0; n < N_JOINTS; ++n)
        {
            delete joints[n];
        }
        delete endPosition;
    }

    /**
     * @brief Movimenta o robô
     */
    void vRun()
    {
        for(uint n = 0; n < N_JOINTS; ++n)
        {
            joints[n]->vMove();
        }
    }

    /**
     * @brief Define uma posição para o robô ir
     *
     * @param _position
     */
    void vMoveTo(Pos _position)
    {
        if(endPosition->distanceTo(_position) > 0)
        {
            std::cout << "Moving to (" << _position.x << ", "
                                       << _position.y << ", "
                                       << _position.z << ")\n";
            endPosition->vUpdate(_position);
            vInverseKinematics();
        }
    }
};

// The arguments of the main function can be specified by the
// "controllerArgs" field of the Robot node
int main(int argc, char **argv)
{
    // create the Robot instance.
    Robot *robot = new Robot();
    RobotMotion armMotion(robot);

    // get the time step of the current world.
    int timeStep = (int)robot->getBasicTimeStep();
    double t = 0, dt = 5;

    // Main loop:
    // - perform simulation steps until Webots is stopping the controller
    while (robot->step(timeStep) != -1)
    {
        armMotion.vRun();
        if(t >= 0 && t < dt)
        {
            armMotion.vMoveTo(Pos(0.3, 0.3, 0.15)); // 1
        }
        else if(t > dt && t < 2*dt)
        {
            armMotion.vMoveTo(Pos(0, 0, 0.6)); // Home
        }
        else if(t > 2*dt && t < 3*dt)
        {
            armMotion.vMoveTo(Pos(-0.5, 0.1, 0.33)); // 2
        }
        else if(t > 3*dt && t < 4*dt)
        {
            armMotion.vMoveTo(Pos(0, 0, 0.6)); // Home
        }
        else if(t > 4*dt && t < 5*dt)
        {
            armMotion.vMoveTo(Pos(0, -0.35, 0.55)); // 3
        }
        else
        {
            armMotion.vMoveTo(Pos(0, 0, 0.6)); // Home
        }
        t += timeStep/1e3;
    };

    // Enter here exit cleanup code.

    delete robot;
    return 0;
}
