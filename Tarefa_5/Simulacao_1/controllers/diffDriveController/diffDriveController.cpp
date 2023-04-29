// File:          diffDriveController.cpp
// Date:
// Description:
// Author:
// Modifications:

// You may need to add webots include files such as
// <webots/DistanceSensor.hpp>, <webots/Motor.hpp>, etc.
// and/or to add some other includes
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <utility>
#include <webots/Robot.hpp>
#include <webots/Motor.hpp>

#include <limits>
#include <string>
#include <iostream>
#include <math.h>
#include <vector>
#include <numeric>

// All the webots classes are defined in the "webots" namespace
using namespace webots;

/**
 * @brief Classe para movimentação do robô diferencial
 */
class DiffMotion
{
    Motor *leftMotor; /**< Objeto do motor esquerdo */
    Motor *rightMotor; /**< Objeto do motor direito */

    double motionRadius; /**< Raio (R) da trajetória [m] */

    double r; /**< Raio da roda [m] */
    double L; /**< Largura do robô [m] */

    /**
     * @brief Faz o cálcula da velocidade de cada roda
     *
     * @param _vr - Velocidade da roda direita [m/s]
     * @param _vl - Velocidade da roda esquerda [m/s]
     */
    void vCalculateVelocities(double &_vr, double &_vl)
    {
        // (Vr - Vl) / L = Vr / (R + L/2) -> Vr - L*(Vr / (R + L/2)) = Vl
        _vr = 6.2*r;
        _vl = _vr - L * (_vr / (motionRadius + L/2.0));
    }

public:
    /**
     * @brief Construtor
     *
     * @param _left - Motor da esquerda
     * @param _right - Motor da direita
     */
    DiffMotion(Motor *_left, Motor *_right)
    {
        leftMotor  = _left;
        rightMotor = _right;

        leftMotor->setPosition(std::numeric_limits<double>::infinity());
        rightMotor->setPosition(std::numeric_limits<double>::infinity());

        motionRadius = 0;
        r = 0.0205;
        L = 0.0572;
    }

    /**
     * @brief Define o raio da trajetória
     *
     * @param _radius - Raio [m]
     */
    void vSetMotionRadius(double _radius)
    {
        motionRadius = _radius;
    }

    /**
     * @brief Movimenta o robô pela trajetória definida
     */
    void vMove()
    {
        double vr, vl;
        vCalculateVelocities(vr, vl);

        leftMotor->setVelocity(vl/r);
        rightMotor->setVelocity(vr/r);
    }
};

int main(int argc, char **argv)
{
    // create the Robot instance.
    Robot *robot = new Robot();
    // get the time step of the current world.
    int timeStep = (int)robot->getBasicTimeStep();

    DiffMotion motion(robot->getMotor("left wheel motor"),
                      robot->getMotor("right wheel motor"));
    motion.vSetMotionRadius(0.5*1); // 1m
//     motion.vSetMotionRadius(0.5*2); // 2m
//     motion.vSetMotionRadius(0.5*3); // 3m
//     motion.vSetMotionRadius(0.5*4); // 4m

    // Main loop:
    // - perform simulation steps until Webots is stopping the controller
    while(robot->step(timeStep) != -1)
    {
        motion.vMove();
    };

    // Enter here exit cleanup code.
    delete robot;
    return 0;
}
