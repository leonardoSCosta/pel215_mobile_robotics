// File:          robotController.cpp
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
 * @brief Classe para movimentação do robô omnidirecional
 */
class RobotMotion
{
    Motor *motors[4]; /**< Objetos dos motores */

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
    void vCalculateVelocities(double _w[4])
    {
        int signVy[]  = {-1, 1, 1, -1},
            signABw[] = {-1, 1, -1, 1};
        double Vx = v * cos(theta),
               Vy = v * sin(theta);

        for(uint n = 0; n < 4; ++n)
        {
            _w[n] = (Vx + signVy[n] * Vy + signABw[n] * a * w + signABw[n] * b * w)/R;
            // Limita a velocidade máxima enviada para o motor
            _w[n] = abs(_w[n] + 0.01)/(_w[n] + 0.01)*fmin(abs(_w[n]),
                                                          motors[n]->getMaxVelocity());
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
    }

    /**
     * @brief Define o ângulo de movimentação
     *
     * @param _angle - Ângulo em graus
     */
    void vSetMotionAngle(double _angle)
    {
        theta = M_PI*_angle/180.0;
    }

    /**
     * @brief Define a velocide de translação e rotação
     *
     * @param _v - Velocidade de translação [m/s]
     * @param _w - Velocidade de rotação [rad/s]
     */
    void vSetVelocity(double _v, double _w)
    {
        v = _v;
        w = _w;
    }

    /**
     * @brief Movimenta o robô
     */
    void vMove()
    {
        double vel[4];
        vCalculateVelocities(vel);

        for(uint n = 0; n < 4; ++n)
        {
            motors[n]->setVelocity(vel[n]);
        }
    }
};

int main(int argc, char **argv)
{
    // create the Robot instance.
    Robot *robot = new Robot();
    RobotMotion robotMotion(robot->getMotor("wheel2"),
                            robot->getMotor("wheel1"),
                            robot->getMotor("wheel4"),
                            robot->getMotor("wheel3"));

    // get the time step of the current world.
    int timeStep = (int)robot->getBasicTimeStep();
    double t = 0, v = 0.5;

    robotMotion.vSetVelocity(v, 0);
    const double tR = 1.8/v, t45 = 1.8*sqrt(2)/v;

    const double t1 = tR     , t2 = t45 + t1, t3 = tR + t2, t4 = t45 + t3,
                 t5 = tR + t4, t6 = t45 + t5, t7 = tR + t6, t8 = t45 + t7;
    // Main loop:
    // - perform simulation steps until Webots is stopping the controller
    while (robot->step(timeStep) != -1)
    {
        //   ___
        //  /   \
        //  |   |
        //  \___/
        if(t < t1)
            robotMotion.vSetMotionAngle(0); // ___
        else if(t >= t1 && t < t2)
            robotMotion.vSetMotionAngle(45); // /
        else if(t >= t2 && t < t3)
            robotMotion.vSetMotionAngle(90); // |
        else if(t >= t3 && t < t4)
            robotMotion.vSetMotionAngle(135); // \.
        else if(t >= t4 && t < t5)
            robotMotion.vSetMotionAngle(180); // ___
        else if(t >= t5 && t < t6)
            robotMotion.vSetMotionAngle(225); // /
        else if(t >= t6 && t < t7)
            robotMotion.vSetMotionAngle(270); // |
        else if(t >= t7 && t < t8)
            robotMotion.vSetMotionAngle(315); // \.
        else
            robotMotion.vSetVelocity(0, 0);

        robotMotion.vMove();
        t += timeStep * 1e-3;
    };

    // Enter here exit cleanup code.
    delete robot;
    return 0;
}
