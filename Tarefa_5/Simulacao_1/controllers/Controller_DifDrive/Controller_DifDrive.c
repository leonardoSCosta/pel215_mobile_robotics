#include <webots/robot.h>
#include <webots/motor.h>
#include <stdio.h>

#define TIME_STEP 64
#define MAX_SPEED 6.28

static WbDeviceTag left_motor, right_motor;

int main(int argc, char **argv)
{
  wb_robot_init();
  left_motor = wb_robot_get_device("left wheel motor");
  right_motor = wb_robot_get_device("right wheel motor");
  wb_motor_set_position(left_motor, INFINITY);
  wb_motor_set_position(right_motor, INFINITY);
  wb_motor_set_velocity(left_motor, 0.0);
  wb_motor_set_velocity(right_motor, 0.0);

  double VR;  // Velocidade da roda direita (VR)
  double VL;  // Velocidade da roda esquerda (VL)
  double R;  // Raio da circunferencia que o robô deve fazer
  double d; // metade da distância do eixo do robô em metros

  while (wb_robot_step(TIME_STEP) != -1) {

  /* COLOQUE SEU CODIGO AQUI */  
    
  VR = MAX_SPEED;
  VL = MAX_SPEED;
  wb_motor_set_velocity(left_motor, VL);
  wb_motor_set_velocity(right_motor, VR);

  };
  wb_robot_cleanup();
  return 0;
}