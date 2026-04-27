#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/distance_sensor.h>

#define TIME_STEP 64
#define MAX_SPEED 6.28

int main() {
  wb_robot_init();

  // Motors
  WbDeviceTag left_motor = wb_robot_get_device("left wheel motor");
  WbDeviceTag right_motor = wb_robot_get_device("right wheel motor");
  wb_motor_set_position(left_motor, INFINITY);
  wb_motor_set_position(right_motor, INFINITY);

  // Proximity Sensors
  WbDeviceTag ps[8];
  char ps_name[4];
  for (int i = 0; i < 8; i++) {
    sprintf(ps_name, "ps%d", i);
    ps[i] = wb_robot_get_device(ps_name);
    wb_distance_sensor_enable(ps[i], TIME_STEP);
  }

  while (wb_robot_step(TIME_STEP) != -1) {
    // Read sensors
    double ps_values[8];
    for (int i = 0; i < 8; i++)
      ps_values[i] = wb_distance_sensor_get_value(ps[i]);

    // Obstacle detection
    double left_speed = MAX_SPEED;
    double right_speed = MAX_SPEED;

    // Front obstacles
    bool left_obstacle = ps_values[5] > 80 || 
                         ps_values[6] > 80 || 
                         ps_values[7] > 80;
    bool right_obstacle = ps_values[0] > 80 || 
                          ps_values[1] > 80 || 
                          ps_values[2] > 80;

    if (left_obstacle) {
      left_speed = MAX_SPEED;
      right_speed = -MAX_SPEED; // Turn right
    } else if (right_obstacle) {
      left_speed = -MAX_SPEED; // Turn left
      right_speed = MAX_SPEED;
    }

    wb_motor_set_velocity(left_motor, left_speed);
    wb_motor_set_velocity(right_motor, right_speed);
  }

  wb_robot_cleanup();
  return 0;
}