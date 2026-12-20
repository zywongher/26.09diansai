#ifndef PID_TRACKING_H
#define PID_TRACKING_H

#include <stdint.h>

void get_tracking_sensor_values(uint8_t *sensor_values);
void pid_tracking_update(void);

extern float tracking_base_speed;

#endif // PID_TRACKING_H