#pragma once

#include "config/timing_config.h"

// These settings describe how ROS 2 Twist commands map to the two wheel
// motors. Edit this file in place. Electrical motor settings live in
// config/motor_config.h.

// Topic carrying geometry_msgs/msg/Twist commands.
#define CMD_VEL_TOPIC "/cmd_vel"

// Subscription queue depth. One is enough for teleop because only the newest
// command matters, but a larger depth tolerates short scheduling delays.
#define CMD_VEL_QUEUE_DEPTH 1

// Distance between the centres of the two wheel contact patches, in metres.
// Module 8 course robot: 0.133 m (5 in centre to centre). Calibrated value
// from the course data is 0.1291 m; refine on your own chassis.
#define CMD_VEL_WHEEL_SEPARATION_M 0.133f

// Wheel linear speed produced by a full-duty command, in metres per second.
// This converts requested m/s into PWM duty. It is a tuning value, not a
// hardware limit; the motor driver still clamps duty to MOTOR_MAX_DUTY.
// Module 8 course robot (TT 1:90 motors): about 0.45 m/s with no load.
#define CMD_VEL_MAX_WHEEL_SPEED_M_S 0.45f

// Stop the motors when no /cmd_vel message has arrived for this long.
// Set to 0 to disable the watchdog. Disabling it is not recommended.
#define CMD_VEL_TIMEOUT_MS 500

// How often the subscriber is serviced and motor duty is refreshed. Uses the
// shared 50 Hz tick so it matches the IMU and encoder publish rates.
#define CMD_VEL_UPDATE_PERIOD_MS CONTROL_PERIOD_MS

// Timeout stop behaviour: 1 = active short brake, 0 = coast.
#define CMD_VEL_STOP_BRAKE 1

// IR reflex: 1 = veto positive linear velocity when the forward-facing IR
// sensor sees an obstacle, 0 = ignore the sensor. This runs on the Pico, so it
// still blocks forward motion if Wi-Fi or the ROS 2 computer stalls. The Pico
// never creates a motor command: angular commands and reverse pass through
// unchanged. ROSA handles escape with its turn and reverse primitives.
#define CMD_VEL_IR_REFLEX 1
