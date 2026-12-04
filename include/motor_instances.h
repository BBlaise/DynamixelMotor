#ifndef MOTOR_INSTANCES_H_
#define MOTOR_INSTANCES_H_

#include "DynamixelMotor.h"

// Match the direction pin, baud rate, and protocol version to your bus.
static const DriverConfig driver_config {
    .dir_pin = 2,
    .baud_rate = 115200,
    .protocol_version = 2.0f
};

// Match these IDs to the motors on your bus. Each example selects its operating mode.
// XL430-W250-T
static const DynamixelConfig xl430_config {
    .motor_model = XL430,
    .ID = 12,
    .profile_velocity = 50,
    .profile_acceleration = 50,
    .velocity_limit = 100.0f  // deg/s
};

static const DynamixelGains xl430_gains {
// Empty so using library-default gains    
};

// XH540-W150-R
static const DynamixelConfig xh540_config {
    .motor_model = XH540,
    .ID = 11,
    .profile_velocity = 0,
    .profile_acceleration = 0,
    .velocity_limit = 420.0f  // 70 RPM in deg/s
};

static const DynamixelGains xh540_gains {
    .kP_vel = 100,
    .kI_vel = 1920,
    .kP_pos = 1500,
    .kI_pos = 500,
    .kD_pos = 0,
    .kP_ang = 5.0f,
    .kI_ang = 1.0f,
    .kD_ang = 0.05f
};

#endif  // MOTOR_INSTANCES_H_
