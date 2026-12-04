// Includes
#include <Dynamixel2Arduino.h>
#include "pin_assignments.h"
#include "utility_functions.h"
#include "trajectory_generation.h"

#include "DynamixelMotor.h"
DriverConfig driver_config {
    .dir_pin = dynamixel_dir_pin,
    .baud_rate = 115200,
    .protocol_version = 2.0
};
Dynamixel2Arduino dxl(DXL_SERIAL, driver_config.dir_pin);

DynamixelConfig motorB_config {
    .motor_model = XH540,
    .ID = 11,
    .operating_mode = OP_VELOCITY,
    .control_mode = CTRL_VELOCITY,
    .torque_enabled = false,
    .profile_type = 0,
    // .dir_mode = 0,
    .dir_mode = 1,          // ball screw extension = thumb towards screw
    .profile_mode = 0,         
    .profile_velocity = 0,   
    // .profile_velocity = 500,
    // .profile_acceleration = 50,
    .profile_acceleration = 0,
    // .velocity_limit = rpm2Degps(103),            
    .velocity_limit = rpm2Degps(70),            // XH540-W150-R velocity limit = 70 RPM 
    // .velocity_limit = rpm2Degps(60),                   
    .homing_offset = 0
    // max_voltage_limit = 140*0.1
    // max_position_limit = 4095 * 0.087891 // 360 degrees
    // min_position_limit = 0 * 0.087891 // 0 degrees
};
// Original Gains
// Motor Velocity Gains - Kp: 100.00, Ki: 1920.00
// Motor Position Native Gains - Kp: 800.00, Ki: 0.00, Kd: 0.00
// Motor Position PID Gains - Kp: 20.00, Ki: 0.00, Kd: 0.00
DynamixelGains motorB_gains {
    .kP_vel = 100,
    .kI_vel = 1920,
    .kP_pos = 1500,
    .kI_pos = 500,
    .kD_pos = 0,
    .kP_ang = 5.0f,
    .kI_ang = 1.0f,
    // .kI_ang = 0.0f,
    .kD_ang = 0.05f,
    // .kD_ang = 0.0f,
    .ff_gain1 = 0,
    .ff_gain2 = 0
};
DynamixelMotor motorB(dxl, motorB_config, motorB_gains);

#define DEBUG_SERIAL Serial
#define DATA_Serial Serial2

// Global Variables
volatile bool run = false;  // set to true if the motors are allowed to run (aside from initial homing/configuration)
float t_end = 5.0;          // max runtime of the program
volatile float t_elapsed = 0.0;   // elapsed time

// Timer for motion control updates (i.e. updating new tracking setpoint)
IntervalTimer timer0;         // timer that updates motion commands to the motor
void timer0Callback(void);       // High level decision/communication updates
float timer0_freq = 20.0;     // timer frequency in Hz
float dt0 = 1.0/timer0_freq;      // [s]
volatile bool timer0_triggered = false;   // flag to conditionally execute timer callback

// Timer for control updates (i.e PID controller updates)
IntervalTimer timer1;
void timer1Callback(void);       // Control loop update
float timer1_freq = 5.0;
float dt1 = 1/timer1_freq;      // [s]
volatile bool timer1_triggered = false;

DynamixelMotor& dxl_motor = motorB;

// volatile float target_velocity = 90.0f;
volatile float target_velocity = 420.0f;
// volatile float target_velocity = 600.0f;

void setup() {
  Serial.begin(115200);
  while(!Serial);

  configureDriver(dxl, dynamixel_dir_pin, driver_config.baud_rate, driver_config.protocol_version);

  // dxl_motor.writeVelocityLimit(rpm2Degps(77));

  dxl_motor.control_mode = CTRL_VELOCITY;
  // dxl_motor.control_mode = CTRL_POSITION_NATIVE;
  // dxl_motor.control_mode = CTRL_POSITION_VELPID;
  dxl_motor.writeControlMode(dxl_motor.control_mode);

  dxl_motor.ledOn();
  delay(2000);
  dxl_motor.ledOff();

  dxl_motor.setHomeOffset(dxl_motor.readPosition());  // set current position as home (zero) position

  // Test Motor's ability to move
  run = true;
  // run = false;

  if (run == true) {
    Serial.println("turn motor");

    dxl_motor.enableTorque();

    if (dxl_motor.control_mode == CTRL_VELOCITY) {
      dxl_motor.setGoalVelocity(target_velocity);
      dxl_motor.actuate();
    } else if (dxl_motor.control_mode == CTRL_POSITION_NATIVE) {
      dxl_motor.setGoalPosition(90);
      dxl_motor.actuate();
    } else if (dxl_motor.control_mode == CTRL_POSITION_VELPID) {
      dxl_motor.setGoalPosition(90);
      unsigned long start_ms = millis();
      unsigned long test_duration_ms = 3000;
      while (millis() - start_ms < test_duration_ms) {
        dxl_motor.actuate();
        delay((int)(dt1 * 1000));
      }
    }

    // delay(3000);
    delay(10000);


    // if (dxl_motor.control_mode == CTRL_VELOCITY) {
    //   dxl_motor.setGoalVelocity(-target_velocity);
    //   dxl_motor.actuate();
    // } else if (dxl_motor.control_mode == CTRL_POSITION_NATIVE) {
    //   dxl_motor.setGoalPosition(-90);
    //   dxl_motor.actuate();
    // } else if (dxl_motor.control_mode == CTRL_POSITION_VELPID) {
    //   dxl_motor.setGoalPosition(-90);
    //   unsigned long start_ms = millis();
    //   unsigned long test_duration_ms = 3000;
    //   while (millis() - start_ms < test_duration_ms) {
    //     dxl_motor.actuate();
    //     delay((int)(dt1 * 1000));
    //   }
    // }

    delay(3000);

    dxl_motor.disableTorque();

    Serial.println("Motor test complete");
  }
}

void loop() {}    // empty infinite loop for now

void timer0Callback(void) {
  t_elapsed+=dt0;

  if (t_elapsed >= t_end) {
    Serial.println("TIMES UP");
  }
}

void timer1Callback(void) { // secondary timer for control updates
}