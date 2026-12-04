#ifndef DYNAMIXELMOTOR_H_
#define DYNAMIXELMOTOR_H_

#include <Dynamixel2Arduino.h>

#define DXL_SERIAL Serial1

struct DriverConfig {
    int dir_pin = 2;
    long baud_rate = 115200;
    float protocol_version = 2.0;
};

enum class MotorDir {
  CW = 1,
  CCW = -1
};

// enum MotorDir {
//   CW = 1,
//   CCW = -1
// };

enum MotorModel {
  XM430,          // XM430-W210-R
  XL430,        // XL430-W250-T
  XL330,         // XL330-M288-T
  XH540          // XH540-W150-R
};

// Control modes exposed by DynamixelMotor
enum DynamixelControlMode {
  CTRL_VELOCITY = 0,           // motor in velocity operating mode, accept velocity commands
  CTRL_POSITION_NATIVE = 1,    // motor in position operating mode, use Dynamixel internal position control
  CTRL_POSITION_VELPID = 2,     // motor in velocity operating mode, outer PID computes velocity from position error
  CTRL_CURRENT = 3     // motor in velocity operating mode, outer PID computes velocity from position error
};

// Configure the direction pin, then start the bus and select its packet protocol.
void configureDriver(Dynamixel2Arduino& dxl, int dir_pin, long baud_rate, float protocol_version) {
    // Set the half-duplex direction pin low before starting the bus.
    pinMode(dir_pin, OUTPUT);
    digitalWrite(dir_pin, LOW);
    dxl.begin(baud_rate);
    dxl.setPortProtocolVersion(protocol_version);
    // toConsoleLn("Dynamixel Driver Configured");
}

struct DynamixelConfig {
    MotorModel motor_model;
    uint8_t ID;
    OperatingMode operating_mode = OP_VELOCITY;
    DynamixelControlMode control_mode = CTRL_VELOCITY;
    bool torque_enabled = false;
    uint8_t profile_type = 0;
    uint8_t dir_mode = 0;       // bit 0 0: normal, 1: reverse
    uint8_t profile_mode = 0;                   // 0: (bit2 = 0) velocity-based profile, 4 (bit2 = 1) = time-based profile
    float profile_velocity = 1500;               // time based [ms] - velocity based []
    float profile_acceleration = 50;
    // float velocity_limit = degps2RPM(1080.0) * 0.229;
    float velocity_limit = 300;
    float homing_offset = 0;
};

struct DynamixelGains {
    uint16_t kP_vel = 100;
    uint16_t kI_vel = 1920;
    uint16_t kP_pos = 800;
    uint16_t kI_pos = 0;
    uint16_t kD_pos = 0;
    float kP_ang = 10.0f;   // outer PID gain for position-via-velocity mode
    float kI_ang = 0.0f;
    float kD_ang = 0.0f;
    uint16_t ff_gain1 = 0;       // feedforward gain 1
    uint16_t ff_gain2 = 0;       // feedforward gain 2 
};

class DynamixelMotor {
  public:
    DynamixelMotor(Dynamixel2Arduino& dxl_, DynamixelConfig config_);
    DynamixelMotor(Dynamixel2Arduino& dxl_, DynamixelConfig config_, DynamixelGains gains_);

    // Members
    Dynamixel2Arduino& dxl;
    DynamixelConfig config;
    DynamixelGains gains;
    DynamixelControlMode control_mode = CTRL_VELOCITY;
  
    int dir_pin;
    MotorModel motor_model;
    uint8_t ID;
    long baud_rate;
    float protocol_version;
    OperatingMode operating_mode;
    bool torque_enabled;
    uint8_t profile_type;
    uint8_t dir_mode;
    uint8_t profile_mode;
    float position;
    float velocity;
    float current;
    float pwm;
    float goal_position;
    float goal_velocity;
    float goal_current;
    float goal_pwm;
    float profile_velocity;
    float velocity_limit;
    float homing_offset;
    // Gains
    float profile_acceleration;
    uint16_t kP_vel;
    uint16_t kI_vel;
    uint16_t kP_pos;
    uint16_t kI_pos;
    uint16_t kD_pos;
    float kP_ang;
    float kI_ang;
    float kD_ang;
    float ff_gain1;
    float ff_gain2;

    // PID state for position-via-velocity mode
    float pid_integral = 0;
    float pid_last_error = 0;

    // Homing/taring
    float home_offset = 0;  // offset applied to motor position to get global coordinates
    float position_untared = 0;  // raw motor position before home offset

    float dt = 0.05; // control loop time step

    // Methods
    // Ask the motor to enable torque and return the bus result.
    bool enableTorque(void) {return  dxl.torqueOn(ID); } 
    // Ask the motor to disable torque and return the bus result.
    bool disableTorque(void) {return dxl.torqueOff(ID); }  
    // Turn on the motor LED.
    void ledOn(void) { dxl.ledOn(ID); }
    // Turn off the motor LED.
    void ledOff(void) { dxl.ledOff(ID); }
    void testLED(int delay_len = 2000);

    void writeDriveMode(uint8_t dir_mode_, uint8_t profile_mode_);
    void writeControlMode(DynamixelControlMode mode);
    // Cache the requested operating mode and return the result of the motor write.
    bool writeOperatingMode(OperatingMode operating_mode_) { operating_mode = operating_mode_; return dxl.setOperatingMode(ID, operating_mode_); }
    // Return the wrapper's selected control mode.
    DynamixelControlMode getControlMode() const { return control_mode; }
    void writeMotionProfile(unsigned int profile_velocity_, unsigned int profile_acceleration_);
    void writeVelocityLimit(float velocity_limit_);

    void writeVelocityGains(uint16_t kp, uint16_t ki);
    void writePositionNativeGains(uint16_t kp, uint16_t ki, uint16_t kd);
    // Set the gains used by the host-side position PID.
    void writePositionPIDGains(float kp, float ki, float kd) { kP_ang = kp; kI_ang = ki; kD_ang = kd;}
    void writeGains(void);

    // Store the position target in degrees relative to the home offset.
    void setGoalPosition(float pos) { goal_position = pos;}
    // Store the velocity target in degrees per second.
    void setGoalVelocity(float vel) { goal_velocity = vel;}
    // Store the signed current target in milliamps.
    void setGoalCurrentmA(int16_t goal_current_) {goal_current = goal_current_;}
    // Set the position PID update interval in seconds.
    void setTimestep(float dt_) { dt = dt_; }

    // Clear the accumulated and previous position errors.
    void resetPid() { pid_integral = 0; pid_last_error = 0; }

    // Set the shaft angle in degrees that corresponds to zero position.
    void setHomeOffset(float offset) { home_offset = offset; }
    // Return the configured zero-position offset in degrees.
    float getHomeOffset() const { return home_offset; }

    // Read the motor's drive-mode register.
    uint8_t readDriveMode(void) {return dxl.readControlTableItem(ControlTableItem::DRIVE_MODE, ID);}
    // Read the profile velocity in raw register units.
    unsigned int readProfileVelocity(void) {return dxl.readControlTableItem(ControlTableItem::PROFILE_VELOCITY, ID);}
    // Read the profile acceleration in raw register units.
    unsigned int readProfileAcceleration(void) {return dxl.readControlTableItem(ControlTableItem::PROFILE_ACCELERATION, ID);}
    // Read the motor's velocity limit and convert it to degrees per second.
    float readVelocityLimit(void) {return rpm2Degps(raw2RPM(dxl.readControlTableItem(ControlTableItem::VELOCITY_LIMIT, ID)));}
    void readVelocityGains(float* output_array);
    void readPositionNativeGains(float* output_array);
    void readPositionPIDGains(float* output_array);

    // Control loop update: reads motor state and sends commands based on control mode (dt in seconds)
    bool actuate(void);
    void updateSensors(void);

    // Runtime state read methods
    float readPosition(void);
    // Read and cache shaft velocity in degrees per second.
    float readVelocity(void) { this->velocity = rpm2Degps(this->dxl.getPresentVelocity(this->ID, UNIT_RPM)); return this->velocity; }
    // Read and cache motor current in milliamps.
    float readCurrent(void) { this->current = this->dxl.getPresentCurrent(this->ID, UNIT_MILLI_AMPERE); return this->current; }
    // Read and cache the motor's PWM feedback.
    float readPWM(void) { this->pwm = this->dxl.getPresentPWM(this->ID); return this->pwm; }

    // Static Methods
    // Convert raw velocity units to RPM using 0.229 RPM per count.
    static float raw2RPM(int raw_) {return (float)raw_ * 0.229;}
    // Convert RPM to raw velocity counts, truncating to an integer.
    static int rpm2Raw(float rpm_) {return (int)(rpm_ * 1.0/0.229);} 

    // Setter/Accessor Methods
    void setConfig(DynamixelConfig config_);
    void setGains(DynamixelGains gains_);
    // Store the direction pin number on this motor object.
    void setDirPin(int dir_pin_) {this->dir_pin = dir_pin_;}

  private:
    // Convert revolutions per minute to degrees per second.
    static float rpm2Degps(float rpm) { return rpm * 6.0f; }

    // Convert degrees per second to revolutions per minute.
    static float degps2RPM(float degps) { return degps / 6.0f; }
};

// Bind the shared bus and load the motor configuration.
DynamixelMotor::DynamixelMotor(Dynamixel2Arduino& dxl_, DynamixelConfig config_)
  : dxl(dxl_), config(config_) {
    setConfig(config_);
}

// Bind the shared bus and load the motor configuration and explicit gains.
DynamixelMotor::DynamixelMotor(Dynamixel2Arduino& dxl_, DynamixelConfig config_, DynamixelGains gains_)
  : dxl(dxl_), config(config_), gains(gains_) {
    setConfig(config_);
    setGains(gains_);
}

// Pack the direction and profile fields into the drive-mode register.
void DynamixelMotor::writeDriveMode(uint8_t dir_mode_, uint8_t profile_mode_) {
  uint8_t drive_mode = this->readDriveMode();
  // Serial.print("Previous Drive Mode: "); Serial.println(drive_mode);
  this->dir_mode = dir_mode_;
  this->profile_mode = profile_mode_;
  // Pack the direction at bit 0 and shift the profile field left by two bits.
  drive_mode = (dir_mode << 0) | (this->profile_mode << 2);
  dxl.writeControlTableItem(ControlTableItem::DRIVE_MODE, ID, drive_mode); 
  // Serial.println("Drive Mode Set To: "); Serial.println(drive_mode);
}

// Reset the targets and PID state, disable torque, and apply the mapped mode and motion profile.
void DynamixelMotor::writeControlMode(DynamixelControlMode control_mode_) {
  this->control_mode = control_mode_;

  // Always reset control state on mode switch
  this->goal_position = this->readPosition();
  this->goal_velocity = 0;
  this->goal_current = 0;
  this->goal_pwm = 0;
  this->pid_integral = 0;
  this->pid_last_error = 0;

  // Disable torque before requesting an operating-mode change.
  dxl.torqueOff(this->ID); this->torque_enabled = false;
  switch (control_mode_) {
    case CTRL_VELOCITY:
      this->dxl.setOperatingMode(this->ID, OP_VELOCITY);
      break;
    case CTRL_POSITION_NATIVE:
      this->dxl.setOperatingMode(this->ID, OP_EXTENDED_POSITION);
      break;
    case CTRL_POSITION_VELPID:
      this->dxl.setOperatingMode(this->ID, OP_VELOCITY);
      break;
    default:
      break;
  }

  // Reapply the configured motion profile after the mode switch.
  this->writeMotionProfile(this->profile_velocity, this->profile_acceleration);
}

// Copy the motor settings into the fields used by the wrapper.
void DynamixelMotor::setConfig(DynamixelConfig config_) {
  this->motor_model = config_.motor_model;
  this->ID = config_.ID;
  this->operating_mode = config_.operating_mode;
  this->control_mode = config_.control_mode;
  this->torque_enabled = config_.torque_enabled;
  this->profile_type = config_.profile_type;
  this->dir_mode = config_.dir_mode;
  this->profile_mode = config_.profile_mode;
  this->profile_velocity = config_.profile_velocity;
  this->profile_acceleration = config_.profile_acceleration;
  this->velocity_limit = config_.velocity_limit;
}

// Store the supplied gains and copy the active gain fields.
void DynamixelMotor::setGains(DynamixelGains gains_) {
  this->gains = gains_;
  this->kI_vel = gains_.kI_vel;
  this->kP_pos = gains_.kP_pos;
  this->kI_pos = gains_.kI_pos;
  this->kD_pos = gains_.kD_pos;
  this->kP_ang = gains_.kP_ang;
  this->kI_ang = gains_.kI_ang;
  this->kD_ang = gains_.kD_ang;
  this->ff_gain1 = gains_.ff_gain1;
  this->ff_gain2 = gains_.ff_gain2;
}

// Refresh cached shaft position and velocity.
void DynamixelMotor::updateSensors() {
  // Read current motor state
  position = readPosition();
  velocity = readVelocity();
  // current = readCurrent();
  // pwm = readPWM();
}

// Refresh feedback and send the command for the selected control mode.
bool DynamixelMotor::actuate() {
  // Read current motor state
  position = readPosition();
  velocity = readVelocity();
  // current = readCurrent();
  // pwm = readPWM();

  switch (control_mode) {
    case CTRL_VELOCITY: {
      return dxl.setGoalVelocity(ID, degps2RPM(goal_velocity), UNIT_RPM);      // Direct velocity control: send goal_velocity to motor
    }
    case CTRL_POSITION_NATIVE: {
      // Convert goal position from global coordinates to motor coordinates
      float goal_position_motor = goal_position + home_offset;
      return dxl.setGoalPosition(ID, goal_position_motor, UNIT_DEGREE);
    }
    case CTRL_POSITION_VELPID: {
      float error = goal_position - position;      // Position control via velocity PID (motor stays in OP_VELOCITY mode)
      pid_integral += error * this->dt;      // Accumulate integral with anti-windup
      // Skip the derivative division when the timestep is zero or negative.
      float derivative = (this->dt > 0) ? (error - pid_last_error) / this->dt : 0;      // Compute derivative
      float velocity_cmd = kP_ang * error + kI_ang * pid_integral + kD_ang * derivative;      // PID output (velocity command in deg/s)
      
      if (velocity_cmd > velocity_limit) {      // Clamp to max velocity
        velocity_cmd = velocity_limit;
        pid_integral -= error * this->dt;        // Anti-windup: reduce integral if saturated
      } else if (velocity_cmd < -velocity_limit) {
        velocity_cmd = -velocity_limit;
        pid_integral -= error * this->dt;        // Anti-windup: reduce integral if saturated
      }
      
      pid_last_error = error;      // Store error for next derivative computation

      return dxl.setGoalVelocity(ID, degps2RPM(velocity_cmd), UNIT_RPM);      // Send velocity command to motor
    }

    default:
      return false;
  }
}

// Cache and write the profile velocity and acceleration in raw register units.
void DynamixelMotor::writeMotionProfile(unsigned int profile_velocity_, unsigned int profile_acceleration_) {
  profile_velocity = profile_velocity_;
  profile_acceleration = profile_acceleration_;
  dxl.writeControlTableItem(ControlTableItem::PROFILE_VELOCITY, ID, profile_velocity_);
  dxl.writeControlTableItem(ControlTableItem::PROFILE_ACCELERATION, ID, profile_acceleration_);
}

// Look up the model's speed ceiling in degrees per second. The register write is disabled.
void DynamixelMotor::writeVelocityLimit(float velocity_limit_) {
  float max_vel_hardware = 0.0f;   // max velocity limited by the hardware
  if (this->motor_model == XM430) {
    max_vel_hardware = rpm2Degps(77.0);  // XM430 max velocity in deg/s
  } else if (this->motor_model == XL430) {
    max_vel_hardware = rpm2Degps(60.69);  // XL430 max velocity in deg/s
  } else if (this->motor_model == XL330) {
    max_vel_hardware = rpm2Degps(102);  // XL330 max velocity in deg/s
  }

  // if (velocity_limit_ > max_vel_hardware) velocity_limit_ = max_vel_hardware;  // max velocity for XM430 is ~206 deg/s which maps to 1023
  // velocity_limit = velocity_limit_;
  // dxl.writeControlTableItem(ControlTableItem::VELOCITY_LIMIT, ID, (uint16_t)degps2RPM(rpm2Raw(velocity_limit)));
  // toConsoleLn("Velocity limit set to: "); 
  // toConsoleLn(degps2RPM(rpm2Raw(velocity_limit)));
}

// Turn on the motor LED for the requested number of milliseconds.
void DynamixelMotor::testLED(int delay_len) {
  this->ledOn();
  delay(delay_len);
  this->ledOff();
}

// Cache and write the motor's internal position PID gains.
void DynamixelMotor::writePositionNativeGains(uint16_t kp, uint16_t ki, uint16_t kd) { 
  kP_pos = kp; kI_pos = ki; kD_pos = kd; 
  dxl.writeControlTableItem(ControlTableItem::POSITION_P_GAIN, ID, (uint16_t)kP_pos);
  dxl.writeControlTableItem(ControlTableItem::POSITION_I_GAIN, ID, (uint16_t)kI_pos);
  dxl.writeControlTableItem(ControlTableItem::POSITION_D_GAIN, ID, (uint16_t)kD_pos);
}

// Apply the stored motor gains, host-side position gains, and motion profile.
void DynamixelMotor::writeGains(void) {
  writeVelocityGains(kP_vel, kI_vel);
  writePositionNativeGains(kP_pos, kI_pos, kD_pos);
  writePositionPIDGains(kP_ang, kI_ang, kD_ang);
  writeMotionProfile(profile_velocity, profile_acceleration);
}

// Read shaft position in degrees and subtract the home offset.
float DynamixelMotor::readPosition(void) { 
  this->position_untared = this->dxl.getPresentPosition(this->ID, UNIT_DEGREE);
  this->position = this->position_untared - this->home_offset;  // apply home offset
  return this->position;
}

// Read the internal velocity gains into the output array in P, I order.
void DynamixelMotor::readVelocityGains(float* output_array) {
  output_array[0] =       dxl.readControlTableItem(ControlTableItem::VELOCITY_P_GAIN, ID);
  output_array[1] =       dxl.readControlTableItem(ControlTableItem::VELOCITY_I_GAIN, ID);
}

// Read the internal position gains into the output array in P, I, D order.
void DynamixelMotor::readPositionNativeGains(float* output_array) {
  output_array[0] =       dxl.readControlTableItem(ControlTableItem::POSITION_P_GAIN, ID);
  output_array[1] =       dxl.readControlTableItem(ControlTableItem::POSITION_I_GAIN, ID);
  output_array[2] =       dxl.readControlTableItem(ControlTableItem::POSITION_D_GAIN, ID);
}

// Copy the host-side position gains into the output array in P, I, D order.
void DynamixelMotor::readPositionPIDGains(float* output_array) {
  output_array[0] = kP_ang;
  output_array[1] = kI_ang;
  output_array[2] = kD_ang;
}

// Cache and write the motor's internal velocity PI gains.
void DynamixelMotor::writeVelocityGains(uint16_t kp, uint16_t ki) { 
  kP_vel = kp; kI_vel = ki; 
  dxl.writeControlTableItem(ControlTableItem::VELOCITY_P_GAIN, ID, (uint16_t)kP_vel);
  dxl.writeControlTableItem(ControlTableItem::VELOCITY_I_GAIN, ID, (uint16_t)kI_vel);
}

#endif /* DYNAMIXELMOTOR_H_ */
