// Run an XL430 at a fixed shaft speed, print the measured velocity, and stop it.

#include "DynamixelMotor.h"
#include "motor_instances.h"

Dynamixel2Arduino dxl_driver(DXL_SERIAL, driver_config.dir_pin);
DynamixelMotor motor(dxl_driver, xl430_config, xl430_gains);

const float target_velocity = 30.0f;  // deg/s
const unsigned long test_duration_ms = 2000;

// Configure velocity mode, run one speed command, and disable torque after stopping.
void setup() {
    Serial.begin(115200);
    configureDriver(dxl_driver, driver_config.dir_pin, driver_config.baud_rate,
                    driver_config.protocol_version);

    if (!dxl_driver.ping(xl430_config.ID)) {
        Serial.println("XL430 did not respond.");
        return;
    }

    motor.writeControlMode(CTRL_VELOCITY);

    // Set a zero-speed goal before enabling torque.
    motor.setGoalVelocity(0.0f);
    if (!motor.actuate() || !motor.enableTorque()) {
        motor.disableTorque();
        Serial.println("Could not start velocity control.");
        return;
    }

    motor.setGoalVelocity(target_velocity);
    motor.actuate();
    delay(test_duration_ms);
    Serial.print("Measured velocity (deg/s): ");
    Serial.println(motor.readVelocity());

    motor.setGoalVelocity(0.0f);
    motor.actuate();
    delay(500);  // Give the motor time to slow down before disabling torque.
    motor.disableTorque();
}

// Run the speed test only once per reset.
void loop() {}
