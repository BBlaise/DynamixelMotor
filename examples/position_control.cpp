// Move an XL430 15 degrees from its starting position, then print the final angle.
// Select between sending a position setpoint and closing the position loop on the Teensy.

#include "DynamixelMotor.h"
#include "motor_instances.h"

Dynamixel2Arduino dxl_driver(DXL_SERIAL, driver_config.dir_pin);
DynamixelMotor motor(dxl_driver, xl430_config, xl430_gains);

// Use CTRL_POSITION_NATIVE for a direct setpoint or CTRL_POSITION_VELPID for a self-implemented PID controller.
const DynamixelControlMode control_mode = CTRL_POSITION_NATIVE;
// const DynamixelControlMode control_mode = CTRL_POSITION_VELPID;
const float target_position = 15.0f;  // deg from the starting position
const unsigned long control_period_ms = 50;
const unsigned long test_duration_ms = 3000;

// Configure the motor, run one position move, and disable torque when the test ends.
void setup() {
    Serial.begin(115200);
    configureDriver(dxl_driver, driver_config.dir_pin, driver_config.baud_rate,
                    driver_config.protocol_version);

    if (!dxl_driver.ping(xl430_config.ID)) {
        Serial.println("XL430 did not respond.");
        return;
    }

    motor.writeControlMode(control_mode);
    // Read the starting position after changing the motor's operating mode.
    motor.setHomeOffset(motor.readPosition());
    motor.setTimestep(control_period_ms / 1000.0f);  // PID timestep in seconds

    // Send the initial hold position or zero velocity before enabling torque.
    motor.setGoalPosition(0.0f);
    if (!motor.actuate() || !motor.enableTorque()) {
        motor.disableTorque();
        Serial.println("Could not start position control.");
        return;
    }

    motor.setGoalPosition(target_position);
    motor.actuate();
    if (control_mode == CTRL_POSITION_VELPID) {
        // Refresh the velocity command at the configured PID timestep.
        const unsigned long start_ms = millis();
        unsigned long last_update_ms = start_ms;
        while (millis() - start_ms < test_duration_ms) {
            const unsigned long now_ms = millis();
            if (now_ms - last_update_ms >= control_period_ms) {
                last_update_ms = now_ms;
                motor.actuate();
            }
        }
    } else {
        // The motor tracks the position setpoint using its internal controller.
        delay(test_duration_ms);
    }

    motor.disableTorque();
    Serial.print("Final position (deg from start): ");
    Serial.println(motor.readPosition());
}

// Run the move only once per reset.
void loop() {}
