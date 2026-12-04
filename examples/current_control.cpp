// Command a brief current pulse on an XH540 and print the measured motor current.

#include "DynamixelMotor.h"
#include "motor_instances.h"

Dynamixel2Arduino dxl_driver(DXL_SERIAL, driver_config.dir_pin);
DynamixelMotor motor(dxl_driver, xh540_config, xh540_gains);

const float target_current_mA = 100.0f;
const unsigned long pulse_duration_ms = 500;

// Set current mode with torque disabled, run one pulse, and turn torque off.
void setup() {
    Serial.begin(115200);
    configureDriver(dxl_driver, driver_config.dir_pin, driver_config.baud_rate,
                    driver_config.protocol_version);

    const uint8_t motor_id = xh540_config.ID;
    if (!dxl_driver.ping(motor_id)) {
        Serial.println("XH540 did not respond.");
        return;
    }

    if (!motor.disableTorque() || !motor.writeOperatingMode(OP_CURRENT)) {
        Serial.println("Could not configure current mode.");
        return;
    }

    // Send current commands directly because the wrapper's actuate() has no current mode.
    if (!dxl_driver.setGoalCurrent(motor_id, 0.0f, UNIT_MILLI_AMPERE) ||
        !motor.enableTorque()) {
        motor.disableTorque();
        Serial.println("Could not start current control.");
        return;
    }

    dxl_driver.setGoalCurrent(motor_id, target_current_mA, UNIT_MILLI_AMPERE);
    delay(pulse_duration_ms);
    const float measured_current_mA = motor.readCurrent();

    // Clear the current goal and attempt torque-off even if the write fails.
    const bool zero_ok = dxl_driver.setGoalCurrent(motor_id, 0.0f, UNIT_MILLI_AMPERE);
    const bool torque_off_ok = motor.disableTorque();

    Serial.print("Measured current (mA): ");
    Serial.println(measured_current_mA);
    if (!zero_ok || !torque_off_ok) {
        Serial.println("Could not confirm zero current and torque off.");
    }
}

// Run the current pulse only once per reset.
void loop() {}
