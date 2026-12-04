// Read an XL430's shaft position and velocity and print both over USB serial.
#include "DynamixelMotor.h"
#include "motor_instances.h"

Dynamixel2Arduino dxl_driver(DXL_SERIAL, driver_config.dir_pin);
DynamixelMotor motor(dxl_driver, xl430_config, xl430_gains);

// Start serial output and configure the DYNAMIXEL bus for sensor reads.
void setup() {
    Serial.begin(115200);
    configureDriver(dxl_driver, driver_config.dir_pin, driver_config.baud_rate,
                    driver_config.protocol_version);
}

// Print the measured position and velocity once per second.
void loop() {
    float position = motor.readPosition();  // deg
    float velocity = motor.readVelocity();  // deg/s

    Serial.print("Position (deg): ");
    Serial.print(position);
    Serial.print("\tVelocity (deg/s): ");
    Serial.println(velocity);

    delay(1000);
}
