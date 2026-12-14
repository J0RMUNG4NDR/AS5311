#include <Arduino.h>
#include <as5311.h>

// --- position sensor
AS5311 sensor = AS5311(0, 1, 2); // CS, CLK, DATA
bool sensor_read_successful;
double position; // position in mm
double velocity; // velocity in mm/s
AS5311::FieldQuality quality; // quality of the position reading

// --- timing
unsigned long timer;
unsigned long dt = 10000; // µs. This is probably close to "as fast as possible". So this value can be considered a precaution for stability.

void setup()
{
    // --- Communication
    Serial.begin(115200);

    // --- initialize position sensor
    sensor.begin();

    // Set the current position as zero.
    // The starting position will be zero anyways, so this is somewhat redundant.
    sensor.setCurrentPosition(0.0);

    // --- initialize timing
    timer = micros();
}

void loop() {
    // read the sensor fast to ensure we're not missing position changes that leave one magnet pole period.
    // if dt is small enough, this can also be put into the if statement below.
    sensor_read_successful = sensor.update();

    if (micros() - timer >= dt) {
        timer = micros();

        if (sensor_read_successful) {
            position = sensor.position();
            velocity = sensor.velocity();
            quality = sensor.fieldQuality;
        
            Serial.print("Position [mm]: ");
            Serial.print(position);
            Serial.print("\t");
            Serial.print("Velocity [mm/s]: ");
            Serial.print(velocity);
            Serial.print("\t");
            Serial.print("Field Quality: ");
            switch (quality) {
                case AS5311::FieldQuality::Unavailable:
                    Serial.print("unavailable");
                    break;
                case AS5311::FieldQuality::Green:
                    Serial.print("green");
                    break;
                case AS5311::FieldQuality::Yellow:
                    Serial.print("yellow");
                    break;
                case AS5311::FieldQuality::Red:
                    Serial.print("red");
                    break;
            }
            Serial.println();
        }
        else {
            Serial.println("Sensor read failed.");
        }
    }
}