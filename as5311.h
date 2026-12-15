#ifndef AS5311_H
#define AS5311_H

#include <Arduino.h>
#include <stdint.h>

class AS5311 {
public:
    AS5311(uint8_t chipSelectPin, uint8_t clockPin, uint8_t dataPin);   

    // Set pin modes and initialize Clock and Chip Select to be ready to read.
    void begin();

    // Samples the sensor and updates internal state. Returns false if the frame was invalid.
    // Sample often enough to stay below half a period between reads.
    bool update();

    // Returns position in mm (4096 counts per 2 mm period), updated after a valid frame is sampled via update().
    double position() const;

    // Returns velocity in mm/s, updated after a valid frame is sampled via update()
    double velocity() const;

    // Sets the software-reported position to customPositionMm at the current sensor position.
    bool setCurrentPosition(double customPositionMm);

    enum class FieldQuality : uint8_t {
        Unavailable,
        Red,
        Yellow,
        Green
    };

    // Returns the field quality as read from SSI.
    // Updated after a valid frame is sampled; Unavailable means no valid quality indication.
    FieldQuality fieldQuality() const;

private:
    static constexpr uint8_t FRAME_BITS = 18;
    static constexpr uint8_t POSITION_SHIFT = 6;
    static constexpr uint8_t COF_BIT = 4;
    static constexpr uint8_t OCF_BIT = 5;
    static constexpr uint8_t LIN_BIT = 3;
    static constexpr uint8_t MAGINC_BIT = 2;
    static constexpr uint8_t MAGDEC_BIT = 1;
    static constexpr uint8_t SSI_HALF_PERIOD_US = 1;
    static constexpr uint16_t POSITION_COUNTS_PER_PERIOD = 4096;
    static constexpr uint16_t WRAP_THRESHOLD = POSITION_COUNTS_PER_PERIOD / 2;
    static constexpr double MILLIMETERS_PER_COUNT = 2.0 / POSITION_COUNTS_PER_PERIOD;

    uint8_t _chipSelectPin;
    uint8_t _clockPin;
    uint8_t _dataPin;
    bool _begun;
    bool _hasPositionSample;
    uint16_t _lastRawPosition;
    int64_t _unwrappedRawPosition;
    double _positionOffsetMm;
    double _reportedPositionMm;
    double _lastReportedPositionMm;
    uint32_t _lastSampleMicros;
    double _reportedVelocity;
    FieldQuality _fieldQuality;

    // Reads all 18 SSI bits, including status and parity bits.
    bool readRawFrame(uint32_t &frame);

    static bool isFrameValid(uint32_t frame);
};

#endif