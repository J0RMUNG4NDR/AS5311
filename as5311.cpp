#include "as5311.h"

AS5311::AS5311(uint8_t chipSelectPin, uint8_t clockPin, uint8_t dataPin)
    : fieldQuality(FieldQuality::Unavailable),
      _chipSelectPin(chipSelectPin),
      _clockPin(clockPin),
      _dataPin(dataPin),
      _begun(false),
      _hasPositionSample(false),
      _lastRawPosition(0),
      _unwrappedRawPosition(0),
      _positionOffsetMm(0.0),
      _lastReportedPositionMm(0.0),
      _lastSampleMicros(0),
      _velocityMillimetersPerSecond(0.0) {}

void AS5311::begin() {
    pinMode(_chipSelectPin, OUTPUT);
    pinMode(_clockPin, OUTPUT);
    pinMode(_dataPin, INPUT);

    // The high clock level selects the angular-position SSI data.
    digitalWrite(_chipSelectPin, HIGH);
    digitalWrite(_clockPin, HIGH);
    _begun = true;
}

bool AS5311::readRawFrame(uint32_t &frame) {
    if (!_begun) {
        return false;
    }

    frame = 0;
    digitalWrite(_clockPin, HIGH);
    delayMicroseconds(SSI_HALF_PERIOD_US);
    digitalWrite(_chipSelectPin, LOW);
    delayMicroseconds(SSI_HALF_PERIOD_US);
    digitalWrite(_clockPin, LOW);

    for (uint8_t bit = 0; bit < FRAME_BITS; ++bit) {
        delayMicroseconds(SSI_HALF_PERIOD_US);
        digitalWrite(_clockPin, HIGH);
        delayMicroseconds(SSI_HALF_PERIOD_US);

        if (digitalRead(_dataPin) == HIGH) {
            frame |= (1UL << (FRAME_BITS - 1 - bit));
        }

        if (bit < FRAME_BITS - 1) {
            digitalWrite(_clockPin, LOW);
        }
    }

    digitalWrite(_chipSelectPin, HIGH);
    digitalWrite(_clockPin, HIGH);
    return true;
}

bool AS5311::isFrameValid(uint32_t frame) {
    const uint32_t ocfMask = 1UL << OCF_BIT;
    const uint32_t cofMask = 1UL << COF_BIT;
    if ((frame & ocfMask) == 0 || (frame & cofMask) != 0) {
        return false;
    }

    uint8_t parity = 0;
    for (uint8_t bit = 0; bit < FRAME_BITS; ++bit) {
        parity ^= static_cast<uint8_t>((frame >> bit) & 1UL);
    }

    return (parity & 1U) == 0;
}

bool AS5311::samplePosition() {
    uint32_t frame;
    if (!readRawFrame(frame) || !isFrameValid(frame)) {
        return false;
    }

    const bool lin = (frame & (1UL << LIN_BIT)) != 0;
    const bool magInc = (frame & (1UL << MAGINC_BIT)) != 0;
    const bool magDec = (frame & (1UL << MAGDEC_BIT)) != 0;
    if (magInc && magDec) {
        fieldQuality = lin ? FieldQuality::Red : FieldQuality::Yellow;
    } else {
        fieldQuality = lin ? FieldQuality::Unavailable : FieldQuality::Green;
    }

    const uint16_t rawPosition = static_cast<uint16_t>(
        (frame >> POSITION_SHIFT) & (POSITION_COUNTS_PER_PERIOD - 1));
    const uint32_t now = micros();
    const double millimetersPerCount = 2.0 / POSITION_COUNTS_PER_PERIOD;

    if (!_hasPositionSample) {
        _lastRawPosition = rawPosition;
        _unwrappedRawPosition = rawPosition;
        _lastReportedPositionMm =
            _unwrappedRawPosition * millimetersPerCount + _positionOffsetMm;
        _lastSampleMicros = now;
        _hasPositionSample = true;
        _velocityMillimetersPerSecond = 0.0;
        return true;
    }

    int32_t delta = static_cast<int32_t>(rawPosition) -
                    static_cast<int32_t>(_lastRawPosition);
    if (delta > WRAP_THRESHOLD) {
        delta -= POSITION_COUNTS_PER_PERIOD;
    } else if (delta < -WRAP_THRESHOLD) {
        delta += POSITION_COUNTS_PER_PERIOD;
    }

    _unwrappedRawPosition += delta;
    _lastRawPosition = rawPosition;

    const double reportedPositionMm =
        _unwrappedRawPosition * millimetersPerCount + _positionOffsetMm;
    const uint32_t elapsedMicros = now - _lastSampleMicros;
    if (elapsedMicros > 0) {
        _velocityMillimetersPerSecond =
            (reportedPositionMm - _lastReportedPositionMm) * 1000000.0 /
            elapsedMicros;
    }

    _lastReportedPositionMm = reportedPositionMm;
    _lastSampleMicros = now;
    return true;
}

bool AS5311::readPosition(double &positionMm) {
    if (!samplePosition()) {
        return false;
    }

    positionMm = _unwrappedRawPosition * (2.0 / POSITION_COUNTS_PER_PERIOD) +
                 _positionOffsetMm;
    return true;
}

bool AS5311::setCurrentPosition(double customPositionMm) {
    if (!samplePosition()) {
        return false;
    }

    _positionOffsetMm =
        customPositionMm -
        _unwrappedRawPosition * (2.0 / POSITION_COUNTS_PER_PERIOD);
    _lastReportedPositionMm = customPositionMm;
    _lastSampleMicros = micros();
    _velocityMillimetersPerSecond = 0.0;
    return true;
}

bool AS5311::readVelocity(double &millimetersPerSecond) {
    if (!samplePosition()) {
        return false;
    }

    millimetersPerSecond = _velocityMillimetersPerSecond;
    return true;
}