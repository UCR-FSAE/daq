#pragma once
#include <Arduino.h>
#include <elapsedMillis.h>

namespace WheelSpeed {

enum Wheel : uint8_t {
    FL = 0,
    FR,
    COUNT
};

// Initialize GPIO and interrupts
void begin();

// only updates when new readings are available
void update(elapsedMillis&);

}
