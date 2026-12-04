# pragma once

#include <stdint.h>
#include "can_ids.h"
#include "can_signals.h"

struct CanFrame {
    uint32_t id = 0;
    uint8_t len = 0;
    uint8_t data[8] = {0};
    bool extended = false;
};
