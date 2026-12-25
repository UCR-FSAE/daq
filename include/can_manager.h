#pragma once

/**
 * can_manager.h - Owns the CAN hardware; decoded data goes to the SensorSamples
 * ==========================================================================
 * Frames are queued by the CAN ISR but DECODED inside update(), called from loop()
 * SensorSamples are never modified from an ISR; read them through SensorSamples.h
 * ==========================================================================
 */

#include <stdint.h>
#include "can_decode.h"

// ------------
// Bus Health
// ------------
// Diagnostics for the bus itself; logged next to the data
struct CanBusHealth {
    uint32_t rx_total            = 0;
    uint32_t rx_accepted         = 0;
    uint32_t rx_rejected         = 0;
    uint32_t rx_implausible      = 0;    // accepted, but val out of range
    uint32_t rx_unknown_id       = 0;
    uint32_t rx_ignored          = 0;
    uint32_t rx_hw_overrun       = 0;
    uint32_t rx_queue_high_water = 0;
    uint32_t tx_ok               = 0;
    uint32_t tx_fail             = 0;
    uint32_t tx_blocked          = 0;
    uint8_t  rx_err_counter      = 0;
    uint8_t  tx_err_counter      = 0;
    bool     error_passive       = false;
    bool     bus_off             = false;
    uint32_t last_any_rx_ms      = 0;
    bool     ever_rx             = false;

    // Check first to log "bus down / unplugged / wrong baud" event
    bool bus_silent(uint32_t now_ms, uint32_t timeout_ms = 100) const {
        return !ever_rx || static_cast<uint32_t>(now_ms - last_any_rx_ms) > timeout_ms;
    }
};

struct CanConfig {
    bool listen_only = false;
    uint16_t max_frames_per_update = 64;
};

using CanFrameHook = void (*)(const CanFrame& frame, uint32_t now_ms, DispatchResult result);

// -------------------------
// CanBUS Frontend for DAQ
// -------------------------
class CanManager {
public:
    CanManager() = default;
    CanManager(const CanManager&) = delete;
    CanManager& operator=(const CanManager&) = delete;

    bool begin(const CanConfig& cfg = CanConfig{});

    // Drains RX queue, refreshes bus error state
    void update(uint32_t now_ms);

    // Decodes one frame
    void ingest(const CanFrame& frame, uint32_t now_ms);

    void ingest_ir(const CanFrame& frame, uint32_t now_ms);

    void setFrameHook(CanFrameHook hook) { frame_hook_ = hook; }

    const CanBusHealth& health() const { return bus_; }
    const CanBusHealth& ir_health() const { return ir_bus_; }

    bool send(const CanFrame& frame);

private:
    static bool is_tx_allowed(uint32_t id);
    template <typename Bus> void drain_rx(Bus& bus, CanBusHealth& health, const uint32_t& hw_overruns);
    template <typename Bus> void poll_bus_errors(Bus& bus, CanBusHealth& health);

    CanBusHealth bus_;       // vehicle bus
    CanBusHealth ir_bus_;    // private IR bus
    CanConfig    cfg_;
    CanFrameHook frame_hook_      = nullptr;
    uint32_t     now_ms_          = 0;
    bool         started_         = false;
};

// Shared instance
extern CanManager can_mgr;
