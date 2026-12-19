#pragma once

/**
 * can_manager.h - Owns the CAN hardware and the vehicle state
 * ==========================================================================
 * Frames are queued by the CAN ISR but DECODED inside update(), called from loop()
 * VehicleState is never modified from an ISR; readers get a const reference
 * ==========================================================================
 */

#include <stdint.h>
#include "can_signals.h"
#include "can_decode.h"

struct CanConfig {
    // Controller never transmits (not even ACKs); another node must still ACK
    bool listen_only = false;

    // Periodic dash speed frame (still requires dash::speed assigned)
    bool enable_dash_tx = true;

    // Max frames decoded per update(); watch CanBusHealth::rx_queue_high_water
    uint16_t max_frames_per_update = 64;
};

// Called once per ingested frame, after decode, in loop() context
// Must be fast, non-blocking, and must not call update() or ingest()
using CanFrameHook = void (*)(const CanFrame& frame, uint32_t now_ms, DispatchResult result);

// -------------------------
// CanBUS Frontend for DAQ
// -------------------------
// Only one instance may run; a second begin() returns false
class CanManager {
public:
    CanManager() = default;
    CanManager(const CanManager&) = delete;
    CanManager& operator=(const CanManager&) = delete;

    // Initializes CAN1 (Teensy 4.1 pins 22 TX / 23 RX); call once from setup()
    bool begin(const CanConfig& cfg = CanConfig{});

    // Drains RX queue, refreshes bus error state, sends due TX frames
    void update(uint32_t now_ms);

    // Decodes one frame as if it arrived on the bus (bench injection / SD replay)
    // Hook fires for injected frames too; unset it when replaying or frames get logged twice
    void ingest(const CanFrame& frame, uint32_t now_ms);

    // Pass nullptr to remove
    void setFrameHook(CanFrameHook hook) { frame_hook_ = hook; }

    const VehicleState& state() const { return vs_; }
    const CanBusHealth& health() const { return vs_.bus; }

    // Sends only if allowlisted and not listen-only; refusals counted in CanBusHealth
    bool send(const CanFrame& frame);

private:
    static bool is_tx_allowed(uint32_t id);
    void drain_rx();
    void poll_bus_errors();
    void service_dash_tx(uint32_t now_ms);

    VehicleState vs_;
    CanConfig    cfg_;
    CanFrameHook frame_hook_      = nullptr;
    uint32_t     now_ms_          = 0;
    uint32_t     last_dash_tx_ms_ = 0;
    uint8_t      dash_counter_    = 0;
    bool         started_         = false;
};
