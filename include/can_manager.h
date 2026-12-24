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
    bool listen_only = false;
    bool enable_dash_tx = true;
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

    // Drains RX queue, refreshes bus error state, sends due TX frames
    void update(uint32_t now_ms);

    // Decodes one frame
    void ingest(const CanFrame& frame, uint32_t now_ms);

    void ingest_ir(const CanFrame& frame, uint32_t now_ms);

    void setFrameHook(CanFrameHook hook) { frame_hook_ = hook; }

    const VehicleState& state() const { return vs_; }
    const CanBusHealth& health() const { return vs_.bus; }

    bool send(const CanFrame& frame);

private:
    static bool is_tx_allowed(uint32_t id);
    template <typename Bus> void drain_rx(Bus& bus, CanBusHealth& health, const uint32_t& hw_overruns);
    template <typename Bus> void poll_bus_errors(Bus& bus, CanBusHealth& health);
    void service_dash_tx(uint32_t now_ms);

    VehicleState vs_;
    CanConfig    cfg_;
    CanFrameHook frame_hook_      = nullptr;
    uint32_t     now_ms_          = 0;
    uint32_t     last_dash_tx_ms_ = 0;
    uint8_t      dash_counter_    = 0;
    bool         started_         = false;
};

// Shared instance, defined in can_manager.cpp
extern CanManager can_mgr;
