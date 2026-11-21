/*
 * CanMeter - VE.CAN energy-meter decode for the MV-3P75CT.
 *
 * Owns the TWAI (CAN) peripheral, drains frames, and decodes the VE.CAN energy-meter
 * format into a physical MeterData (L1/L2/L3 + frequency + total energy). This is the
 * per-board physical layer; how those physical phases project onto virtual meters is
 * the app's business (see VirtualMeter.h / Runtime).
 *
 * Decode logic is lifted unchanged from the original monolithic main.cpp.
 */
#ifndef PATROCLUS_CAN_METER_H
#define PATROCLUS_CAN_METER_H

#include <Arduino.h>
#include <driver/twai.h>
#include "patroclus_config.h"

namespace patroclus {

// Per-phase measurements from CAN (physical phases from the meter)
struct PhaseMeasurement {
    float voltage;          // V AC
    float current;          // A
    float power;            // W (real power, negative = import)
    float energyForward;    // kWh (bought/consumed) - per phase if available
    float energyReverse;    // kWh (sold/exported)
    float powerFactor;      // 0.0 - 1.0
    unsigned long lastUpdate;   // millis() of last CAN update
    bool valid;             // Have we received data?
};

// Physical meter data (3 phases from an MV-3P75CT)
struct MeterData {
    float frequency;            // Hz (common to all phases)
    float totalEnergyForward;   // kWh (total import, meter register REG_ENERGY_FORWARD)
    bool totalEnergyValid;      // false until the first energy register arrives
    PhaseMeasurement phases[3]; // Physical L1, L2, L3
};

// One buffered CAN frame (for the MQTT capture stream)
struct CanCapture {
    uint32_t id;
    uint8_t len;
    uint8_t data[8];
    bool extd;
};

// Is a physical phase present and fresh (within CAN_TIMEOUT_MS)?
inline bool isPhaseValid(const MeterData& d, int physicalPhase) {
    if (physicalPhase < 0 || physicalPhase >= 3) return false;
    const PhaseMeasurement& data = d.phases[physicalPhase];
    if (!data.valid) return false;
    unsigned long age = millis() - data.lastUpdate;
    return age <= CAN_TIMEOUT_MS;
}

class CanMeter {
public:
    // Install + start the TWAI driver. Returns false on failure (CAN won't work, but
    // the rest of the firmware still runs).
    bool begin();

    // A consistent snapshot of the decoded data. Frames are decoded on a dedicated
    // FreeRTOS task (started by begin()), NOT in the main loop: the loop blocks in
    // WiFi/TLS MQTT publishes for longer than the meter's ~140 frames/s can be queued,
    // and frames dropped there starved whole phases (2026-11-20). Returned by value so
    // the caller never reads half of an update.
    MeterData data() const;

    // --- debug / capture -----------------------------------------------------
    void setSerialDump(bool on) { serialDump_ = on; }
    bool serialDump() const { return serialDump_; }

    void setCaptureEnabled(bool on) { captureEnabled_ = on; captureCount_ = 0; }
    bool captureEnabled() const { return captureEnabled_; }

    int captureCount() const { return captureCount_; }
    // Move up to `max` buffered frames into `out` and clear the buffer; returns the count.
    int takeCapture(CanCapture* out, int max);

    // Frames received since boot, and the TWAI controller's health (bus state + error
    // counters) - so a sparse feed can be told apart: meter quiet vs. bus taking errors.
    uint32_t framesReceived() const { return framesReceived_; }
    String busHealth() const;

private:
    static void taskMain(void* self);   // FreeRTOS entry: blocks on twai_receive
    void processFrame(const twai_message_t& msg);   // call with mux_ held

    MeterData data_ = {};
    bool serialDump_ = false;
    bool captureEnabled_ = false;
    CanCapture captureBuffer_[CAN_CAPTURE_BUFFER_SIZE];
    int captureCount_ = 0;
    volatile uint32_t framesReceived_ = 0;
    // Guards data_ and the capture buffer between the CAN task and the main loop.
    mutable portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
    TaskHandle_t task_ = nullptr;
};

}  // namespace patroclus

#endif  // PATROCLUS_CAN_METER_H
