/*
 * VirtualMeter - one virtual meter an app projects onto the GX.
 *
 * A Meter names a gx-projector service (serviceId), its display name and DeviceType,
 * and a projection: how the physical MeterData becomes the meter's published Ac/*
 * values. The common case is a direct per-leg copy of physical CTs (mapPhase); the
 * setProjection() escape hatch lets an app compute derived/composite values instead
 * (e.g. subtracting an inverter's charge draw for proper GX accounting).
 *
 * The app composes these through Runtime::addMeter(); the runtime owns the array.
 */
#ifndef PATROCLUS_VIRTUAL_METER_H
#define PATROCLUS_VIRTUAL_METER_H

#include <ArduinoJson.h>
#include "CanMeter.h"

namespace patroclus {

class Meter;

// Fill one meter's Ac/* values from the physical MeterData. Return false to skip
// publishing this cycle (e.g. no fresh mapped phase). `ctx` is the pointer passed to
// setProjection(); the Meter itself is passed so a projection can read its phase map.
typedef bool (*ProjectionFn)(const Meter& meter, const MeterData& phys,
                             JsonObject values, void* ctx);

// The default projection: a direct per-leg copy of the mapped physical CTs, matching
// the original firmware's publishVirtualMeter output (per-leg V/I/P/PF/energy plus the
// summed Ac/Power, Ac/Frequency and total energy). Declared here, defined below.
bool defaultProjection(const Meter& meter, const MeterData& phys, JsonObject values);

class Meter {
public:
    const char* serviceId = "";     // gx-projector tag (dbus bus-name suffix)
    const char* name = "";          // CustomName shown on the GX
    const char* deviceType = "grid";// rides the registration init's DeviceType

    // Virtual leg (0..2) -> physical CT index (0..2); -1 = unused.
    int physicalPhase[3] = {-1, -1, -1};

    // Optional computed projection; when null the default per-leg copy is used.
    ProjectionFn projection = nullptr;
    void* projectionCtx = nullptr;

    // Map virtual leg <- physical CT (direct copy). Fluent.
    Meter& mapPhase(int virtualLeg, int physicalCt) {
        if (virtualLeg >= 0 && virtualLeg < 3) physicalPhase[virtualLeg] = physicalCt;
        return *this;
    }

    // Replace the direct copy with a computed projection (derived/composite values).
    Meter& setProjection(ProjectionFn fn, void* ctx = nullptr) {
        projection = fn;
        projectionCtx = ctx;
        return *this;
    }

    // --- composite external write ---------------------------------------------
    // When set, this meter does NOT register its own GX service. Instead the runtime
    // raw-writes each key its projection fills to W/<portal>/<externalType>/<externalInstance>/<key>,
    // feeding a value a device can't self-measure onto that device's own service - e.g.
    // patroclus02 writing the Magnum inverter's real AC power onto hypnos's vebus device
    // (hypnos owns identity/state/V/I; patroclus02 owns the power). The projection MUST
    // emit the TARGET service's leaf paths (vebus uses "Ac/ActiveIn/L1/P", not the grid
    // meter's "Ac/L1/Power") and should emit 0 rather than skip when the CT is stale, so
    // the target never holds a phantom value. See [[inverter-accounting-direction]].
    const char* externalType = nullptr;     // e.g. "vebus"; null = normal own-service meter
    int externalInstance = -1;              // that service's device instance on the GX

    Meter& writeToExternal(const char* type, int instance) {
        externalType = type;
        externalInstance = instance;
        return *this;
    }
    bool isExternal() const { return externalType != nullptr; }

    int phaseCount() const {
        int n = 0;
        for (int i = 0; i < 3; i++) if (physicalPhase[i] >= 0) n++;
        return n;
    }

    // Fill `values` using the projection (or the default). Returns whether to publish.
    bool project(const MeterData& phys, JsonObject values) const {
        if (projection) return projection(*this, phys, values, projectionCtx);
        return defaultProjection(*this, phys, values);
    }
};

inline bool defaultProjection(const Meter& meter, const MeterData& phys, JsonObject values) {
    // A stale mapped phase is published as null (invalid on the GX), never skipped: a
    // skipped path keeps its last value on the GX, so a CAN gap would show a frozen,
    // plausible-looking reading (seen 2026-11-20 - grid voltage held at 120.6 V for ~2
    // min). Totals that include a stale phase are unknowable, so they go null too.
    float totalPower = 0;
    float totalEnergyRev = 0;
    bool anyValid = false;
    bool anyStale = false;
    const char* phasePaths[] = {"Ac/L1", "Ac/L2", "Ac/L3"};

    for (int v = 0; v < 3; v++) {
        int phys_i = meter.physicalPhase[v];
        if (phys_i < 0 || phys_i >= 3) continue;
        String base = String(phasePaths[v]);
        if (!isPhaseValid(phys, phys_i)) {
            anyStale = true;
            values[base + "/Voltage"] = nullptr;
            values[base + "/Current"] = nullptr;
            values[base + "/Power"] = nullptr;
            values[base + "/PowerFactor"] = nullptr;
            continue;  // energy counters are cumulative; leave the last good total
        }
        anyValid = true;
        const PhaseMeasurement& d = phys.phases[phys_i];
        values[base + "/Voltage"] = d.voltage;
        values[base + "/Current"] = d.current;
        values[base + "/Power"] = d.power;
        values[base + "/PowerFactor"] = d.powerFactor;
        values[base + "/Energy/Forward"] = d.energyForward;
        values[base + "/Energy/Reverse"] = d.energyReverse;

        totalPower += d.power;
        totalEnergyRev += d.energyReverse;
    }

    if (anyStale) {
        values["Ac/Power"] = nullptr;
    } else {
        values["Ac/Power"] = totalPower;
        values["Ac/Energy/Reverse"] = totalEnergyRev;
    }
    if (anyValid) {
        values["Ac/Frequency"] = phys.frequency;
        // Null until the meter's counter has been heard: a 0 would read on the GX as a
        // meter reset followed by a jump to the real total.
        if (phys.totalEnergyValid) {
            values["Ac/Energy/Forward"] = phys.totalEnergyForward;
        } else {
            values["Ac/Energy/Forward"] = nullptr;
        }
    } else {
        values["Ac/Frequency"] = nullptr;
    }
    return true;
}

}  // namespace patroclus

#endif  // PATROCLUS_VIRTUAL_METER_H
