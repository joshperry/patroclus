/*
 * apps/inverter - patroclus02: the inverter's input and output.
 *
 * This board's MV-3P75CT has one CT on the inverter's (single-phase) input
 * conductor and one on its output-bus conductor. The Magnum inverter is registered on
 * the GX as a com.victronenergy.vebus device by hypnos, but the Magnum's RS485 protocol
 * can't measure real AC power - hypnos publishes only V/I/ActiveInput. So patroclus02 is
 * a "composite device" contributor: hypnos owns the inverter's identity/state/Mode and
 * the AC-input selection; patroclus02 owns the AC power numbers, raw-writing them onto
 * hypnos's vebus service (W/<portal>/vebus/<inst>/Ac/{ActiveIn,Out}/L1/P).
 *
 * That lets Venus systemcalc compute the load split natively:
 *   ConsumptionOnInput[Lx] = grid_meter[Lx] - vebus.Ac/ActiveIn[Lx]/P   (shore/gen-only
 *       loads, e.g. the two roof HVAC units, siblings of the inverter on patroclus01's
 *       split-phase "Shore Power" grid meter)
 *   ConsumptionOnOutput    = vebus.Ac/Out/P                             (loads behind the
 *       inverter)
 * The inverter is single-phase, so both writes land on vebus leg L1; Venus treats the
 * absent vebus L2 as 0. It is physically fed from shore L2, so patroclus01 publishes that
 * leg as GX L1 (see apps/split_phase) to make the per-leg subtraction line up.
 *
 * Physical channel vs. published leg are decoupled: the MV-3P75CT draws its own supply
 * from its L1 voltage terminal, so the ALWAYS-LIVE inverter output is wired to physical
 * channel L1 (keeps the meter powered with no shore/gen input) and the inverter input to
 * physical L2 - while both still publish onto vebus L1.
 *
 * Build: pio run -e inverter           (OTA: pio run -e inverter_ota -t upload)
 */
#include "Runtime.h"

using namespace patroclus;

// hypnos registers the Magnum vebus device at this GX device instance (localsettings-
// stable; confirmed live). Override with -DVEBUS_INSTANCE=<n> if it ever moves.
#ifndef VEBUS_INSTANCE
#define VEBUS_INSTANCE 1
#endif

static Runtime rt;

// Fill the vebus AC power leaves for one single-phase CT. `meter.physicalPhase[0]` is the
// CT this meter reads; `legPath`/`totalPath` are the target service's per-leg and total
// power leaves. Writes 0 (not skip) when the CT is stale so the vebus never holds a
// phantom power after patroclus02 loses its meter feed.
static bool projectVebusPower(const Meter& m, const MeterData& phys, JsonObject values,
                              const char* legPath, const char* totalPath) {
    int ct = m.physicalPhase[0];
    float p = isPhaseValid(phys, ct) ? phys.phases[ct].power : 0.0f;
    values[legPath] = p;
    values[totalPath] = p;
    return true;
}

// Inverter AC input -> the vebus active-input power (what systemcalc subtracts from the
// grid meter to get ConsumptionOnInput).
static bool projectInvInput(const Meter& m, const MeterData& phys, JsonObject v, void*) {
    return projectVebusPower(m, phys, v, "Ac/ActiveIn/L1/P", "Ac/ActiveIn/P");
}

// Inverter AC output -> the vebus output power (ConsumptionOnOutput).
static bool projectInvOutput(const Meter& m, const MeterData& phys, JsonObject v, void*) {
    return projectVebusPower(m, phys, v, "Ac/Out/L1/P", "Ac/Out/P");
}

void setup() {
    rt.setIdentity("patroclus02");

    // Inverter input CT on physical L2 (output takes the meter-powered L1 channel),
    // written onto hypnos's vebus AC-input power.
    rt.addMeter("inv_input", "Inverter Input", "vebus")
        .mapPhase(0, 1)
        .writeToExternal("vebus", VEBUS_INSTANCE)
        .setProjection(projectInvInput);

    // Inverter output CT on physical L1 (always live -> keeps the MV-3P75CT powered),
    // written onto the vebus AC-output power.
    rt.addMeter("inv_output", "Inverter Output", "vebus")
        .mapPhase(0, 0)
        .writeToExternal("vebus", VEBUS_INSTANCE)
        .setProjection(projectInvOutput);

    rt.begin();
}

void loop() {
    rt.loop();
}
