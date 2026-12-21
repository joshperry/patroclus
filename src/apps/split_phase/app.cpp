/*
 * apps/split_phase - patroclus01: the split-phase transfer-switch input.
 *
 * This board's MV-3P75CT has its two CTs on the L1 + L2 legs coming out of the
 * transfer switch (shore / generator) into the panel's split-phase input busses. We
 * publish them as a single 2-phase "grid" meter, so the GX sees the whole input feed.
 *
 * The inverter's own input/output metering lives on a separate board (apps/inverter,
 * patroclus02) with its CTs clamped at the inverter - see that app and the plan's
 * accounting notes.
 *
 * This inlet is transfer-switched (shore OR generator), so it can't be a static grid
 * meter: while a genset runs, its output feeds this same inlet. enableGensetHandoff
 * mirrors the reading onto hypnos's genset AC paths and zeros this grid service then, so
 * the power is counted once - as genset, not grid. hypnos owns the genset device and
 * zeros its AC when the genset stops (the complement of our fill).
 *
 * Build: pio run -e split_phase        (OTA: pio run -e split_phase_ota -t upload)
 */
#include "Runtime.h"

using namespace patroclus;

static Runtime rt;

void setup() {
    rt.setIdentity("patroclus01");

    // Split-phase shore/gen input, legs deliberately swapped: the inverter is fed from
    // physical L2, but its single-phase vebus service lives on GX leg L1. systemcalc
    // subtracts per leg (grid[Lx] - vebus.ActiveIn[Lx]), so the leg feeding the inverter
    // must be published as L1 or the inverter's own input shows up as a phantom AC load.
    rt.addMeter("grid_shore", "Shore Power", "grid")
        .mapPhase(0, 1)   // GX L1 <- physical L2 (feeds the inverter)
        .mapPhase(1, 0);  // GX L2 <- physical L1

    // While a genset runs, hand this inlet's reading to the genset service (and zero the
    // grid service) so the transfer-switched power isn't double-counted as grid+genset.
    rt.enableGensetHandoff("grid_shore");

    rt.begin();
}

void loop() {
    rt.loop();
}
