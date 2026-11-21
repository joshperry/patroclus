/*
 * Coalescer - send a value only when it has meaningfully changed.
 *
 * The meter loop republishes every key at ~2 Hz, most of them unchanged (L3 = 0,
 * PF = 0, reverse energy = 0) or wobbling by a watt. Each publish is a WiFi/TLS write
 * on the board and a per-key fan-out on the GX, for nothing. A key is admitted when:
 *
 *   - it has never been sent (or the cache was reset),
 *   - it switched between a value and null (valid <-> invalid ALWAYS goes out at once),
 *   - it moved past its deadband relative to the LAST SENT value (so slow drift still
 *     goes out once it accumulates, rather than being swallowed step by step), or
 *   - it has not been sent for COALESCE_REFRESH_MS. Writes are QoS 0 and the GX drops
 *     values on a broker/state-daemon restart, so a periodic refresh is what bounds how
 *     long a lost write can stand.
 *
 * Deadbands are per path type, chosen against how the GX consumes these: nothing on the
 * Cerbo runs a fast loop on the AC meters (no ESS with a Magnum; the gen AC-load
 * condition averages over 20 s timers at kW thresholds), so +/-5 W is invisible.
 * The caller must reset() whenever the GX may have forgotten values: on (re)connect and
 * on handoff edges.
 */
#ifndef PATROCLUS_COALESCER_H
#define PATROCLUS_COALESCER_H

#include <Arduino.h>
#include <math.h>
#include <string.h>
#include "patroclus_config.h"

namespace patroclus {

class Coalescer {
public:
    // Decide whether `key` (= value `v`, or null when `isNull`) should be sent now, and
    // if so record it as sent. Fails OPEN: an unrecognised key or a full table sends.
    bool admit(const char* key, bool isNull, float v, unsigned long now) {
        Entry* e = find(key);
        if (!e) {
            if (n_ >= COALESCE_MAX_KEYS || strlen(key) >= sizeof(e_[0].key)) return true;
            e = &e_[n_++];
            strncpy(e->key, key, sizeof(e->key));
            record(e, isNull, v, now);
            return true;
        }
        bool send = isNull != e->isNull
                 || now - e->at >= COALESCE_REFRESH_MS
                 || (!isNull && fabsf(v - e->v) > band(key, e->v));
        if (send) record(e, isNull, v, now);
        return send;
    }

    // Forget everything: every key is sent on its next admit().
    void reset() { n_ = 0; }

    // Deadband for a path, by its leaf. Handles both the grid/genset names
    // (".../Power") and the vebus short forms (".../P").
    static float band(const char* key, float ref) {
        if (endsWith(key, "PowerFactor")) return 0.01f;
        if (endsWith(key, "Power") || endsWith(key, "/P")) {
            float rel = fabsf(ref) * COALESCE_POWER_REL;
            return rel > COALESCE_POWER_W ? rel : COALESCE_POWER_W;
        }
        if (endsWith(key, "Voltage") || endsWith(key, "/V")) return COALESCE_VOLTS;
        if (endsWith(key, "Current") || endsWith(key, "/I")) return COALESCE_AMPS;
        if (endsWith(key, "Frequency") || endsWith(key, "/F")) return 0.05f;
        if (strstr(key, "Energy")) return 0.01f;   // kWh
        return 0.0f;                               // anything else: any change
    }

private:
    struct Entry {
        char key[40];
        float v;
        bool isNull;
        unsigned long at;
    };

    Entry* find(const char* key) {
        for (int i = 0; i < n_; i++) {
            if (strcmp(e_[i].key, key) == 0) return &e_[i];
        }
        return nullptr;
    }

    static void record(Entry* e, bool isNull, float v, unsigned long now) {
        e->isNull = isNull;
        e->v = v;
        e->at = now;
    }

    static bool endsWith(const char* s, const char* suffix) {
        size_t ls = strlen(s), lx = strlen(suffix);
        return ls >= lx && strcmp(s + ls - lx, suffix) == 0;
    }

    Entry e_[COALESCE_MAX_KEYS];
    int n_ = 0;
};

}  // namespace patroclus

#endif  // PATROCLUS_COALESCER_H
