#include "Runtime.h"

#include <ESPmDNS.h>
#if ENABLE_HTTP_OTA
#include <Update.h>
#endif

namespace patroclus {

Runtime* Runtime::s_active = nullptr;

Runtime::Runtime()
    : mqttClient_(wifiClient_)
#if ENABLE_HTTP_OTA
    , httpServer_(HTTP_OTA_PORT)
#endif
{
}

// ============================================================================
// App-facing composition
// ============================================================================

void Runtime::setIdentity(const char* clientId, const char* version) {
    clientId_ = clientId;
    version_ = version;
}

Meter& Runtime::addMeter(const char* serviceId, const char* name, const char* deviceType) {
    if (meterCount_ >= GX_MAX_SERVICES) {
        // Out of service slots (GX_MAX_SERVICES). Hand back the last meter so the
        // caller's fluent chain still has something to touch; the meter is dropped.
        DEBUG_PRINTLN("addMeter: too many meters (raise GX_MAX_SERVICES)");
        return meters_[GX_MAX_SERVICES - 1];
    }
    Meter& m = meters_[meterCount_++];
    m.serviceId = serviceId;
    m.name = name;
    m.deviceType = deviceType;
    return m;
}

void Runtime::enableGensetHandoff(const char* inletMeterServiceId) {
    gensetHandoffEnabled_ = true;
    inletMeterId_ = inletMeterServiceId;
}

Meter* Runtime::gensetInletMeter() {
    if (!inletMeterId_) return nullptr;
    for (size_t i = 0; i < meterCount_; i++) {
        if (strcmp(meters_[i].serviceId, inletMeterId_) == 0) return &meters_[i];
    }
    return nullptr;
}

// ============================================================================
// Lifecycle
// ============================================================================

void Runtime::begin() {
    s_active = this;

#if ENABLE_SERIAL_DEBUG
    Serial.begin(SERIAL_BAUD);
    delay(1000);
    Serial.println("\n\n================================");
    Serial.println("Patroclus - VE.CAN Meter Reader");
    Serial.printf("Version: %s\n", version_);
    Serial.printf("Client ID: %s\n", clientId_);
    Serial.printf("Virtual meters: %d\n", (int)meterCount_);
    Serial.println("================================\n");

    for (size_t i = 0; i < meterCount_; i++) {
        Serial.printf("Meter %d: %s (%d-phase)\n", (int)i, meters_[i].name, meters_[i].phaseCount());
        for (int v = 0; v < 3; v++) {
            int phys = meters_[i].physicalPhase[v];
            if (phys >= 0) {
                Serial.printf("  Virtual L%d <- Physical L%d\n", v + 1, phys + 1);
            }
        }
    }
    Serial.println();
#endif

    // gx-projector-client service table: every OWN virtual meter registers as dbus type
    // "grid" (as v1 did); the grid-vs-acload identity travels as DeviceType in the
    // registration init instead (see fillMeterInitCb). External meters (writeToExternal)
    // register nothing - they raw-write onto another board's service - so they're skipped
    // here and the session announces only the own services.
    size_t ownCount = 0;
    for (size_t i = 0; i < meterCount_; i++) {
        if (meters_[i].isExternal()) {
            hasExternalTargets_ = true;
            continue;
        }
        services_[ownCount].tag = meters_[i].serviceId;
        services_[ownCount].type = "grid";
        ownCount++;
    }
    hasOwnServices_ = ownCount > 0;

    // Bring-up escape hatch: if portal discovery (retained N/<portal>/system/0/Serial)
    // ever proves flaky on a contributor board, -DGX_PORTAL_OVERRIDE="<portal>" seeds it
    // directly. Live discovery still overwrites this with the same value when it arrives.
#ifdef GX_PORTAL_OVERRIDE
    strncpy(discoveredPortal_, GX_PORTAL_OVERRIDE, sizeof(discoveredPortal_) - 1);
#endif

    // The session exposes the portal id + per-meter W/ topic bases; the client runs the
    // whole projector contract prologue and binds asynchronously. A pure-contributor
    // board (ownCount == 0) still connects, but learns the portal from a retained
    // N/<portal>/system/0/Serial subscription instead of a registration reply.
    gxSession_ = new gx::GxSession(clientId_, version_, services_, ownCount);
    gxClient_ = new gx::GxClient(mqttClient_, *gxSession_);
    gxClient_->setInitFiller(&Runtime::fillMeterInitCb, this);
    gxClient_->setMessageHandler(&Runtime::onProjectMessageCb, this);

    ledSetup();
    wifiSetup();
    mqttSetup();

    if (!canMeter_.begin()) {
        DEBUG_PRINTLN("TWAI setup failed - CAN will not work");
    }

    deviceState_ = STATE_INIT;
    stateEnteredTime_ = millis();
    DEBUG_PRINTLN("Setup complete, starting state machine");
}

void Runtime::loop() {
    unsigned long now = millis();

#if ENABLE_HTTP_OTA
    if (wifiIsConnected()) {
        httpServer_.handleClient();
    }
#endif

    // Skip normal processing during OTA
    if (otaInProgress_) {
        updateLedStatus();
        return;
    }

    // CAN is decoded on its own task (CanMeter::begin), not here - see CanMeter.h.

    if (mqttClient_.connected()) {
        mqttClient_.loop();
    }

    runStateMachine();
    updateLedStatus();
    handleSerialInput();
    publishCapturedFrames();

    if (deviceState_ != STATE_RUNNING) {
        return;
    }

    if (now - lastPublishTime_ >= PUBLISH_INTERVAL_MS) {
        lastPublishTime_ = now;
        publishAllMeters();
    }
}

// ============================================================================
// State Machine
// ============================================================================

void Runtime::changeState(DeviceState newState) {
    if (deviceState_ != newState) {
        DEBUG_PRINTF("State: %d -> %d\n", deviceState_, newState);
        deviceState_ = newState;
        stateEnteredTime_ = millis();
    }
}

void Runtime::runStateMachine() {
    unsigned long now = millis();
    unsigned long stateTime = now - stateEnteredTime_;

    switch (deviceState_) {
        case STATE_INIT:
            changeState(STATE_WIFI_CONNECT);
            break;

        case STATE_WIFI_CONNECT:
            if (wifiIsConnected()) {
                DEBUG_PRINTF("WiFi connected, IP: %s\n", WiFi.localIP().toString().c_str());

                if (MDNS.begin(clientId_)) {
                    DEBUG_PRINTF("mDNS: %s.local\n", clientId_);
                }

                httpOtaSetup();

                if (resolveMqttServer()) {
                    mqttClient_.setServer(mqttServerIP_, MQTT_PORT);
                    changeState(STATE_MQTT_CONNECT);
                } else {
                    DEBUG_PRINTLN("MQTT server resolution failed, retrying...");
                }
            } else {
                wifiConnect();
                if (stateTime > WIFI_CONNECT_TIMEOUT_MS) {
                    DEBUG_PRINTLN("WiFi timeout, retrying...");
                    WiFi.disconnect();
                    stateEnteredTime_ = now;
                }
            }
            break;

        case STATE_MQTT_CONNECT:
            if (!wifiIsConnected()) {
                changeState(STATE_WIFI_CONNECT);
                break;
            }

            if (mqttConnect()) {
                // gxClient.connect() already published the registration; wait for the
                // async DBus binding.
                changeState(STATE_WAIT_REGISTRATION);
            } else if (stateTime > MQTT_CONNECT_TIMEOUT_MS) {
                DEBUG_PRINTLN("MQTT timeout, retrying...");
                stateEnteredTime_ = now;
            }
            break;

        case STATE_WAIT_REGISTRATION:
            if (!mqttClient_.connected()) {
                changeState(STATE_MQTT_CONNECT);
                break;
            }

            if (registrationReady()) {
                DEBUG_PRINTLN("Registration/portal ready");
                publishLog(hasOwnServices_ ? "All meters registered"
                                           : String("Portal ready: ") + portalId());
                changeState(STATE_RUNNING);
                lastPublishTime_ = 0;    // Force immediate publish
                resetCoalescers();       // a (re)connect may have invalidated everything

                // Now the portal is known, arm the genset-handoff watch (per-connection).
                if (gensetHandoffEnabled_) {
                    char t[64];
                    snprintf(t, sizeof(t), "N/%s/genset/+/StatusCode", portalId());
                    mqttClient_.subscribe(t);
                    snprintf(t, sizeof(t), "N/%s/genset/+/Ac/#", portalId());
                    mqttClient_.subscribe(t);
                    // Follow hypnos's detected AC-input source (the actual transfer) so the
                    // handoff waits for the switch, not just the genset's run-state.
                    if (GENSET_HANDOFF_REQUIRE_TRANSFER) {
                        snprintf(t, sizeof(t), "N/%s/vebus/+/Ac/ActiveIn/ActiveInput", portalId());
                        mqttClient_.subscribe(t);
                    }
                    lastKeepalive_ = 0;   // force an immediate keepalive + full republish
                    keepaliveCount_ = 0;
                    DEBUG_PRINTLN("Genset handoff armed (subscribed StatusCode + Ac + vebus ActiveInput)");
                }
            } else if (stateTime > REGISTRATION_TIMEOUT_MS) {
                // Registration and binding are per-connection: retry means redoing the
                // whole handshake on a fresh connection.
                DEBUG_PRINTLN("Registration timeout, reconnecting...");
                mqttClient_.disconnect();
                changeState(STATE_MQTT_CONNECT);
            }
            break;

        case STATE_RUNNING:
            if (!wifiIsConnected()) {
                changeState(STATE_WIFI_CONNECT);
                break;
            }

            if (!mqttClient_.connected()) {
                changeState(STATE_MQTT_CONNECT);
                break;
            }

            if (gxClient_->needsRebind()) {
                // A re-announce reply carried different instances: our topic bases are
                // stale. Reconnect to rebind cleanly (connect() clears the flag).
                DEBUG_PRINTLN("Instance rebind required, reconnecting...");
                mqttClient_.disconnect();
                changeState(STATE_MQTT_CONNECT);
                break;
            }
            break;
    }
}

// ============================================================================
// WiFi
// ============================================================================

void Runtime::wifiSetup() {
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
}

bool Runtime::wifiConnect() {
    if (WiFi.status() == WL_CONNECTED) {
        return true;
    }

    unsigned long now = millis();
    if (now - lastWiFiAttempt_ < WIFI_RECONNECT_DELAY_MS) {
        return false;
    }
    lastWiFiAttempt_ = now;

    DEBUG_PRINTF("Connecting to WiFi: %s\n", WIFI_SSID);
    WiFi.begin(WIFI_SSID, WIFI_PASS);

    return false;
}

bool Runtime::wifiIsConnected() {
    return WiFi.status() == WL_CONNECTED;
}

bool Runtime::resolveMqttServer() {
    if (mqttServerIP_.fromString(MQTT_SERVER)) {
        DEBUG_PRINTF("MQTT server is IP: %s\n", mqttServerIP_.toString().c_str());
        return true;
    }

    DEBUG_PRINTF("Resolving %s...\n", MQTT_SERVER);
    if (WiFi.hostByName(MQTT_SERVER, mqttServerIP_)) {
        DEBUG_PRINTF("Resolved %s to %s\n", MQTT_SERVER, mqttServerIP_.toString().c_str());
        return true;
    }

    DEBUG_PRINTF("Failed to resolve %s\n", MQTT_SERVER);
    return false;
}

// ============================================================================
// MQTT / projector
// ============================================================================

void Runtime::mqttSetup() {
    topicCommand_ = String("device/") + clientId_ + "/Command";
    topicLog_ = String("device/") + clientId_ + "/Log";
    topicCapture_ = String("device/") + clientId_ + "/Capture";

#if MQTT_USE_TLS
    wifiClient_.setInsecure();   // Skip cert verification for self-signed
#endif
    mqttClient_.setCallback(&Runtime::mqttCallbackCb);
    mqttClient_.setBufferSize(2048);  // Larger buffer for captures
}

bool Runtime::mqttConnect() {
    if (mqttClient_.connected()) {
        return true;
    }

    unsigned long now = millis();
    if (now - lastMQTTAttempt_ < MQTT_RECONNECT_DELAY_MS) {
        return false;
    }
    lastMQTTAttempt_ = now;

    DEBUG_PRINTF("Connecting to MQTT: %s:%d\n", mqttServerIP_.toString().c_str(), MQTT_PORT);

    // The lib runs the whole contract prologue: CONNECT with will = RETAINED "0" on
    // device/<id>/online, retained online=1, subscribe DBus, publish the NON-retained v2
    // registration. Binding completes asynchronously in STATE_WAIT_REGISTRATION.
    if (gxClient_->connect(MQTT_USER, MQTT_PASS)) {
        DEBUG_PRINTLN("MQTT connected");

        mqttClient_.subscribe(topicCommand_.c_str());
        DEBUG_PRINTF("Subscribed to: %s\n", topicCommand_.c_str());

        // Composite-write boards need the GX portal id but register no service to be
        // told it. The system serial IS the portal id and is published retained, so a
        // wildcard subscription hands it to us on connect (routed via onProjectMessageCb).
        if (hasExternalTargets_) {
            mqttClient_.subscribe("N/+/system/0/Serial");
            DEBUG_PRINTLN("Subscribed to: N/+/system/0/Serial (portal discovery)");
        }
        // Genset-handoff subscriptions need the portal id, which isn't known until the
        // session binds - deferred to the STATE_RUNNING transition (subscribeGenset).

        publishLog(String("Online - ") + version_ + " @ " + WiFi.localIP().toString() +
                   " OTA: http://" + WiFi.localIP().toString() + ":" + String(HTTP_OTA_PORT) + "/update");

        return true;
    } else {
        DEBUG_PRINTF("MQTT connect failed, rc=%d\n", mqttClient_.state());
        return false;
    }
}

void Runtime::publishLog(const char* message) {
    if (mqttClient_.connected()) {
        mqttClient_.publish(topicLog_.c_str(), message);
    }
    DEBUG_PRINTLN(message);
}

void Runtime::publishLog(const String& message) {
    publishLog(message.c_str());
}

// Board-authored initial values for one meter's registration init, rebuilt on every
// (re-)announce. Under v2 these seed the dbus paths once at device build; the
// grid-vs-acload identity rides here as DeviceType.
void Runtime::fillMeterInitCb(const char* tag, JsonObject init, void* ctx) {
    Runtime* self = static_cast<Runtime*>(ctx);
    for (size_t i = 0; i < self->meterCount_; i++) {
        if (strcmp(self->meters_[i].serviceId, tag) != 0) continue;
        init["CustomName"] = self->meters_[i].name;
        init["DeviceType"] = self->meters_[i].deviceType;
        init["ProductId"] = 0xFFFF;
        init["ErrorCode"] = 0;
        return;
    }
}

// Non-contract messages forwarded from the lib's NotOurs path: our Command topic.
// Contract traffic (DBus binding, online self-heal, cookie re-announce, rebind
// detection) is consumed inside GxClient.
void Runtime::onProjectMessageCb(const char* topic, const uint8_t* payload,
                                 size_t length, void* ctx) {
    Runtime* self = static_cast<Runtime*>(ctx);
    char buffer[1024];
    if (length >= sizeof(buffer)) {
        DEBUG_PRINTLN("MQTT payload too large");
        return;
    }
    memcpy(buffer, payload, length);
    buffer[length] = '\0';

    DEBUG_PRINTF("MQTT received [%s]: %s\n", topic, buffer);

    if (self->topicCommand_ == topic) {
        self->handleCommand(buffer);
        return;
    }

    // N/<portal>/system/0/Serial -> the portal id (for external composite writes).
    self->learnPortalFromTopic(topic);

    // N/<portal>/genset/<inst>/{StatusCode,Ac/...} -> genset run-state + AC capability.
    // N/<portal>/vebus/<inst>/Ac/ActiveIn/ActiveInput -> inverter's detected transfer.
    if (self->gensetHandoffEnabled_) {
        self->handleGensetMessage(topic, (const uint8_t*)buffer, length);
        self->handleInverterTransferMessage(topic, (const uint8_t*)buffer, length);
    }
}

void Runtime::mqttCallbackCb(char* topic, byte* payload, unsigned int length) {
    if (s_active && s_active->gxClient_) {
        s_active->gxClient_->handleMessage(topic, payload, length);
    }
}

// ============================================================================
// Publishing
// ============================================================================

// {"topicPath":"W/<portal>/grid/<inst>","values":{...}} - null when not bound. The
// meter's projection fills the values (default = direct per-leg copy).
void Runtime::publishVirtualMeter(Meter& meter) {
    JsonDocument doc;
    JsonObject values = gxSession_->proxyValues(doc, meter.serviceId);
    if (values.isNull()) return;   // not bound

    if (!meter.project(canMeter_.data(), values)) return;  // nothing fresh to publish

    // Coalesce: drop keys that haven't meaningfully changed (removal after the walk -
    // removing while iterating would invalidate the iterator).
    Coalescer& c = meterCoal_[&meter - meters_];
    unsigned long now = millis();
    const char* drop[COALESCE_MAX_KEYS * 2];
    size_t nDrop = 0;
    for (JsonPair kv : values) {
        bool isNull = kv.value().isNull();
        float v = isNull ? 0.0f : kv.value().as<float>();
        if (!c.admit(kv.key().c_str(), isNull, v, now) && nDrop < sizeof(drop) / sizeof(drop[0])) {
            drop[nDrop++] = kv.key().c_str();
        }
    }
    for (size_t i = 0; i < nDrop; i++) values.remove(drop[i]);
    if (values.size() == 0) return;   // nothing changed

    gxClient_->publishProxy(doc);   // streamed to device/<id>/Proxy, non-retained
}

// A composite external meter: raw-write each projected key to W/<portal>/<type>/<inst>/<key>
// on a service THIS board doesn't own (patroclus02 -> hypnos's vebus). We aren't the
// service's freakent registrant so we can't use the Proxy channel; raw W/ writes go
// straight through the flashmq dbus bridge (the technique the old genset handoff used).
void Runtime::publishExternalMeter(Meter& meter) {
    const char* portal = portalId();
    if (!portal || !portal[0]) return;          // portal not learned yet
    if (meter.externalInstance < 0) return;

    JsonDocument doc;
    JsonObject values = doc.to<JsonObject>();
    if (!meter.project(canMeter_.data(), values)) return;  // projection declined

    char topic[128];
    char payload[48];
    Coalescer& c = meterCoal_[&meter - meters_];
    unsigned long now = millis();
    for (JsonPair kv : values) {
        if (!c.admit(kv.key().c_str(), kv.value().isNull(), kv.value().as<float>(), now)) continue;
        int n = snprintf(topic, sizeof(topic), "W/%s/%s/%d/%s",
                         portal, meter.externalType, meter.externalInstance, kv.key().c_str());
        if (n <= 0 || n >= (int)sizeof(topic)) continue;
        snprintf(payload, sizeof(payload), "{\"value\":%.2f}", kv.value().as<float>());
        mqttClient_.publish(topic, payload);
    }
}

// Log each physical phase's CAN freshness EDGE (fresh <-> stale), so a meter gap
// leaves a record instead of only a frozen-then-invalid value on the GX.
void Runtime::logPhaseFreshness() {
    const MeterData& d = canMeter_.data();
    const char* names[] = {"L1", "L2", "L3"};
    for (int i = 0; i < 3; i++) {
        int8_t fresh = isPhaseValid(d, i) ? 1 : 0;
        if (phaseFresh_[i] >= 0 && fresh != phaseFresh_[i]) {
            publishLog(String("CAN ") + names[i] + (fresh ? " fresh again" :
                       " STALE (no frame for " + String(CAN_TIMEOUT_MS) + " ms); publishing invalid"));
        }
        phaseFresh_[i] = fresh;
    }
}

void Runtime::publishAllMeters() {
    pumpGensetKeepalive();
    logPhaseFreshness();

    // Hand off to the genset only when it's running AND advertises writable AC paths
    // (else we'd drop the inlet power into a genset that can't show it) - and, when
    // REQUIRE_TRANSFER, only once the inverter confirms the input actually transferred to
    // the generator (vebus Ac/ActiveIn/ActiveInput == GENSET). StatusCode==Running leads
    // the physical transfer switch, so gating on it alone swaps a beat early.
    bool baseline = gensetHandoffEnabled_ && gensetRunning_ && gensetAcCapable_
                    && portalId()[0] && gensetInstance_ >= 0;
    bool fallback = GENSET_HANDOFF_FALLBACK_MS > 0 && gensetRunningSince_ != 0
                    && (millis() - gensetRunningSince_) >= (unsigned long)GENSET_HANDOFF_FALLBACK_MS;
    bool handoff  = baseline && (!GENSET_HANDOFF_REQUIRE_TRANSFER
                                 || inverterOnGenset_ || fallback);

    // One-shot notice when the genset is running + AC-capable but the transfer never
    // confirmed (strict mode, no fallback): the inlet deliberately stays on grid. Makes
    // the "never swapped" case loud instead of silent.
    if (GENSET_HANDOFF_REQUIRE_TRANSFER && !transferNotice_ && baseline && !handoff
        && gensetRunningSince_ != 0
        && (millis() - gensetRunningSince_) >= (unsigned long)GENSET_TRANSFER_NOTICE_MS) {
        transferNotice_ = true;
        publishLog(String("Genset running but inverter has not confirmed the transfer "
                          "(ActiveInput=") + inverterActiveInput_ + "); inlet stays on grid");
    }

    Meter* inlet = handoff ? gensetInletMeter() : nullptr;

    // A handoff edge moves the inlet's power between two services; resend everything on
    // both so neither is left holding a coalesced-away value.
    if (handoff != handoffActive_) resetCoalescers();

    for (size_t i = 0; i < meterCount_; i++) {
        Meter& m = meters_[i];
        if (m.isExternal()) {
            publishExternalMeter(m);
        } else if (inlet && &m == inlet) {
            // Transfer switch is feeding the genset: mirror the inlet reading onto the
            // genset AC paths and zero this grid service (counted once, as genset). Both
            // go via raw W/ so they land together (a proxy-path zero lagged + briefly
            // double-counted in the original firmware).
            writeGensetAc(m, false);
            zeroInletGrid(m);
        } else {
            publishVirtualMeter(m);
        }
    }

    // Edge logging (test visibility) + OFF-edge zeroing. On the OFF edge, zero the genset
    // AC once, synced with the grid meter resuming real values, to close the window before
    // hypnos's own StatusCode-driven zero lands (hypnos is the durable zeroer; this just
    // tightens the seam).
    if (handoff && !handoffActive_) {
        unsigned long dt = gensetRunningSince_ ? (millis() - gensetRunningSince_) : 0;
        publishLog(String("Genset handoff ON: inlet -> genset (") +
                   (inverterOnGenset_ ? "transfer-confirmed" : "fallback") +
                   ", " + dt + "ms after running)");
    } else if (handoffActive_ && !handoff) {
        Meter* m = gensetInletMeter();
        if (m && portalId()[0] && gensetInstance_ >= 0) writeGensetAc(*m, true);
        publishLog("Genset handoff OFF: inlet -> grid");
    }
    handoffActive_ = handoff;
}

// Raw W/ write onto any service's dbus path (ours or another board's).
void Runtime::resetCoalescers() {
    for (size_t i = 0; i < GX_MAX_SERVICES; i++) meterCoal_[i].reset();
    gensetCoal_.reset();
}

void Runtime::writeW(const char* service, int instance, const char* leaf, float val,
                     Coalescer* c) {
    const char* portal = portalId();
    if (!portal[0] || instance < 0) return;
    if (c && !c->admit(leaf, false, val, millis())) return;
    char topic[96];
    int n = snprintf(topic, sizeof(topic), "W/%s/%s/%d/%s", portal, service, instance, leaf);
    if (n <= 0 || n >= (int)sizeof(topic)) return;
    char payload[48];
    snprintf(payload, sizeof(payload), "{\"value\":%.2f}", val);
    mqttClient_.publish(topic, payload);
}

// Invalidate a path on a service we don't own (W/ null -> the GX shows it as unknown).
void Runtime::writeWNull(const char* service, int instance, const char* leaf,
                         Coalescer* c) {
    const char* portal = portalId();
    if (!portal[0] || instance < 0) return;
    if (c && !c->admit(leaf, true, 0.0f, millis())) return;
    char topic[96];
    int n = snprintf(topic, sizeof(topic), "W/%s/%s/%d/%s", portal, service, instance, leaf);
    if (n <= 0 || n >= (int)sizeof(topic)) return;
    mqttClient_.publish(topic, "{\"value\":null}");
}

// Keep the GX pushing non-retained N/ genset topics (StatusCode/Ac), which it stops
// after ~60 s of no keepalive. The first of a connection (and every Nth) forces a full
// republish so a genset that appeared after we connected is (re)learned.
void Runtime::pumpGensetKeepalive() {
    if (!gensetHandoffEnabled_ || !mqttClient_.connected() || !portalId()[0]) return;
    unsigned long now = millis();
    if (lastKeepalive_ != 0 && now - lastKeepalive_ < GENSET_KEEPALIVE_MS) return;
    lastKeepalive_ = now;

    char topic[48];
    snprintf(topic, sizeof(topic), "R/%s/keepalive", portalId());
    bool full = (keepaliveCount_ % GENSET_REPUBLISH_EVERY) == 0;
    keepaliveCount_++;
    mqttClient_.publish(topic, full ? "" : "{\"keepalive-options\":[\"suppress-republish\"]}");
}

// N/<portal>/genset/<inst>/{StatusCode,Ac/...}: track the genset's run-state and whether
// it advertises writable AC paths (a genset without them never becomes capable, so we
// safely leave the inlet on grid). Generic - follows whichever genset is running.
void Runtime::handleGensetMessage(const char* topic, const uint8_t* payload, size_t length) {
    const char* portal = portalId();
    if (!portal[0]) return;
    char prefix[48];
    int plen = snprintf(prefix, sizeof(prefix), "N/%s/genset/", portal);
    if (plen <= 0 || strncmp(topic, prefix, plen) != 0) return;
    const char* rest = topic + plen;          // "<inst>/<sub>"
    const char* slash = strchr(rest, '/');
    if (!slash || slash == rest) return;
    int inst = atoi(rest);
    const char* sub = slash + 1;

    if (strcmp(sub, "StatusCode") == 0) {
        JsonDocument doc;
        if (deserializeJson(doc, payload, length)) return;
        if (doc["value"].isNull()) return;
        gensetInstance_ = inst;
        bool run = doc["value"].as<int>() == GENSET_RUNNING_STATUSCODE;
        if (run != gensetRunning_) {
            gensetRunning_ = run;
            gensetRunningSince_ = run ? millis() : 0;
            if (!run) transferNotice_ = false;   // re-arm the one-shot for the next run
            DEBUG_PRINTF("Genset %d -> %s\n", inst, run ? "RUNNING" : "stopped");
        }
    } else if (strncmp(sub, "Ac/", 3) == 0) {
        gensetInstance_ = inst;
        if (!gensetAcCapable_) {
            gensetAcCapable_ = true;
            DEBUG_PRINTF("Genset %d advertises writable AC paths\n", inst);
        }
    }
}

// N/<portal>/vebus/<inst>/Ac/ActiveIn/ActiveInput: hypnos's AcInputSelector publishes the
// input source it has actually locked onto - AC_IN_1(0)=shore, AC_IN_2(1)=generator,
// NONE(240)=inverting. It keys off the real AC transfer (not the genset run-state), so this
// is our "the switch has flopped to the gen" signal. We gate the handoff on it.
void Runtime::handleInverterTransferMessage(const char* topic, const uint8_t* payload, size_t length) {
    if (!GENSET_HANDOFF_REQUIRE_TRANSFER) return;
    const char* portal = portalId();
    if (!portal[0]) return;
    char prefix[48];
    int plen = snprintf(prefix, sizeof(prefix), "N/%s/vebus/", portal);
    if (plen <= 0 || strncmp(topic, prefix, plen) != 0) return;
    // rest = "<inst>/Ac/ActiveIn/ActiveInput"; match only the ActiveInput leaf.
    const char* rest = topic + plen;
    const char* leaf = strchr(rest, '/');
    if (!leaf || strcmp(leaf, "/Ac/ActiveIn/ActiveInput") != 0) return;

    JsonDocument doc;
    if (deserializeJson(doc, payload, length)) return;
    if (doc["value"].isNull()) return;
    int v = doc["value"].as<int>();
    if (v == inverterActiveInput_) return;
    inverterActiveInput_ = v;
    bool onGen = (v == VEBUS_ACTIVEINPUT_GENSET);
    if (onGen != inverterOnGenset_) {
        inverterOnGenset_ = onGen;
        publishLog(String("Inverter ActiveInput=") + v +
                   (onGen ? " -> GENSET (transfer confirmed)" : " -> shore/none"));
    }
}

// Mirror the inlet meter's per-leg readings onto W/<portal>/genset/<inst>/Ac/* (or zero
// them). Matches hypnos's genset AC path set (its zero_gen_ac complement).
void Runtime::writeGensetAc(const Meter& inlet, bool zero) {
    if (gensetInstance_ < 0) return;
    const MeterData& phys = canMeter_.data();
    const char* legs[] = {"Ac/L1", "Ac/L2", "Ac/L3"};
    char leaf[40];
    float total = 0;
    bool anyValid = false;
    bool anyStale = false;
    for (int v = 0; v < 3; v++) {
        int ph = inlet.physicalPhase[v];
        if (ph < 0 || ph >= 3) continue;
        // A stale leg is invalidated, not re-sent: re-writing the last CAN reading every
        // cycle is what held the genset at a phantom 2072 W through a ~2 min CAN gap
        // (2026-11-20). Zeroing (handoff OFF) is a real value and is always written.
        if (!zero && !isPhaseValid(phys, ph)) {
            anyStale = true;
            snprintf(leaf, sizeof(leaf), "%s/Voltage", legs[v]); writeWNull("genset", gensetInstance_, leaf, &gensetCoal_);
            snprintf(leaf, sizeof(leaf), "%s/Current", legs[v]); writeWNull("genset", gensetInstance_, leaf, &gensetCoal_);
            snprintf(leaf, sizeof(leaf), "%s/Power",   legs[v]); writeWNull("genset", gensetInstance_, leaf, &gensetCoal_);
            continue;
        }
        anyValid = true;
        const PhaseMeasurement& d = phys.phases[ph];
        float powr = zero ? 0.0f : d.power;
        snprintf(leaf, sizeof(leaf), "%s/Voltage", legs[v]); writeW("genset", gensetInstance_, leaf, zero ? 0.0f : d.voltage, &gensetCoal_);
        snprintf(leaf, sizeof(leaf), "%s/Current", legs[v]); writeW("genset", gensetInstance_, leaf, zero ? 0.0f : d.current, &gensetCoal_);
        snprintf(leaf, sizeof(leaf), "%s/Power",   legs[v]); writeW("genset", gensetInstance_, leaf, powr, &gensetCoal_);
        total += powr;
    }
    if (anyStale) writeWNull("genset", gensetInstance_, "Ac/Power", &gensetCoal_);
    else writeW("genset", gensetInstance_, "Ac/Power", total, &gensetCoal_);
    if (zero || anyValid) writeW("genset", gensetInstance_, "Ac/Frequency", zero ? 0.0f : phys.frequency, &gensetCoal_);
    else writeWNull("genset", gensetInstance_, "Ac/Frequency", &gensetCoal_);
}

// Zero the inlet meter's OWN grid service power paths (raw W/, synced with the genset
// write) so the transfer-switched power is reported once - as genset, not grid.
void Runtime::zeroInletGrid(const Meter& inlet) {
    int inst = gxSession_->instance(inlet.serviceId);
    if (inst < 0) return;
    const char* legPower[] = {"Ac/L1/Power", "Ac/L2/Power", "Ac/L3/Power"};
    for (int v = 0; v < 3; v++) {
        if (inlet.physicalPhase[v] < 0) continue;
        writeW("grid", inst, legPower[v], 0.0f, &meterCoal_[&inlet - meters_]);
    }
    writeW("grid", inst, "Ac/Power", 0.0f, &meterCoal_[&inlet - meters_]);
}

// The GX portal id: from the session once our own services bind, else the value
// discovered from a retained N/<portal>/system/0/Serial (pure-contributor boards).
const char* Runtime::portalId() const {
    if (gxSession_ && gxSession_->bound()) return gxSession_->portalId();
    return discoveredPortal_;
}

// Ready to run: own services (if any) are bound, AND the portal is known (if we need it
// for external writes). A board with only own services is ready on bind; a pure
// contributor is ready once the portal is discovered.
bool Runtime::registrationReady() const {
    bool ownReady = !hasOwnServices_ || (gxSession_ && gxSession_->bound());
    bool extReady = !hasExternalTargets_ || (portalId()[0] != '\0');
    return ownReady && extReady;
}

// Cache the portal id from a "N/<portal>/system/0/Serial" topic (the system serial IS
// the portal id). Ignores any other topic.
void Runtime::learnPortalFromTopic(const char* topic) {
    if (!topic || strncmp(topic, "N/", 2) != 0) return;
    const char* portal = topic + 2;
    const char* slash = strchr(portal, '/');
    if (!slash) return;
    if (strcmp(slash, "/system/0/Serial") != 0) return;

    size_t len = (size_t)(slash - portal);
    if (len == 0 || len >= sizeof(discoveredPortal_)) return;
    if (strncmp(discoveredPortal_, portal, len) == 0 && discoveredPortal_[len] == '\0') {
        return;  // unchanged
    }
    memcpy(discoveredPortal_, portal, len);
    discoveredPortal_[len] = '\0';
    DEBUG_PRINTF("Portal discovered: %s\n", discoveredPortal_);
}

void Runtime::publishCapturedFrames() {
    if (!canMeter_.captureEnabled() || canMeter_.captureCount() == 0) return;
    if (!mqttClient_.connected()) return;

    unsigned long now = millis();
    if (now - lastCapturePublish_ < CAN_CAPTURE_INTERVAL_MS) return;
    lastCapturePublish_ = now;

    JsonDocument doc;
    JsonArray frames = doc.to<JsonArray>();

    static CanCapture caps[CAN_CAPTURE_BUFFER_SIZE];
    int n = canMeter_.takeCapture(caps, CAN_CAPTURE_BUFFER_SIZE);
    for (int i = 0; i < n; i++) {
        const CanCapture& cap = caps[i];
        JsonObject frame = frames.add<JsonObject>();

        char idStr[12];
        if (cap.extd) {
            snprintf(idStr, sizeof(idStr), "%08X", cap.id);
        } else {
            snprintf(idStr, sizeof(idStr), "%03X", cap.id);
        }
        frame["id"] = idStr;

        char dataStr[24];
        int pos = 0;
        for (int j = 0; j < cap.len; j++) {
            pos += snprintf(dataStr + pos, sizeof(dataStr) - pos, "%02X", cap.data[j]);
        }
        frame["d"] = dataStr;
    }

    char payload[2048];
    size_t len = serializeJson(doc, payload, sizeof(payload));

    if (len > 0 && len < sizeof(payload)) {
        mqttClient_.publish(topicCapture_.c_str(), payload);
    }

}

// ============================================================================
// Commands
// ============================================================================

void Runtime::handleCommand(const char* cmd) {
    String command = String(cmd);
    command.trim();
    command.toUpperCase();

    DEBUG_PRINTF("Command received: %s\n", command.c_str());

    if (command == "STATUS") {
        const MeterData& md = canMeter_.data();
        String response = "--- Status ---\n";
        response += "Version: " + String(version_) + "\n";
        response += "State: " + String(deviceState_) + "\n";
        response += "WiFi: " + WiFi.localIP().toString() + "\n";
        response += "MQTT: " + String(mqttClient_.connected() ? "Connected" : "Disconnected") + "\n";
        response += "OTA: http://" + WiFi.localIP().toString() + ":" + String(HTTP_OTA_PORT) + "/update\n";
        response += "Freq: " + String(md.frequency, 2) + " Hz\n";
        response += "Total Energy: " + String(md.totalEnergyForward, 3) + " kWh\n";

        response += "CAN: " + canMeter_.busHealth() + "\n";
        response += "\nPhysical Phases:\n";
        const char* phaseNames[] = {"L1", "L2", "L3"};
        for (int i = 0; i < 3; i++) {
            const PhaseMeasurement& data = md.phases[i];
            response += "  " + String(phaseNames[i]) + ": ";
            response += "V=" + String(data.voltage, 1);
            response += " I=" + String(data.current, 2);
            response += " P=" + String(data.power, 0);
            response += " PF=" + String(data.powerFactor, 3);
            // Same freshness test the publish path uses; "never" = no frame since boot.
            if (!data.valid) response += " (never)\n";
            else response += String(" (") + (isPhaseValid(md, i) ? "ok" : "STALE") + ", "
                             + String((millis() - data.lastUpdate) / 1000.0f, 1) + "s ago)\n";
        }

        // Virtual meters (own services bind all-or-nothing; external meters raw-write
        // onto another board's service once the portal is known).
        response += "\nPortal: " + String(portalId()[0] ? portalId() : "(unknown)") + "\n";
        response += "Virtual Meters (";
        response += String(registrationReady() ? "ready" : "pending");
        response += "):\n";
        for (size_t i = 0; i < meterCount_; i++) {
            response += "  " + String(meters_[i].name);
            if (meters_[i].isExternal()) {
                response += " -> " + String(meters_[i].externalType) + "/" +
                            String(meters_[i].externalInstance) + " (ext)\n";
            } else {
                response += " inst=" + String(gxSession_->instance(meters_[i].serviceId)) + "\n";
            }
        }

        if (gensetHandoffEnabled_) {
            response += "\nGenset handoff: inlet=" + String(inletMeterId_ ? inletMeterId_ : "?");
            response += " genset=" + String(gensetInstance_);
            response += " running=" + String(gensetRunning_ ? "yes" : "no");
            response += " acCapable=" + String(gensetAcCapable_ ? "yes" : "no");
            response += " active=" + String(handoffActive_ ? "YES" : "no") + "\n";
        }

        publishLog(response);
    }
    else if (command == "CANDUMP") {
        canMeter_.setSerialDump(!canMeter_.serialDump());
        publishLog(String("Serial CAN dump: ") + (canMeter_.serialDump() ? "ON" : "OFF"));
    }
    else if (command == "CAPTURE") {
        canMeter_.setCaptureEnabled(!canMeter_.captureEnabled());
        publishLog(String("MQTT CAN capture: ") + (canMeter_.captureEnabled() ? "ON" : "OFF"));
    }
    else if (command == "REBOOT") {
        publishLog("Rebooting...");
        delay(500);
        ESP.restart();
    }
    else if (command == "HELP") {
        String help = "Commands:\n";
        help += "  STATUS  - Show device status\n";
        help += "  CANDUMP - Toggle serial CAN dump\n";
        help += "  CAPTURE - Toggle MQTT CAN capture\n";
        help += "  REBOOT  - Restart device\n";
        help += "  HELP    - Show this help\n";
        help += "OTA: POST firmware to http://<ip>:" + String(HTTP_OTA_PORT) + "/update";
        publishLog(help);
    }
    else {
        publishLog("Unknown command. Type HELP for list.");
    }
}

void Runtime::handleSerialInput() {
    static String inputBuffer;

    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\n' || c == '\r') {
            if (inputBuffer.length() > 0) {
                handleCommand(inputBuffer.c_str());
                inputBuffer = "";
            }
        } else {
            inputBuffer += c;
        }
    }
}

// ============================================================================
// LED status
// ============================================================================

#if ENABLE_LED_STATUS
void Runtime::ledSetup() {
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LED_OFF);
}

void Runtime::ledSolid() {
    digitalWrite(LED_PIN, LED_ON);
}

void Runtime::ledOff() {
    digitalWrite(LED_PIN, LED_OFF);
}

void Runtime::ledBlink(unsigned long intervalMs) {
    unsigned long now = millis();
    if (now - lastLedToggle_ >= intervalMs) {
        lastLedToggle_ = now;
        ledState_ = !ledState_;
        digitalWrite(LED_PIN, ledState_ ? LED_ON : LED_OFF);
    }
}

void Runtime::ledDoubleBlink() {
    unsigned long phase = (millis() / 100) % 20;
    if (phase == 0 || phase == 2) {
        digitalWrite(LED_PIN, LED_ON);
    } else {
        digitalWrite(LED_PIN, LED_OFF);
    }
}

void Runtime::updateLedStatus() {
    if (otaInProgress_) {
        ledBlink(50);   // Very fast blink during OTA
        return;
    }

    switch (deviceState_) {
        case STATE_WIFI_CONNECT:
            ledBlink(500);      // 1Hz - slow blink
            break;
        case STATE_MQTT_CONNECT:
            ledBlink(125);      // 4Hz - fast blink
            break;
        case STATE_WAIT_REGISTRATION:
            ledDoubleBlink();
            break;
        case STATE_RUNNING:
            ledSolid();
            break;
        default:
            ledOff();
            break;
    }
}
#else
void Runtime::ledSetup() {}
void Runtime::ledSolid() {}
void Runtime::ledOff() {}
void Runtime::ledBlink(unsigned long) {}
void Runtime::ledDoubleBlink() {}
void Runtime::updateLedStatus() {}
#endif

// ============================================================================
// HTTP OTA
// ============================================================================

#if ENABLE_HTTP_OTA

void Runtime::handleOtaIndex() {
    httpServer_.send(200, "text/html",
        String("<html><head><title>Patroclus OTA</title></head><body>"
        "<h1>Patroclus OTA Update</h1>"
        "<p>Version: ") + version_ + "</p>"
        "<form method='POST' action='/update' enctype='multipart/form-data'>"
        "<input type='file' name='firmware' accept='.bin'><br><br>"
        "<input type='submit' value='Upload Firmware'>"
        "</form></body></html>"
    );
}

void Runtime::handleOtaUpdate() {
    httpServer_.sendHeader("Connection", "close");
    if (Update.hasError()) {
        httpServer_.send(500, "text/plain", "Update failed: " + String(Update.errorString()));
    } else {
        httpServer_.send(200, "text/plain", "OK - Rebooting...");
        delay(500);
        ESP.restart();
    }
}

void Runtime::handleOtaUpload() {
    HTTPUpload& upload = httpServer_.upload();

    if (upload.status == UPLOAD_FILE_START) {
        otaInProgress_ = true;
        DEBUG_PRINTF("OTA Start: %s\n", upload.filename.c_str());
        publishLog("OTA update starting: " + upload.filename);

        if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
            DEBUG_PRINTF("Update.begin failed: %s\n", Update.errorString());
            publishLog("OTA begin failed: " + String(Update.errorString()));
        }
    }
    else if (upload.status == UPLOAD_FILE_WRITE) {
        if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
            DEBUG_PRINTF("Update.write failed: %s\n", Update.errorString());
        }
        static size_t lastReport = 0;
        if (upload.totalSize - lastReport > 100000) {
            DEBUG_PRINTF("OTA Progress: %u bytes\n", upload.totalSize);
            lastReport = upload.totalSize;
        }
    }
    else if (upload.status == UPLOAD_FILE_END) {
        if (Update.end(true)) {
            DEBUG_PRINTF("OTA Success: %u bytes\n", upload.totalSize);
            publishLog("OTA complete: " + String(upload.totalSize) + " bytes");
        } else {
            DEBUG_PRINTF("Update.end failed: %s\n", Update.errorString());
            publishLog("OTA end failed: " + String(Update.errorString()));
        }
        otaInProgress_ = false;
    }
    else if (upload.status == UPLOAD_FILE_ABORTED) {
        Update.abort();
        otaInProgress_ = false;
        DEBUG_PRINTLN("OTA Aborted");
        publishLog("OTA aborted");
    }
}

void Runtime::handleOtaVersion() {
    String json = String("{\"version\":\"") + version_ + "\",\"client_id\":\"" + clientId_ + "\"}";
    httpServer_.send(200, "application/json", json);
}

void Runtime::httpOtaSetup() {
    httpServer_.on("/", HTTP_GET, [this]() { handleOtaIndex(); });
    httpServer_.on("/version", HTTP_GET, [this]() { handleOtaVersion(); });
    httpServer_.on("/update", HTTP_POST, [this]() { handleOtaUpdate(); }, [this]() { handleOtaUpload(); });
    httpServer_.begin();
    DEBUG_PRINTF("HTTP OTA server on port %d\n", HTTP_OTA_PORT);
}

#else
void Runtime::httpOtaSetup() {}
#endif

}  // namespace patroclus
