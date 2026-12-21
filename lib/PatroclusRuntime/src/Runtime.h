/*
 * Runtime - the generic Patroclus firmware an app builds on.
 *
 * Mirrors the composition split used by the sibling switchy/hypnos projects: this
 * library owns hardware (CAN via CanMeter), WiFi, MQTT, the gx-device-projector
 * contract, the publish loop, HTTP OTA, the LED, and the command interface. A thin
 * per-instance app (src/apps/<name>/app.cpp) owns setup()/loop(), composes its virtual
 * meters through the provided functions, and drives the runtime:
 *
 *   static Runtime rt;
 *   void setup() {
 *       rt.setIdentity("patroclus01");
 *       rt.addMeter("grid_shore", "Shore Power", "grid").mapPhase(0, 0).mapPhase(1, 1);
 *       rt.begin();
 *   }
 *   void loop() { rt.loop(); }
 *
 * The build selects which app compiles (platformio.ini build_src_filter per env), so
 * one codebase flashes multiple physically-distinct boards.
 */
#ifndef PATROCLUS_RUNTIME_H
#define PATROCLUS_RUNTIME_H

#include <Arduino.h>
#include <WiFi.h>
#include "patroclus_config.h"

#if MQTT_USE_TLS
#include <WiFiClientSecure.h>
#endif
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <GxSession.h>
#include <GxClient.h>

#if ENABLE_HTTP_OTA
#include <WebServer.h>
#endif

#include "CanMeter.h"
#include "VirtualMeter.h"
#include "Coalescer.h"

namespace patroclus {

// Registration itself rides gxClient.connect(); WAIT polls the async DBus binding.
enum DeviceState {
    STATE_INIT,
    STATE_WIFI_CONNECT,
    STATE_MQTT_CONNECT,
    STATE_WAIT_REGISTRATION,
    STATE_RUNNING
};

class Runtime {
public:
    Runtime();

    // --- app-facing composition (call before begin) --------------------------
    void setIdentity(const char* clientId, const char* version = DEVICE_VERSION);
    Meter& addMeter(const char* serviceId, const char* name, const char* deviceType);

    // Turn the named own meter into a transfer-switched inlet: while any Venus genset
    // reports Running, mirror this meter's readings onto that genset's AC paths and zero
    // this meter's own grid service (so the generator's output is counted once, as
    // genset - not grid). Off-genset it publishes normally. hypnos owns the genset
    // device and zeroes its AC when the genset stops (the complement of our fill).
    void enableGensetHandoff(const char* inletMeterServiceId);

    // --- lifecycle -----------------------------------------------------------
    void begin();   // bring up CAN, WiFi, MQTT, OTA, LED; build the projector session
    void loop();    // pump everything (call from Arduino loop())

private:
    // state machine
    void changeState(DeviceState newState);
    void runStateMachine();

    // wifi
    void wifiSetup();
    bool wifiConnect();
    bool wifiIsConnected();
    bool resolveMqttServer();

    // mqtt / projector
    void mqttSetup();
    bool mqttConnect();
    void publishLog(const char* message);
    void publishLog(const String& message);

    // publishing
    void publishVirtualMeter(Meter& meter);
    void publishExternalMeter(Meter& meter);
    void publishAllMeters();
    void publishCapturedFrames();

    // portal id / registration readiness (external composite writes need the portal id
    // even on boards that register no own service; discovered from N/<portal>/system/0/Serial)
    const char* portalId() const;
    bool registrationReady() const;
    void learnPortalFromTopic(const char* topic);

    // raw W/<portal>/<service>/<inst>/<leaf> = {"value":val} (the flashmq dbus bridge)
    // Raw W/ writes; with a Coalescer, an unchanged value is skipped (see Coalescer.h).
    void writeW(const char* service, int instance, const char* leaf, float val,
                Coalescer* c = nullptr);
    void writeWNull(const char* service, int instance, const char* leaf,
                    Coalescer* c = nullptr);
    void resetCoalescers();                              // GX may have forgotten values
    void logPhaseFreshness();                            // CAN fresh/stale edge log

    // genset handoff (transfer-switched inlet meter -> running genset's AC paths)
    void handleGensetMessage(const char* topic, const uint8_t* payload, size_t length);
    // hypnos vebus Ac/ActiveIn/ActiveInput -> did the inverter detect the transfer to gen?
    void handleInverterTransferMessage(const char* topic, const uint8_t* payload, size_t length);
    void pumpGensetKeepalive();
    void writeGensetAc(const Meter& inlet, bool zero);   // fill (zero=false) or clear
    void zeroInletGrid(const Meter& inlet);              // W/-write 0 to the grid service
    Meter* gensetInletMeter();                           // the inlet meter, or null

    // commands
    void handleCommand(const char* cmd);
    void handleSerialInput();

    // led
    void ledSetup();
    void ledSolid();
    void ledOff();
    void ledBlink(unsigned long intervalMs);
    void ledDoubleBlink();
    void updateLedStatus();

    // http ota
    void httpOtaSetup();
#if ENABLE_HTTP_OTA
    void handleOtaIndex();
    void handleOtaUpdate();
    void handleOtaUpload();
    void handleOtaVersion();
#endif

    // projector callbacks (plain fn pointers + ctx = this)
    static void fillMeterInitCb(const char* tag, JsonObject init, void* ctx);
    static void onProjectMessageCb(const char* topic, const uint8_t* payload,
                                   size_t length, void* ctx);
    // PubSubClient callback is a bare fn pointer (no ctx) -> route via s_active.
    static void mqttCallbackCb(char* topic, byte* payload, unsigned int length);
    static Runtime* s_active;

    // --- identity / meters ---------------------------------------------------
    const char* clientId_ = CLIENT_ID_DEFAULT;
    const char* version_ = DEVICE_VERSION;
    Meter meters_[GX_MAX_SERVICES];
    gx::ServiceDef services_[GX_MAX_SERVICES];
    size_t meterCount_ = 0;
    bool hasOwnServices_ = false;       // any meter that registers its own GX service
    bool hasExternalTargets_ = false;   // any meter that raw-writes onto another service
    char discoveredPortal_[32] = {0};   // portal id learned from N/+/system/0/Serial

    // --- genset handoff ------------------------------------------------------
    bool gensetHandoffEnabled_ = false;
    const char* inletMeterId_ = nullptr;  // the own grid meter that is the switched inlet
    int gensetInstance_ = -1;             // genset device instance we're following
    bool gensetRunning_ = false;          // last seen StatusCode == GENSET_RUNNING_STATUSCODE
    bool gensetAcCapable_ = false;        // genset advertises writable Ac/ paths
    bool handoffActive_ = false;          // currently mirroring inlet -> genset (edge detect)
    unsigned long gensetRunningSince_ = 0; // millis() when StatusCode last went Running (0=not)
    int  inverterActiveInput_ = -1;       // last vebus Ac/ActiveIn/ActiveInput (-1=unknown)
    bool inverterOnGenset_ = false;       // inverterActiveInput_ == VEBUS_ACTIVEINPUT_GENSET
    bool transferNotice_ = false;         // one-shot "running but transfer unconfirmed" latch
    unsigned long lastKeepalive_ = 0;
    unsigned long keepaliveCount_ = 0;

    // --- networking / projector ----------------------------------------------
#if MQTT_USE_TLS
    WiFiClientSecure wifiClient_;
#else
    WiFiClient wifiClient_;
#endif
    PubSubClient mqttClient_;
    gx::GxSession* gxSession_ = nullptr;
    gx::GxClient* gxClient_ = nullptr;
    IPAddress mqttServerIP_;

#if ENABLE_HTTP_OTA
    WebServer httpServer_;
#endif

    CanMeter canMeter_;

    // --- topics --------------------------------------------------------------
    String topicCommand_;
    String topicLog_;
    String topicCapture_;

    // --- state ---------------------------------------------------------------
    DeviceState deviceState_ = STATE_INIT;
    bool otaInProgress_ = false;

    unsigned long lastPublishTime_ = 0;
    unsigned long stateEnteredTime_ = 0;
    unsigned long lastWiFiAttempt_ = 0;
    unsigned long lastMQTTAttempt_ = 0;
    unsigned long lastLedToggle_ = 0;
    unsigned long lastCapturePublish_ = 0;
    bool ledState_ = false;
    // Last-seen CAN freshness per physical phase (-1 = not yet sampled), for edge logs.
    int8_t phaseFresh_[3] = {-1, -1, -1};
    // Per-meter publish coalescing (indexed like meters_), plus the genset handoff target.
    Coalescer meterCoal_[GX_MAX_SERVICES];
    Coalescer gensetCoal_;
};

}  // namespace patroclus

#endif  // PATROCLUS_RUNTIME_H
