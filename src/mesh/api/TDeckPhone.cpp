#include "api/TDeckPhone.h"
#ifdef TDECK_PHONE_MODE
#include "MeshService.h"
#include "NodeDB.h"
#include "api/WiFiServerAPI.h"
#include "main.h"
#include <Preferences.h>
#include <WiFi.h>
#include <atomic>
#include <mbedtls/sha256.h>

namespace
{
// Only the cooperative radio thread changes server lifetime. The LVGL task posts requests.
std::atomic<int> request{-1}, status{0};
std::atomic<uint32_t> address{0};
std::atomic<bool> ready{false}, displayReady{false};
bool listening = false;
uint32_t listenIP = 0;
using Packet = meshtastic_MeshPacket;

// Queues own complete packet values, never pointers into the radio pool.
template <size_t N> class Mailbox
{
    StaticQueue_t meta{};
    QueueHandle_t q = nullptr;
  public:
    bool init() {
        if (!q) {
            auto storage = static_cast<uint8_t *>(ps_calloc(N, sizeof(Packet)));
            if (storage)
                q = xQueueCreateStatic(N, sizeof(Packet), storage, &meta);
        }
        return q;
    }
    bool push(const Packet &p) { return q && xQueueSend(q, &p, 0) == pdTRUE; }
    bool pop(Packet &p) { return q && xQueueReceive(q, &p, 0) == pdTRUE; }
    void remember(const Packet &p) {
        if (!push(p)) {
            LOG_WARN("T-Deck replay full, evicting oldest text");
            Packet oldest;
            if (pop(oldest))
                push(p);
        }
    }
};
Mailbox<64> forPhone;
Mailbox<64> forDisplay;

bool text(const Packet &p)
{
    return p.which_payload_variant == meshtastic_MeshPacket_decoded_tag &&
           p.decoded.portnum == meshtastic_PortNum_TEXT_MESSAGE_APP && p.decoded.payload.size &&
           p.decoded.payload.size <= 232;
}

// Bind opt-in to the configured Wi-Fi profile, never store its credentials a second time.
bool preference(int action)
{
    Preferences prefs;
    if (!prefs.begin("tdeck-phone", false))
        return false;
    unsigned char digest[32]{}, saved[32]{};
    const auto &net = config.network;
    mbedtls_sha256_context ctx;
    mbedtls_sha256_init(&ctx);
    mbedtls_sha256_starts_ret(&ctx, 0);
    mbedtls_sha256_update_ret(&ctx, (const unsigned char *)net.wifi_ssid, strlen(net.wifi_ssid) + 1);
    mbedtls_sha256_update_ret(&ctx, (const unsigned char *)net.wifi_psk, strlen(net.wifi_psk));
    mbedtls_sha256_finish_ret(&ctx, digest);
    mbedtls_sha256_free(&ctx);
    bool ok;
    if (action < 0)
        ok = prefs.isKey("network") && prefs.getBytes("network", saved, sizeof saved) == sizeof saved &&
             !memcmp(saved, digest, sizeof digest);
    else if (action)
        ok = prefs.putBytes("network", digest, sizeof digest) == sizeof digest;
    else
        ok = !prefs.isKey("network") || prefs.remove("network");
    prefs.end();
    return ok;
}
}

extern "C" void tdeckSetPhone(bool enable) { request.store(enable ? 1 : 0); }
extern "C" int tdeckPhoneStatus(char *ip, size_t capacity)
{
    if (ip && capacity)
        snprintf(ip, capacity, "%s", IPAddress(address.load()).toString().c_str());
    return status.load();
}
extern "C" bool tdeckReadChat(Packet *p)
{
    ready.store(true);
    return displayReady.load() && forDisplay.pop(*p);
}

bool TDeckPhone::poll()
{
    static bool enabled = false, initialized = false;
    static uint32_t waitingSince = 0;
    if (!ready.load())
        return false;
    if (!initialized) {
        enabled = preference(-1);
        initialized = true;
        waitingSince = millis();
    }
    const int action = request.exchange(-1);
    if (action >= 0) {
        enabled = action && config.network.wifi_enabled && config.network.wifi_ssid[0] &&
                  config.network.wifi_psk[0] && !config.bluetooth.enabled;
        const bool saved = preference(enabled ? 1 : 0);
        if (!saved || enabled != bool(action)) {
            enabled = false;
            status = 4;
            LOG_WARN("T-Deck PHONE unavailable or preference write failed");
        } else {
            status = enabled ? 1 : 0;
        }
        waitingSince = millis();
    }
    if (!enabled && !listening)
        return false;
    const uint32_t ip = WiFi.status() == WL_CONNECTED ? uint32_t(WiFi.localIP()) : 0;
    if (listening && (!enabled || ip != listenIP || !config.network.wifi_enabled || config.bluetooth.enabled)) {
        deInitApiServer();
        listening = false;
        address = 0;
        waitingSince = millis();
        if (service->api_state == service->STATE_DISCONNECTED)
            service->api_state = service->STATE_PACKET;
        LOG_INFO("T-Deck PHONE stopped");
    }
    if (!enabled)
        return false;
    if (!ip || !config.network.wifi_enabled || config.bluetooth.enabled) {
        status = 1;
        if (millis() - waitingSince >= 45000U) {
            enabled = false; // allow local use, keep opt-in for the next boot
            status = 0;
        }
        return false;
    }
    if (!listening) {
        // Drain any last packets already addressed to the local UI before handing off.
        if (!service->isToPhoneQueueEmpty())
            return false;
        if (!preference(-1) || WiFi.SSID() != config.network.wifi_ssid || !config.network.wifi_psk[0] ||
            !forPhone.init() || !forDisplay.init()) {
            status = 4;
            enabled = false;
            return false;
        }
        displayReady = true;
        initApiServer();
        listenIP = ip;
        address = ip;
        listening = true;
        LOG_INFO("T-Deck PHONE ready");
    }
    status = service->api_state == service->STATE_WIFI ? 3 : 2;
    return true;
}

bool TDeckPhone::incoming(const Packet &p)
{
    if (!text(p) || !p.from || p.from == nodeDB->getNodeNum() ||
        (p.to != UINT32_MAX && p.to != nodeDB->getNodeNum()))
        return false;
    if (!listening || !forPhone.init())
        return false;
    if (!forDisplay.push(p)) {
        LOG_WARN("T-Deck chat mirror busy");
        return false;
    }
    forPhone.remember(p);
    return true;
}

void TDeckPhone::rememberLocal(const Packet &p)
{
    if (text(p) && p.from && p.from != nodeDB->getNodeNum() &&
        (p.to == UINT32_MAX || p.to == nodeDB->getNodeNum()) && forPhone.init())
        forPhone.remember(p);
}

bool TDeckPhone::ownsAPI() { return listening; }

void TDeckPhone::outgoing(const Packet &p, bool fromPhone)
{
    if (!text(p))
        return;
    Packet copy = p;
    copy.from = nodeDB->getNodeNum();
    if (fromPhone) {
        if (!forDisplay.push(copy))
            LOG_WARN("T-Deck outgoing chat mirror busy");
    } else if (forPhone.init()) {
        forPhone.remember(copy);
    }
}

bool TDeckPhone::next(Packet &p) { return listening && forPhone.pop(p); }
#endif
