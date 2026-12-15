#pragma once
#include "TDeckUbx.h"
#include <atomic>

// GPS::runOnce owns the UART and parser. LVGL only reads a protected snapshot
// and renews a short lease. A stopped UI cannot hold the GPS awake.
namespace {
TDeckUbx monitor;
TDeckGpsData snapshot{TDeckGpsData::Absent};
portMUX_TYPE gpsMux = portMUX_INITIALIZER_UNLOCKED;
std::atomic<uint32_t> requestedAt{0};
uint32_t lastPoll = 0;
bool wasLive = false;

void publishMonitor(TDeckGpsData::State state)
{
    monitor.data.state = state;
    portENTER_CRITICAL(&gpsMux);
    snapshot = monitor.data;
    portEXIT_CRITICAL(&gpsMux);
}

bool monitorRequested(uint32_t now)
{
    uint32_t at = requestedAt.load();
    return at && now - at < 3500 && !config.position.fixed_position &&
           config.position.gps_mode == meshtastic_Config_PositionConfig_GpsMode_ENABLED;
}
} // namespace

extern "C" void tdeckGpsRead(TDeckGpsData *out, uint32_t now)
{
    requestedAt.store(now);
    portENTER_CRITICAL(&gpsMux);
    *out = snapshot;
    portEXIT_CRITICAL(&gpsMux);
}

extern "C" void tdeckGpsClose() { requestedAt.store(0); }
