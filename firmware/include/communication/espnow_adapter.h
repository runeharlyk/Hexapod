#pragma once

#include <esp_now.h>
#include <cstdint>

/*
 * Receives broadcast packets from the ESP-NOW handheld controller and
 * republishes them onto the EventBus for MotionService. It sends nothing but
 * the channel beacon (sendBeacon). Mapping:
 *   - sticks -> CommandMsg (axes / 1000)
 *   - left button  -> cycle motion mode (DEACTIVATED->IDLE->STAND->WALK->...)
 *   - right button -> toggle TRI/BI gait, EXCEPT in STAND where holding it and
 *                     sliding RY sets a latched body-height trim
 *   - both buttons -> emergency stop (DEACTIVATED)
 *
 * Channel: ESP-NOW only hears traffic on the radio's current channel, and the
 * controller broadcasts on a fixed channel (ESPNOW_WIFI_CHANNEL). One radio
 * serves STA, AP and ESP-NOW, so joining a router on any other channel silently
 * stops reception: there is no way to listen on two channels at once. Run the
 * robot AP-only, or put the router on ESPNOW_WIFI_CHANNEL.
 */
class EspNowAdapter {
  public:
    void begin();

  private:
    // Pins the radio when it is ours to pin, warns when the STA holds it elsewhere.
    static void applyChannel();
    // Periodic broadcast of the current channel, so the controller can find us after a WiFi join.
    static void sendBeacon(void* arg);
    static void onRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len);
};
