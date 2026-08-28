#include "wifi_link.h"

#include <WiFi.h>
#include <cyw43.h>  // raw link status — see the diagnostic in update()

namespace wifi_link {
namespace {

State     g_state      = WL_IDLE;
uint8_t   g_index      = 0;
uint32_t  g_attemptMs  = 0;
uint32_t  g_backoffMs  = 0;
uint32_t  g_lastCheck  = 0;
bool      g_evConnect  = false;
bool      g_evDrop     = false;
uint8_t   g_strikes    = 0;  // consecutive bad health samples
uint8_t   g_joinConfirm = 0; // consecutive GOOD samples before promoting to online
uint8_t   g_lastGood   = 0;  // entry we were last genuinely associated with
bool      g_probing    = false;  // this attempt is a preference probe for entry 0
bool      g_busy       = false;  // an RMP client is connected — do not probe
uint32_t  g_blips      = 0;  // transient bad samples that did NOT become a drop
uint32_t  g_drops      = 0;  // confirmed link losses since boot
uint32_t  g_upSinceMs  = 0;  // when the current association began

IPAddress fromOctets(const uint8_t o[4]) {
  return IPAddress(o[0], o[1], o[2], o[3]);
}

// Ground truth from the radio, not from the TCP/IP stack's opinion of itself.
//
// WiFi.status() is not sufficient on its own: with a static IP, WiFi.config()
// brings the lwIP netif up immediately and status() reports WL_CONNECTED before
// any association has been attempted, so the firmware can announce itself
// online against an AP that is switched off.
//
// RSSI is the signal that tracks reality: -37..-43 associated, 0 while a join
// is in flight, -255 once it has failed. It measures received energy from that
// BSS, which the IP stack cannot manufacture.
//
// Power save must stay off for this to hold; see beginAttempt(). With it on,
// the radio parks between beacons and RSSI reads 0 on a healthy link.
bool radioHealthy() {
  if (WiFi.status() != WL_CONNECTED) return false;
  if (cyw43_wifi_link_status(&cyw43_state, 0) < CYW43_LINK_JOIN) return false;

  // 0 = "nothing received yet", -255 = the driver's failure sentinel. A real
  // association reads -20..-90; the bound is loose because the point is to
  // exclude the two sentinels, not to judge signal quality.
  const int32_t rssi = WiFi.RSSI();
  return rssi < 0 && rssi > -100;
}

// Start one association attempt against WIFI_NETWORKS[g_index].
void beginAttempt(uint32_t nowMs) {
  const cfg::WifiNetwork& net = cfg::WIFI_NETWORKS[g_index];

  // Tear down anything in flight. Without this a failed attempt can leave the
  // supplicant half-associated and the next begin() is ignored.
  WiFi.disconnect();

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(cfg::HOSTNAME);

  // Disable CYW43 power save. With it on, the radio parks between beacons,
  // WiFi.status() reports not-connected and WiFi.RSSI() reads 0, so the
  // firmware tears down a healthy association and flaps. It also delays
  // inbound packets until the next wake, and this link carries a 20 Hz control
  // stream with a 250 ms watchdog.
  WiFi.noLowPowerMode();

  if (net.useStaticIp) {
    // MUST come before begin(), or the address is ignored and a DHCP lease is
    // taken instead. DNS points at the Pi; nothing on the Pico resolves names,
    // but a netif with no resolver is a loose end.
    const IPAddress ip   = fromOctets(cfg::PICO_IP);
    const IPAddress gw   = fromOctets(cfg::PI_GATEWAY);
    const IPAddress mask = fromOctets(cfg::NET_MASK);

    // ARGUMENT ORDER -- this core is
    //     config(local_ip, dns_server, gateway, subnet)
    // which is NOT the ESP8266 order (ip, gateway, subnet, dns). Getting it
    // wrong sets gateway=255.255.255.0 and netmask=192.168.42.1 while
    // localIP() still reads back correctly.
    WiFi.config(ip, gw, gw, mask);
  } else {
    // Fallback entries take DHCP. Clearing a previously-set static address needs
    // an explicit all-zero config, or it persists into this attempt.
    WiFi.config(IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0),
                IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0));
  }

  WiFi.begin(net.ssid, net.psk);

  g_state     = WL_ASSOCIATING;
  g_attemptMs = nowMs;

  Serial.print(F("[wifi] trying ["));
  Serial.print(g_index + 1);
  Serial.print(F("/"));
  Serial.print(cfg::WIFI_NETWORK_COUNT);
  Serial.print(F("] \""));
  Serial.print(net.ssid);
  Serial.println(net.useStaticIp ? F("\" (static)") : F("\" (dhcp)"));
}

void advance(uint32_t nowMs) {
  g_index++;
  if (g_index >= cfg::WIFI_NETWORK_COUNT) {
    g_index     = 0;
    g_state     = WL_BACKOFF;
    g_backoffMs = nowMs;
    Serial.println(F("[wifi] whole list failed — pausing before another sweep"));
    return;
  }
  beginAttempt(nowMs);
}

}  // namespace

void begin() {
  g_state = WL_IDLE;
  g_index = 0;
}

void update(uint32_t nowMs) {
  switch (g_state) {
    case WL_IDLE:
      beginAttempt(nowMs);
      break;

    case WL_ASSOCIATING: {
      // Sampled on the same cadence as the online health check, and promoted
      // only after WIFI_JOIN_CONFIRM consecutive good samples. Requiring the
      // good state to persist for 1.5 s is a weaker assumption than trusting
      // any single signal: every false promotion showed as bad within ~500 ms.
      if (nowMs - g_lastCheck < cfg::WIFI_CHECK_MS) break;
      g_lastCheck = nowMs;

      if (!radioHealthy()) {
        g_joinConfirm = 0;
      } else if (++g_joinConfirm < cfg::WIFI_JOIN_CONFIRM) {
        Serial.print(F("[wifi] join looks good, confirming "));
        Serial.print(g_joinConfirm);
        Serial.print('/');
        Serial.println(cfg::WIFI_JOIN_CONFIRM);
      }

      if (g_joinConfirm >= cfg::WIFI_JOIN_CONFIRM) {
        g_joinConfirm = 0;
        g_probing   = false;
        g_lastGood  = g_index;
        g_state     = WL_ONLINE;
        g_evConnect = true;
        g_lastCheck = nowMs;
        g_strikes   = 0;
        g_upSinceMs = nowMs;
        Serial.print(F("[wifi] online as "));
        Serial.print(WiFi.localIP());
        Serial.print(F(" on \""));
        Serial.print(cfg::WIFI_NETWORKS[g_index].ssid);
        // Print the raw link value on the way up as well as down, so a healthy
        // association has a known reading to compare against.
        Serial.print(F("\" link="));
        Serial.print(cyw43_wifi_link_status(&cyw43_state, 0));
        Serial.print(F(" rssi="));
        Serial.println(WiFi.RSSI());
        if (!cfg::WIFI_NETWORKS[g_index].useStaticIp) {
          Serial.println(F("[wifi] NOTE: fallback network — this is a DHCP address,"));
          Serial.println(F("[wifi] so the Pi's PICO_HOST constant will not find us."));
        }
      } else if (nowMs - g_attemptMs >= cfg::WIFI_ATTEMPT_TIMEOUT_MS) {
        Serial.println(F("[wifi] attempt timed out"));
        g_joinConfirm = 0;
        if (g_probing) {
          // A failed probe goes straight back to the network that was working
          // rather than walking the rest of the list, which would cost a 12 s
          // timeout per absent entry every recheck period.
          g_probing = false;
          g_index   = g_lastGood;
          Serial.println(F("[wifi] probe failed — returning to the fallback"));
          beginAttempt(nowMs);
        } else {
          advance(nowMs);
        }
      }
      break;
    }

    case WL_ONLINE:
      // Poll rather than trust a callback: a silently dropped association is the
      // failure this design defends against, and it is cheap to check.
      //
      // One bad sample is not a drop -- arduino-pico 6.0.0 reports a transient
      // non-WL_CONNECTED status on a healthy link. Require WIFI_LOSS_STRIKES
      // consecutive bad samples, corroborated by radioHealthy(), so two
      // independent signals must agree before a working association is torn
      // down.
      // Preference probe. Entry 0 is the Pi's AP and the only network where the
      // Pi can find us at the static address; every other entry is somewhere to
      // survive, not somewhere to live. Without this the Pico takes a fallback
      // during a Pi reboot -- indistinguishable from a missing AP -- and never
      // comes back.
      //
      // Gated on !g_busy: with a client connected we are being driven, and the
      // link we have beats the link we would prefer.
      if (g_index != 0 && !g_busy &&
          nowMs - g_upSinceMs >= cfg::WIFI_PREFER_RECHECK_MS) {
        Serial.print(F("[wifi] probing for \""));
        Serial.print(cfg::WIFI_NETWORKS[0].ssid);
        Serial.println(F("\" (idle, no client)"));
        g_evDrop  = true;   // a real outage — the sketch must stop listening
        g_probing = true;
        g_index   = 0;
        beginAttempt(nowMs);
        break;
      }

      if (nowMs - g_lastCheck >= cfg::WIFI_CHECK_MS) {
        g_lastCheck = nowMs;

        const int       st   = WiFi.status();
        const IPAddress addr = WiFi.localIP();
        const bool healthy   = radioHealthy();

        // radioHealthy() is the same test used to promote, so "healthy enough to
        // join" and "healthy enough to stay" cannot drift apart.

        // Report which signal says we are down, with the raw value. wl_status_t:
        // 0=IDLE 1=NO_SSID 2=SCAN_COMPLETED 3=CONNECTED 4=CONNECT_FAILED
        // 5=CONNECTION_LOST 6=DISCONNECTED 255=NO_SHIELD.
        if (!healthy) {
          // WiFi.status() collapses three distinct CYW43 states into
          // WL_CONNECT_FAILED(4). The raw value separates them:
          //   0 DOWN  1 JOIN  2 NOIP  3 UP
          //  -1 FAIL (generic)  -2 NONET (SSID not found)  -3 BADAUTH
          // BADAUTH is a PSK or cipher mismatch; NONET means the AP was not
          // seen at all on the scanned channels.
          Serial.print(F("[wifi] health bad: link="));
          Serial.print(cyw43_wifi_link_status(&cyw43_state, 0));
          Serial.print(F(" status="));
          Serial.print(st);
          Serial.print(F(" ip="));
          Serial.print(addr);
          Serial.print(F(" rssi="));
          Serial.print(WiFi.RSSI());
          Serial.print(F(" strike="));
          Serial.println(g_strikes + 1);
        }

        if (healthy) {
          if (g_strikes > 0) {
            g_blips++;  // it recovered on its own — exactly what we're filtering
            g_strikes = 0;
          }
        } else if (++g_strikes >= cfg::WIFI_LOSS_STRIKES) {
          g_evDrop  = true;
          g_strikes = 0;
          g_drops++;
          Serial.print(F("[wifi] link lost (confirmed over "));
          Serial.print(cfg::WIFI_LOSS_STRIKES * cfg::WIFI_CHECK_MS);
          Serial.println(F(" ms)"));
          // Retry the SAME entry first -- a momentary drop on the Pi's AP must not
          // demote us onto a fallback network the Pi is not listening on.
          beginAttempt(nowMs);
        }
      }
      break;

    case WL_BACKOFF:
      if (nowMs - g_backoffMs >= cfg::WIFI_CYCLE_PAUSE_MS) {
        beginAttempt(nowMs);
      }
      break;
  }
}

bool     online() { return g_state == WL_ONLINE; }
void     setBusy(bool busy) { g_busy = busy; }
bool     onPreferredNetwork() { return g_index == 0; }
uint32_t blips()  { return g_blips; }
uint32_t drops()  { return g_drops; }

uint32_t uptimeMs(uint32_t nowMs) {
  return (g_state == WL_ONLINE) ? (nowMs - g_upSinceMs) : 0;
}
State state()        { return g_state; }
uint8_t networkIndex() { return g_index; }

const char* networkSsid() { return cfg::WIFI_NETWORKS[g_index].ssid; }
bool        onStaticIp()  { return cfg::WIFI_NETWORKS[g_index].useStaticIp; }

IPAddress ip() { return WiFi.localIP(); }

bool takeJustConnected() {
  const bool v = g_evConnect;
  g_evConnect = false;
  return v;
}

bool takeJustDisconnected() {
  const bool v = g_evDrop;
  g_evDrop = false;
  return v;
}

}  // namespace wifi_link
