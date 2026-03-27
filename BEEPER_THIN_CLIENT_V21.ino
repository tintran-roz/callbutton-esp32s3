/*
 * ================================================================
 * ESP32-S3 BEEPER — THIN CLIENT v2.1 (PRODUCTION STABLE)
 * ================================================================
 * Fixes:
 *   1. DI8 = ON → AP mode (SSID: Rozitek, Pass: Rozitek@123)
 *   2. Button press gửi NGAY — không delay, không treo
 *      - FreeRTOS task riêng cho HTTP (chạy Core 0)
 *      - Main loop chỉ đọc button + LED (chạy Core 1)
 *      - Queue giao tiếp giữa 2 core
 *   3. HTTP timeout giảm xuống 3s, có retry
 *   4. Poll state chạy background, không ảnh hưởng button
 *   5. Watchdog tự restart nếu WiFi mất kết nối
 *
 * DI Pin mapping:
 *   DI1 = Nút gọi hàng (CALL button)
 *   DI8 = Switch chọn mode:
 *         OFF (HIGH) = STA mode (kết nối WiFi nhà máy)
 *         ON  (LOW)  = AP mode  (phát WiFi Rozitek để config)
 *
 * Arduino IDE: ESP32S3 Dev Module, USB CDC Enabled,
 *   Flash 16MB, PSRAM OPI, Partition Huge APP
 * ================================================================
 */

#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <Wire.h>
#include <Preferences.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>

// ==================== HARDWARE ====================
const int DI_PINS[8] = {4, 5, 6, 7, 8, 9, 10, 11};

#define I2C_SDA       42
#define I2C_SCL       41
#define TCA9554_ADDR  0x20
#define TCA9554_OUTPUT 0x01
#define TCA9554_CONFIG 0x03
#define BUZZER_PIN    46

#define DI_BUTTON     0    // DI1 = nút gọi
#define DI_AP_SWITCH  7    // DI8 = switch AP/STA mode
#define DO_LED        0    // DO1 = đèn trạng thái

// ==================== LED MODES ====================
enum LedMode {
  LED_OFF, LED_SOLID, LED_SLOW_BLINK, LED_FAST_BLINK, LED_ERROR_BLINK
};
const char* ledNames[] = {"OFF", "SOLID", "SLOW_BLINK", "FAST_BLINK", "ERROR_BLINK"};

// ==================== CONFIG ====================
struct Config {
  char wifi_ssid[64];
  char wifi_pass[64];
  bool use_static_ip;
  char static_ip[16];
  char gateway[16];
  char subnet[16];
  char dns[16];
  char station_id[32];
  char station_name[64];
  char mw_host[128];
  int  mw_port;
  int  poll_interval_ms;
  int  debounce_ms;
};

Config cfg;
Preferences prefs;

// ==================== STATE ====================
WebServer server(80);
uint8_t do_state = 0x00;
LedMode led_mode = LED_OFF;
unsigned long led_timer = 0;
bool led_on = false;
bool ap_mode = false;

// Button — handled in main loop (Core 1)
volatile bool btn_last = false;
volatile unsigned long last_press_time = 0;

// HTTP comm — handled in network task (Core 0)
QueueHandle_t pressQueue;      // Button press events → network task
QueueHandle_t stateQueue;      // State updates ← network task

struct PressEvent {
  char station_id[32];
  unsigned long timestamp;
};

struct StateUpdate {
  char state[16];
  char message[80];
};

// Stats
unsigned long boot_time = 0;
int press_count = 0;
int press_accepted = 0;
int press_rejected = 0;
int poll_ok = 0;
int poll_fail = 0;
bool mw_online = false;
String last_mw_state = "idle";
String last_mw_message = "";
unsigned long last_wifi_check = 0;

// ==================== TCA9554 ====================
void tca9554_init() {
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.beginTransmission(TCA9554_ADDR);
  Wire.write(TCA9554_CONFIG);
  Wire.write(0x00);
  Wire.endTransmission();
  tca9554_write(0x00);
}

void tca9554_write(uint8_t value) {
  Wire.beginTransmission(TCA9554_ADDR);
  Wire.write(TCA9554_OUTPUT);
  Wire.write(value);
  Wire.endTransmission();
  do_state = value;
}

void do_set(uint8_t ch, bool on) {
  if (ch >= 8) return;
  if (on) do_state |= (1 << ch);
  else    do_state &= ~(1 << ch);
  tca9554_write(do_state);
}

// ==================== BUZZER ====================
void beep(int count, int on_ms, int off_ms) {
  for (int i = 0; i < count; i++) {
    digitalWrite(BUZZER_PIN, HIGH); delay(on_ms);
    digitalWrite(BUZZER_PIN, LOW);
    if (i < count - 1) delay(off_ms);
  }
}

// ==================== LED ====================
void setLedMode(LedMode mode) {
  if (mode == led_mode) return;
  led_mode = mode;
  led_timer = millis();
  led_on = false;
}

void updateLed() {
  unsigned long now = millis();
  unsigned long elapsed = now - led_timer;
  switch (led_mode) {
    case LED_OFF:         do_set(DO_LED, false); break;
    case LED_SOLID:       do_set(DO_LED, true);  break;
    case LED_SLOW_BLINK:
      if (elapsed > 1000) { led_timer = now; led_on = !led_on; do_set(DO_LED, led_on); }
      break;
    case LED_FAST_BLINK:
      if (elapsed > 200) { led_timer = now; led_on = !led_on; do_set(DO_LED, led_on); }
      break;
    case LED_ERROR_BLINK:
      if (elapsed > 100) { led_timer = now; led_on = !led_on; do_set(DO_LED, led_on); }
      break;
  }
}

void applyState(const char* state) {
  if (strcmp(state, "idle") == 0)           setLedMode(LED_OFF);
  else if (strcmp(state, "created") == 0)   setLedMode(LED_SOLID);
  else if (strcmp(state, "executing") == 0) setLedMode(LED_SLOW_BLINK);
  else if (strcmp(state, "complete") == 0)  setLedMode(LED_FAST_BLINK);
  else if (strcmp(state, "error") == 0)     setLedMode(LED_ERROR_BLINK);
  else                                      setLedMode(LED_OFF);
}

// ==================== CONFIG ====================
void loadDefaults() {
  strcpy(cfg.wifi_ssid, "ESC-WELD-AMR");
  strcpy(cfg.wifi_pass, "AmrWeldEsc@2026");
  cfg.use_static_ip = true;
  strcpy(cfg.static_ip, "10.130.165.82");
  strcpy(cfg.gateway, "10.130.165.1");
  strcpy(cfg.subnet, "255.255.255.0");
  strcpy(cfg.dns, "10.128.13.21");
  strcpy(cfg.station_id, "T1");
  strcpy(cfg.station_name, "Tram T1");
  strcpy(cfg.mw_host, "192.168.3.2");
  cfg.mw_port = 8990;
  cfg.poll_interval_ms = 2000;
  cfg.debounce_ms = 300;
}

void saveConfig() {
  prefs.begin("beeper", false);
  prefs.putBytes("cfg", &cfg, sizeof(Config));
  prefs.end();
}

void loadConfig() {
  prefs.begin("beeper", true);
  size_t len = prefs.getBytes("cfg", &cfg, sizeof(Config));
  prefs.end();
  if (len != sizeof(Config)) { loadDefaults(); saveConfig(); }
}

// ==============================================================
// NETWORK TASK — Runs on Core 0 (separate from button handling)
// ==============================================================
void networkTask(void *pvParameters) {
  Serial.println("[NET] Network task started on Core 0");

  // Wait for WiFi (in STA mode)
  if (!ap_mode) {
    while (WiFi.status() != WL_CONNECTED) {
      vTaskDelay(500 / portTICK_PERIOD_MS);
    }
  }

  unsigned long lastPoll = 0;
  PressEvent evt;
  HTTPClient http;

  for (;;) {
    // ---- 1. HANDLE BUTTON PRESS EVENTS (from queue) ----
    if (xQueueReceive(pressQueue, &evt, 0) == pdTRUE) {
      Serial.printf("[NET] Sending press: %s\n", evt.station_id);

      String url = String("http://") + cfg.mw_host + ":" + String(cfg.mw_port) +
                   "/api/v1/beeper/press";
      String body = "{\"station_id\":\"" + String(evt.station_id) +
                    "\",\"station_name\":\"" + String(cfg.station_name) +
                    "\",\"timestamp\":" + String(evt.timestamp) + "}";

      http.begin(url);
      http.addHeader("Content-Type", "application/json");
      http.setConnectTimeout(2000);   // 2s connect timeout
      http.setTimeout(3000);          // 3s response timeout

      int code = http.POST(body);

      if (code == 200) {
        String resp = http.getString();
        mw_online = true;

        // Parse accepted
        bool accepted = resp.indexOf("\"accepted\":true") >= 0;

        // Parse state
        int si = resp.indexOf("\"state\":\"");
        if (si >= 0) {
          si += 9;
          int ei = resp.indexOf("\"", si);
          if (ei > si) {
            String newState = resp.substring(si, ei);
            last_mw_state = newState;
            applyState(newState.c_str());
          }
        }

        // Parse message
        int mi = resp.indexOf("\"message\":\"");
        if (mi >= 0) {
          mi += 11;
          int mei = resp.indexOf("\"", mi);
          if (mei > mi) last_mw_message = resp.substring(mi, mei);
        }

        if (accepted) {
          press_accepted++;
          beep(1, 50, 0);
          Serial.println("[NET] ACCEPTED");
        } else {
          press_rejected++;
          beep(2, 100, 100);
          Serial.printf("[NET] REJECTED: %s\n", last_mw_message.c_str());
        }
      } else {
        Serial.printf("[NET] HTTP error: %d\n", code);
        press_rejected++;
        mw_online = false;
        setLedMode(LED_ERROR_BLINK);
        beep(3, 80, 80);
      }
      http.end();
    }

    // ---- 2. POLL STATE (background, every N ms) ----
    unsigned long now = millis();
    if (!ap_mode && (now - lastPoll > (unsigned long)cfg.poll_interval_ms)) {
      lastPoll = now;

      String url = String("http://") + cfg.mw_host + ":" + String(cfg.mw_port) +
                   "/api/v1/beeper/" + String(cfg.station_id) + "/state";

      http.begin(url);
      http.setConnectTimeout(2000);
      http.setTimeout(3000);

      int code = http.GET();

      if (code == 200) {
        String resp = http.getString();
        poll_ok++;
        mw_online = true;

        int si = resp.indexOf("\"state\":\"");
        if (si >= 0) {
          si += 9;
          int ei = resp.indexOf("\"", si);
          if (ei > si) {
            String newState = resp.substring(si, ei);
            if (newState != last_mw_state) {
              Serial.printf("[POLL] %s -> %s\n", last_mw_state.c_str(), newState.c_str());
              last_mw_state = newState;
              applyState(newState.c_str());
              if (newState == "complete") beep(2, 50, 50);
            }
          }
        }
        int mi = resp.indexOf("\"message\":\"");
        if (mi >= 0) { mi += 11; int mei = resp.indexOf("\"", mi); if (mei > mi) last_mw_message = resp.substring(mi, mei); }
      } else {
        poll_fail++;
        if (mw_online) { mw_online = false; Serial.printf("[POLL] Failed: %d\n", code); }
      }
      http.end();
    }

    // ---- 3. WiFi WATCHDOG (STA mode only) ----
    if (!ap_mode && (now - last_wifi_check > 10000)) {
      last_wifi_check = now;
      if (WiFi.status() != WL_CONNECTED) {
        Serial.println("[WiFi] Disconnected — reconnecting...");
        WiFi.disconnect();
        WiFi.begin(cfg.wifi_ssid, cfg.wifi_pass);
        // Wait up to 15s
        int retry = 0;
        while (WiFi.status() != WL_CONNECTED && retry < 30) {
          vTaskDelay(500 / portTICK_PERIOD_MS);
          retry++;
        }
        if (WiFi.status() == WL_CONNECTED) {
          Serial.printf("[WiFi] Reconnected: %s\n", WiFi.localIP().toString().c_str());
        } else {
          Serial.println("[WiFi] Reconnect failed — will retry in 10s");
        }
      }
    }

    vTaskDelay(10 / portTICK_PERIOD_MS);  // Yield to other tasks
  }
}

// ==================== PUSH STATE HANDLER (from middleware) ====================
void handlePushState() {
  if (server.method() != HTTP_POST) { server.send(405, "text/plain", "POST only"); return; }
  String body = server.arg("plain");

  int si = body.indexOf("\"state\":\"");
  if (si >= 0) {
    si += 9; int ei = body.indexOf("\"", si);
    if (ei > si) {
      String newState = body.substring(si, ei);
      if (newState != last_mw_state) {
        Serial.printf("[PUSH] %s -> %s\n", last_mw_state.c_str(), newState.c_str());
        last_mw_state = newState;
        applyState(newState.c_str());
        if (newState == "complete") beep(2, 50, 50);
      }
    }
  }
  int mi = body.indexOf("\"message\":\"");
  if (mi >= 0) { mi += 11; int mei = body.indexOf("\"", mi); if (mei > mi) last_mw_message = body.substring(mi, mei); }

  server.send(200, "application/json", "{\"result\":\"ok\"}");
}

// ==================== WEB DASHBOARD ====================
String buildDashboard() {
  String html = R"rawliteral(
<!DOCTYPE html><html><head><meta charset='UTF-8'>
<meta name='viewport' content='width=device-width,initial-scale=1'>
<title>Beeper Station</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{font-family:system-ui,sans-serif;background:#0b0f19;color:#c8d6e5;min-height:100vh}
.hdr{padding:14px;text-align:center;border-bottom:2px solid #1e3a5f}
.hdr h1{font-size:1.2em;font-weight:800;color:#fff}
.hdr .sub{font-family:monospace;font-size:.7em;color:#576574;margin-top:2px}
.pills{display:flex;justify-content:center;gap:6px;margin-top:8px;flex-wrap:wrap}
.pill{padding:3px 8px;border-radius:10px;font-size:.68em;font-weight:600}
.pg{background:#0a2e1a;color:#27ae60;border:1px solid #27ae6040}
.pr{background:#2e0a0a;color:#e74c3c;border:1px solid #e74c3c40}
.pb{background:#0a1a2e;color:#2e86de;border:1px solid #2e86de40}
.py{background:#2e2a0a;color:#f39c12;border:1px solid #f39c1240}
.cnt{padding:12px;max-width:480px;margin:0 auto}
.nav{display:flex;justify-content:center;gap:8px;margin-bottom:12px}
.nav a{padding:5px 12px;border-radius:6px;text-decoration:none;font-size:.78em;font-weight:600;color:#576574;background:#141922;border:1px solid #1e2738}
.nav a.act{background:#1e3a5f;color:#2e86de;border-color:#2e86de}
.card{background:#141922;border:1px solid #1e2738;border-radius:10px;padding:14px;text-align:center;margin-bottom:10px}
.state-lbl{font-size:.7em;color:#576574;text-transform:uppercase;letter-spacing:2px}
.state-val{font-size:2em;font-weight:800;margin:4px 0;letter-spacing:2px}
.s-idle{color:#576574}.s-created{color:#f39c12}.s-executing{color:#2e86de;animation:pulse 1s infinite}
.s-complete{color:#27ae60;animation:pulse .4s infinite}.s-error{color:#e74c3c}
@keyframes pulse{0%,100%{opacity:1}50%{opacity:.3}}
.msg{font-size:.8em;color:#8395a7;margin-top:3px}
.cbtn{display:inline-block;padding:16px 44px;border-radius:12px;font-size:1.1em;font-weight:800;text-decoration:none;border:3px solid;letter-spacing:2px;cursor:pointer;margin:8px 0;transition:.2s}
.cbtn.ok{background:#27ae6015;color:#27ae60;border-color:#27ae60}
.cbtn.ok:hover{background:#27ae60;color:#0b0f19}
.cbtn.dis{background:#141922;color:#333;border-color:#1e2738;cursor:not-allowed;pointer-events:none}
.mode-badge{display:inline-block;padding:3px 10px;border-radius:6px;font-size:.7em;font-weight:700;margin:4px 0}
.mode-sta{background:#0a1a2e;color:#2e86de;border:1px solid #2e86de40}
.mode-ap{background:#2e2a0a;color:#f39c12;border:1px solid #f39c1240}
.stats{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;margin-bottom:10px}
.st{background:#0d1117;border:1px solid #1e2738;border-radius:6px;padding:6px;text-align:center}
.st .v{font-family:monospace;font-size:1.2em;font-weight:700}.st .l{font-size:.6em;color:#576574;text-transform:uppercase}
.vb{color:#2e86de}.vg{color:#27ae60}.vr{color:#e74c3c}
.debug{background:#0d1117;border:1px solid #1e2738;border-radius:6px;padding:8px;font-size:.65em;color:#576574;text-align:left;word-break:break-all;font-family:monospace}
.debug b{color:#8395a7}
</style></head><body>
)rawliteral";

  html += "<div class='hdr'><h1>" + String(cfg.station_name) + "</h1>";
  html += "<div class='sub'>" + String(cfg.station_id) + "</div>";

  // Mode badge
  if (ap_mode) {
    html += "<div class='mode-badge mode-ap'>AP MODE — Config WiFi</div>";
  } else {
    html += "<div class='mode-badge mode-sta'>STA MODE — " + WiFi.localIP().toString() + "</div>";
  }

  html += "<div class='pills'>";
  html += "<span class='pill " + String(mw_online ? "pg" : "pr") + "'>MW: " + String(mw_online ? "Online" : "Offline") + "</span>";
  if (!ap_mode) {
    html += "<span class='pill pb'>RSSI: " + String(WiFi.RSSI()) + "</span>";
  }
  html += "<span class='pill pb'>LED: " + String(ledNames[led_mode]) + "</span>";
  html += "</div></div>";

  html += "<div class='cnt'>";
  html += "<div class='nav'><a href='/' class='act'>Dashboard</a><a href='/config'>Config</a></div>";

  // State
  html += "<div class='card'>";
  html += "<div class='state-lbl'>Trạng thái</div>";
  html += "<div class='state-val s-" + last_mw_state + "'>" + last_mw_state + "</div>";
  if (last_mw_message.length() > 0) {
    html += "<div class='msg'>" + last_mw_message + "</div>";
  }

  // Call button
  bool canCall = !ap_mode && (last_mw_state == "idle" || last_mw_state == "complete" || last_mw_state == "error");
  html += "<a class='cbtn " + String(canCall ? "ok" : "dis") + "' href='" + String(canCall ? "/press" : "#") + "'>GỌI HÀNG</a>";
  html += "</div>";

  // Stats
  html += "<div class='stats'>";
  html += "<div class='st'><div class='v vb'>" + String(press_count) + "</div><div class='l'>Pressed</div></div>";
  html += "<div class='st'><div class='v vg'>" + String(press_accepted) + "</div><div class='l'>Accepted</div></div>";
  html += "<div class='st'><div class='v vr'>" + String(press_rejected) + "</div><div class='l'>Rejected</div></div>";
  html += "</div><div class='stats'>";
  html += "<div class='st'><div class='v vg'>" + String(poll_ok) + "</div><div class='l'>Poll OK</div></div>";
  html += "<div class='st'><div class='v vr'>" + String(poll_fail) + "</div><div class='l'>Poll Fail</div></div>";
  unsigned long up = (millis() - boot_time) / 1000;
  html += "<div class='st'><div class='v vb'>" + String(up / 3600) + "h" + String((up % 3600) / 60) + "m</div><div class='l'>Uptime</div></div>";
  html += "</div>";

  // Debug
  html += "<div class='debug'>";
  html += "<b>Mode:</b> " + String(ap_mode ? "AP (Rozitek)" : "STA") + "<br>";
  html += "<b>MW:</b> " + String(cfg.mw_host) + ":" + String(cfg.mw_port) + "<br>";
  html += "<b>WiFi:</b> " + String(cfg.wifi_ssid) + "<br>";
  html += "<b>DI8 (AP switch):</b> " + String(digitalRead(DI_PINS[DI_AP_SWITCH]) == LOW ? "ON (AP)" : "OFF (STA)") + "<br>";
  html += "<b>Free heap:</b> " + String(ESP.getFreeHeap()) + " bytes<br>";
  html += "</div></div>";

  html += "<script>setTimeout(function(){location.reload()},2500)</script></body></html>";
  return html;
}

// ==================== CONFIG PAGE ====================
String buildConfigPage() {
  String html = R"rawliteral(
<!DOCTYPE html><html><head><meta charset='UTF-8'>
<meta name='viewport' content='width=device-width,initial-scale=1'>
<title>Config</title><style>
*{box-sizing:border-box;margin:0;padding:0}
body{font-family:system-ui,sans-serif;background:#0b0f19;color:#c8d6e5;padding:12px}
h1{text-align:center;font-size:1.1em;color:#fff;margin-bottom:10px}
.nav{display:flex;justify-content:center;gap:8px;margin-bottom:12px}
.nav a{padding:5px 12px;border-radius:6px;text-decoration:none;font-size:.78em;font-weight:600;color:#576574;background:#141922;border:1px solid #1e2738}
.nav a.act{background:#1e3a5f;color:#2e86de;border-color:#2e86de}
.card{background:#141922;border:1px solid #1e2738;border-radius:8px;padding:12px;margin-bottom:10px;max-width:460px;margin-left:auto;margin-right:auto}
.card h2{font-size:.8em;color:#2e86de;margin-bottom:8px;text-transform:uppercase;letter-spacing:1px}
.r{display:flex;gap:6px;margin-bottom:6px;align-items:center}
.r label{width:100px;font-size:.75em;color:#576574;flex-shrink:0}
.r input{flex:1;padding:6px;border-radius:5px;border:1px solid #1e2738;background:#0d1117;color:#eee;font-size:.78em;font-family:monospace}
.r input[type='checkbox']{width:18px;flex:none}
.sbtn{display:block;width:100%;max-width:460px;margin:8px auto;padding:12px;border:none;border-radius:8px;background:#2e86de;color:#0b0f19;font-size:.95em;font-weight:700;cursor:pointer}
.warn{text-align:center;font-size:.65em;color:#576574;margin-top:4px}
</style></head><body>
<h1>Station Config</h1>
<div class='nav'><a href='/'>Dashboard</a><a href='/config' class='act'>Config</a></div>
)rawliteral";

  html += "<form method='POST' action='/save'>";

  html += "<div class='card'><h2>WiFi (STA Mode)</h2>";
  html += "<div class='r'><label>SSID</label><input name='ssid' value='" + String(cfg.wifi_ssid) + "'></div>";
  html += "<div class='r'><label>Password</label><input name='pass' type='password' value='" + String(cfg.wifi_pass) + "'></div>";
  html += "<div class='r'><label>Static IP</label><input type='checkbox' name='sip' " + String(cfg.use_static_ip ? "checked" : "") + "></div>";
  html += "<div class='r'><label>IP</label><input name='ip' value='" + String(cfg.static_ip) + "'></div>";
  html += "<div class='r'><label>Gateway</label><input name='gw' value='" + String(cfg.gateway) + "'></div>";
  html += "<div class='r'><label>Subnet</label><input name='sn' value='" + String(cfg.subnet) + "'></div>";
  html += "<div class='r'><label>DNS</label><input name='dns' value='" + String(cfg.dns) + "'></div>";
  html += "</div>";

  html += "<div class='card'><h2>Station</h2>";
  html += "<div class='r'><label>Station ID</label><input name='sid' value='" + String(cfg.station_id) + "'></div>";
  html += "<div class='r'><label>Name</label><input name='sname' value='" + String(cfg.station_name) + "'></div>";
  html += "</div>";

  html += "<div class='card'><h2>Middleware</h2>";
  html += "<div class='r'><label>Host</label><input name='mh' value='" + String(cfg.mw_host) + "'></div>";
  html += "<div class='r'><label>Port</label><input name='mp' value='" + String(cfg.mw_port) + "'></div>";
  html += "</div>";

  html += "<div class='card'><h2>Timing</h2>";
  html += "<div class='r'><label>Poll (ms)</label><input name='pi' value='" + String(cfg.poll_interval_ms) + "'></div>";
  html += "<div class='r'><label>Debounce (ms)</label><input name='db' value='" + String(cfg.debounce_ms) + "'></div>";
  html += "</div>";

  html += "<button type='submit' class='sbtn'>SAVE & RESTART</button>";
  html += "<div class='warn'>Thiết bị sẽ restart sau khi lưu. Gạt DI8 = OFF để vào STA mode.</div>";
  html += "</form></body></html>";
  return html;
}

// ==================== WEB HANDLERS ====================
void handleRoot()   { server.send(200, "text/html", buildDashboard()); }
void handleConfig() { server.send(200, "text/html", buildConfigPage()); }

void handlePress() {
  // Queue button press event for network task
  PressEvent evt;
  strncpy(evt.station_id, cfg.station_id, 31);
  evt.timestamp = millis();
  press_count++;

  if (xQueueSend(pressQueue, &evt, 0) == pdTRUE) {
    Serial.println("[WEB] Press queued");
    beep(1, 30, 0);  // Instant feedback
  } else {
    Serial.println("[WEB] Queue full!");
    beep(3, 50, 50);
  }
  server.sendHeader("Location", "/");
  server.send(303);
}

void handleSave() {
  if (server.hasArg("ssid"))  strncpy(cfg.wifi_ssid, server.arg("ssid").c_str(), 63);
  if (server.hasArg("pass"))  strncpy(cfg.wifi_pass, server.arg("pass").c_str(), 63);
  cfg.use_static_ip = server.hasArg("sip");
  if (server.hasArg("ip"))    strncpy(cfg.static_ip, server.arg("ip").c_str(), 15);
  if (server.hasArg("gw"))    strncpy(cfg.gateway, server.arg("gw").c_str(), 15);
  if (server.hasArg("sn"))    strncpy(cfg.subnet, server.arg("sn").c_str(), 15);
  if (server.hasArg("dns"))   strncpy(cfg.dns, server.arg("dns").c_str(), 15);
  if (server.hasArg("sid"))   strncpy(cfg.station_id, server.arg("sid").c_str(), 31);
  if (server.hasArg("sname")) strncpy(cfg.station_name, server.arg("sname").c_str(), 63);
  if (server.hasArg("mh"))    strncpy(cfg.mw_host, server.arg("mh").c_str(), 127);
  if (server.hasArg("mp"))    cfg.mw_port = server.arg("mp").toInt();
  if (server.hasArg("pi"))    cfg.poll_interval_ms = server.arg("pi").toInt();
  if (server.hasArg("db"))    cfg.debounce_ms = server.arg("db").toInt();
  saveConfig();
  server.send(200, "text/html",
    "<html><body style='background:#0b0f19;color:#27ae60;text-align:center;padding:50px;font-family:monospace'>"
    "<h1>Saved!</h1><p>Restarting...</p></body></html>");
  delay(2000);
  ESP.restart();
}

void handleAPIStatus() {
  String json = "{\"station_id\":\"" + String(cfg.station_id) +
                "\",\"state\":\"" + last_mw_state +
                "\",\"ip\":\"" + (ap_mode ? WiFi.softAPIP().toString() : WiFi.localIP().toString()) +
                "\",\"rssi\":" + String(ap_mode ? 0 : WiFi.RSSI()) +
                ",\"ap_mode\":" + String(ap_mode ? "true" : "false") +
                ",\"mw_online\":" + String(mw_online ? "true" : "false") +
                ",\"uptime\":" + String((millis() - boot_time) / 1000) +
                ",\"free_heap\":" + String(ESP.getFreeHeap()) +
                ",\"press_count\":" + String(press_count) +
                "}";
  server.send(200, "application/json", json);
}

// ==================== SETUP ====================
void setup() {
  Serial.begin(115200);
  delay(500);
  boot_time = millis();

  Serial.println("\n╔═════════════════════════════════════╗");
  Serial.println("║  BEEPER THIN CLIENT v2.1            ║");
  Serial.println("║  FreeRTOS Dual-Core — Non-Blocking  ║");
  Serial.println("╚═════════════════════════════════════╝");

  // Create FreeRTOS queues
  pressQueue = xQueueCreate(10, sizeof(PressEvent));  // Max 10 pending presses
  stateQueue = xQueueCreate(5, sizeof(StateUpdate));

  loadConfig();

  // Init hardware
  for (int i = 0; i < 8; i++) pinMode(DI_PINS[i], INPUT);
  tca9554_init();
  pinMode(BUZZER_PIN, OUTPUT);
  beep(1, 100, 0);

  Serial.printf("[CFG] Station: %s (%s)\n", cfg.station_name, cfg.station_id);
  Serial.printf("[CFG] MW: %s:%d\n", cfg.mw_host, cfg.mw_port);

  // ---- CHECK DI8 FOR AP/STA MODE ----
  delay(100);  // Let pins stabilize
  ap_mode = (digitalRead(DI_PINS[DI_AP_SWITCH]) == LOW);

  if (ap_mode) {
    // ======== AP MODE ========
    Serial.println("[MODE] DI8 = ON → AP MODE");
    Serial.println("[AP] SSID: Rozitek  Pass: Rozitek@123");

    WiFi.mode(WIFI_AP);
    IPAddress apIP(192, 168, 4, 1);
    IPAddress apGW(192, 168, 4, 1);
    IPAddress apSN(255, 255, 255, 0);
    WiFi.softAPConfig(apIP, apGW, apSN);
    WiFi.softAP("Rozitek", "Rozitek@123");

    Serial.printf("[AP] IP: %s\n", WiFi.softAPIP().toString().c_str());
    beep(3, 50, 50);  // 3 beeps = AP mode
    setLedMode(LED_FAST_BLINK);  // Fast blink = AP mode indicator

  } else {
    // ======== STA MODE ========
    Serial.println("[MODE] DI8 = OFF → STA MODE");
    Serial.printf("[WiFi] Connecting to: %s\n", cfg.wifi_ssid);

    WiFi.mode(WIFI_STA);

    if (cfg.use_static_ip) {
      IPAddress ip, gw, sn, dn;
      ip.fromString(cfg.static_ip);
      gw.fromString(cfg.gateway);
      sn.fromString(cfg.subnet);
      dn.fromString(cfg.dns);
      WiFi.config(ip, gw, sn, dn);
    }

    WiFi.begin(cfg.wifi_ssid, cfg.wifi_pass);

    int retry = 0;
    while (WiFi.status() != WL_CONNECTED && retry < 30) {
      delay(1000); Serial.print("."); retry++;
    }

    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("\n[WiFi] OK! %s (RSSI: %d)\n", WiFi.localIP().toString().c_str(), WiFi.RSSI());
      beep(2, 50, 50);  // 2 beeps = connected
      setLedMode(LED_OFF);
    } else {
      Serial.println("\n[WiFi] FAILED!");
      Serial.println("[WiFi] Gạt DI8 = ON để vào AP mode cấu hình lại WiFi");
      beep(5, 100, 100);  // 5 beeps = WiFi failed
      setLedMode(LED_ERROR_BLINK);
      // Don't restart — let user switch to AP mode
      delay(5000);
      // Recheck DI8
      if (digitalRead(DI_PINS[DI_AP_SWITCH]) == LOW) {
        ESP.restart();  // Will boot into AP mode
      }
      // Otherwise keep trying STA
      ESP.restart();
    }

    // ---- Start network task on Core 0 ----
    xTaskCreatePinnedToCore(
      networkTask,    // Function
      "NetworkTask",  // Name
      8192,           // Stack size (bytes)
      NULL,           // Parameters
      1,              // Priority
      NULL,           // Task handle
      0               // Core 0 (separate from Arduino loop on Core 1)
    );
    Serial.println("[RTOS] Network task started on Core 0");
  }

  // Web server (works in both AP and STA mode)
  server.on("/", handleRoot);
  server.on("/config", handleConfig);
  server.on("/save", HTTP_POST, handleSave);
  server.on("/press", handlePress);
  server.on("/api/status", handleAPIStatus);
  server.on("/api/push-state", HTTP_POST, handlePushState);
  server.begin();

  Serial.println("════════════════════════════════════════");
  Serial.printf("[Web] http://%s\n",
    ap_mode ? WiFi.softAPIP().toString().c_str() : WiFi.localIP().toString().c_str());
  Serial.println("════════════════════════════════════════\n");
}

// ==================== LOOP (Core 1 — button + LED only) ====================
void loop() {
  // Web server
  server.handleClient();

  // ---- BUTTON DETECTION (instant, no HTTP blocking) ----
  bool pressed = (digitalRead(DI_PINS[DI_BUTTON]) == LOW);
  unsigned long now = millis();

  if (pressed && !btn_last && (now - last_press_time > (unsigned long)cfg.debounce_ms)) {
    last_press_time = now;
    press_count++;

    Serial.println("\n[BTN] ===== PRESSED =====");

    if (ap_mode) {
      // In AP mode — just beep, no HTTP call
      beep(2, 100, 100);
      Serial.println("[BTN] AP mode — no HTTP call");
    } else {
      // Queue event for network task (Core 0) — NON-BLOCKING
      PressEvent evt;
      strncpy(evt.station_id, cfg.station_id, 31);
      evt.timestamp = now;

      if (xQueueSend(pressQueue, &evt, 0) == pdTRUE) {
        beep(1, 30, 0);  // Instant feedback beep
        Serial.println("[BTN] Queued → Core 0 network task");
      } else {
        beep(3, 50, 50);  // Error beep — queue full
        Serial.println("[BTN] ERROR: Queue full!");
      }
    }
  }
  btn_last = pressed;

  // ---- LED UPDATE ----
  updateLed();

  delay(5);  // Small yield
}
