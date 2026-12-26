#include "tourbox_wifi_config.h"
#include "diag/Ch340Diagnostics.h"

#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>
#include <stdlib.h>

namespace navio {

namespace {
constexpr char kApSsid[] = "Navio-Config";
constexpr char kApPassword[] = "NavioLED2026";  // WPA2-PSK, at least 8 characters.
constexpr char kPrefsNamespace[] = "tb_led";
constexpr char kPage[] PROGMEM = R"HTML(
<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Navio 灯光设置</title>
<style>
body{font:16px system-ui,sans-serif;max-width:560px;margin:32px auto;padding:0 18px;background:#10151d;color:#edf2f7}
main{background:#1c2633;padding:22px;border-radius:16px}h2{margin-top:0}label{display:block;margin:20px 0 8px}
input,select,button{font:inherit}input[type=color],select{width:100%;height:46px;background:#111a24;color:#fff;border:1px solid #536273;border-radius:8px;padding:6px}
button{margin-top:24px;width:100%;padding:13px;border:0;border-radius:9px;background:#3b82f6;color:white;font-weight:700}
small{color:#aab8c8}#status{margin-top:14px;color:#8ee0ad}
</style><main><h2>Navio 灯光设置</h2><small>设置会保存到设备，重启后生效。</small>
<label for="color">主色</label><input id="color" type="color" value="#ffffff">
<label for="mode">灯效模式</label><select id="mode">
<option value="0">关闭</option><option value="1">按键响应</option><option value="2">按键响应（随机色）</option>
<option value="3">常亮跟随主色</option><option value="4">呼吸</option><option value="5">随机色呼吸</option>
<option value="6">整体渐变</option><option value="7">彩虹流动</option><option value="8">追逐</option><option value="9">彩虹追逐</option>
</select><button id="save">保存并应用</button><div id="status"></div></main>
<script>
const $=id=>document.getElementById(id);
async function load(){try{const r=await fetch('/api/state');const s=await r.json();$('color').value=s.color;$('mode').value=s.mode}catch(e){$('status').textContent='读取设置失败'}}
$('save').onclick=async()=>{const r=await fetch('/api/led',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:'color='+encodeURIComponent($('color').value)+'&mode='+$('mode').value});const j=await r.json();$('status').textContent=j.ok?'已保存并应用':'保存失败'};
load();
</script></html>
)HTML";
WebServer g_server(80);

void colorToHex(const uint8_t rgb[3], char out[8]) {
  snprintf(out, 8, "#%02X%02X%02X", rgb[0], rgb[1], rgb[2]);
}
}  // namespace

TourBoxWifiConfig g_tourboxWifiConfig;

void TourBoxWifiConfig::begin() {
  Preferences prefs;
  if (prefs.begin(kPrefsNamespace, true)) {
    accent_[0] = prefs.getUChar("r", accent_[0]);
    accent_[1] = prefs.getUChar("g", accent_[1]);
    accent_[2] = prefs.getUChar("b", accent_[2]);
    uint8_t storedMode = prefs.getUChar("mode", rgbMode_);
    if (storedMode <= 9) rgbMode_ = storedMode;
    prefs.end();
  }

  leds_.begin();
  leds_.showPreset(accent_, rgbMode_);

  WiFi.mode(WIFI_AP);
  ready_ = WiFi.softAP(kApSsid, kApPassword, 1, false, 2);
  if (!ready_) {
    ch340Log(Ch340LogLevel::Error, "WIFI", "configuration AP start failed");
    return;
  }
  ch340Log(Ch340LogLevel::Info, "WIFI", "configuration AP ready; SSID=%s IP=%s",
           kApSsid, WiFi.softAPIP().toString().c_str());

  g_server.on("/", HTTP_GET, [this]() { handleRoot_(); });
  g_server.on("/api/state", HTTP_GET, [this]() { handleState_(); });
  g_server.on("/api/led", HTTP_POST, [this]() { handleUpdate_(); });
  g_server.onNotFound([]() { g_server.send(404, "text/plain; charset=utf-8", "Not found"); });
  // Arduino-ESP32 3.3.12 WebServer has no setTimeout() API; request waits are bounded by its built-in WEBSERVER_MAX_LINE_WAIT / WEBSERVER_MAX_HEADER_WAIT limits.
  g_server.begin();
  ch340Log(Ch340LogLevel::Info, "WIFI", "HTTP LED configuration server ready on port 80");
}

void TourBoxWifiConfig::poll() {
  if (ready_) g_server.handleClient();
  leds_.tick();
}

void TourBoxWifiConfig::setKeyPressed(uint8_t key, bool pressed) {
  leds_.setKeyPressed(key, pressed);
}

void TourBoxWifiConfig::handleRoot_() {
  g_server.send_P(200, "text/html; charset=utf-8", kPage);
}

void TourBoxWifiConfig::handleState_() {
  char color[8];
  colorToHex(accent_, color);
  char json[64];
  snprintf(json, sizeof(json), "{\"color\":\"%s\",\"mode\":%u}", color, rgbMode_);
  g_server.send(200, "application/json", json);
}

void TourBoxWifiConfig::handleUpdate_() {
  if (!g_server.hasArg("color") || !g_server.hasArg("mode")) {
    g_server.send(400, "application/json", "{\"ok\":false}");
    return;
  }
  String color = g_server.arg("color");
  String mode = g_server.arg("mode");
  if (color.length() != 7 || color[0] != '#') {
    g_server.send(400, "application/json", "{\"ok\":false}");
    return;
  }
  for (size_t i = 1; i < color.length(); ++i) {
    const char ch = color[i];
    const bool hex = (ch >= '0' && ch <= '9') ||
                     (ch >= 'a' && ch <= 'f') ||
                     (ch >= 'A' && ch <= 'F');
    if (!hex) {
      g_server.send(400, "application/json", "{\"ok\":false}");
      return;
    }
  }
  if (mode.length() == 0) {
    g_server.send(400, "application/json", "{\"ok\":false}");
    return;
  }
  for (size_t i = 0; i < mode.length(); ++i) {
    if (mode[i] < '0' || mode[i] > '9') {
      g_server.send(400, "application/json", "{\"ok\":false}");
      return;
    }
  }
  char* end = nullptr;
  unsigned long rgb = strtoul(color.c_str() + 1, &end, 16);
  if (!end || *end != '\0') {
    g_server.send(400, "application/json", "{\"ok\":false}");
    return;
  }
  long parsedMode = mode.toInt();
  if (parsedMode < 0 || parsedMode > 9) {
    g_server.send(400, "application/json", "{\"ok\":false}");
    return;
  }

  accent_[0] = static_cast<uint8_t>((rgb >> 16) & 0xFF);
  accent_[1] = static_cast<uint8_t>((rgb >> 8) & 0xFF);
  accent_[2] = static_cast<uint8_t>(rgb & 0xFF);
  rgbMode_ = static_cast<uint8_t>(parsedMode);
  leds_.showPreset(accent_, rgbMode_);

  Preferences prefs;
  bool saved = prefs.begin(kPrefsNamespace, false);
  if (saved) {
    saved = prefs.putUChar("r", accent_[0]) == 1 &&
            prefs.putUChar("g", accent_[1]) == 1 &&
            prefs.putUChar("b", accent_[2]) == 1 &&
            prefs.putUChar("mode", rgbMode_) == 1;
    prefs.end();
  }
  g_server.send(saved ? 200 : 500, "application/json", saved ? "{\"ok\":true}" : "{\"ok\":false}");
  ch340Log(saved ? Ch340LogLevel::Info : Ch340LogLevel::Error, "LIGHT",
           "LED configuration mode=%u save=%s", rgbMode_, saved ? "ok" : "failed");
}

}  // namespace navio
