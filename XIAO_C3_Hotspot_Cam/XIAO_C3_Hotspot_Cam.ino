/*
 * XIAO ESP32C3 + Grove Vision AI V2  ->  Wi-Fi hotspot web camera (+ USB bridge)
 *
 * The XIAO makes its own Wi-Fi network. Join it from a phone or PC and open
 *     http://192.168.4.1            page with the live picture
 *     http://192.168.4.1:81/stream  raw MJPEG stream (VLC, OpenCV, other apps)
 *     http://192.168.4.1/jpg        one still picture
 *     http://192.168.4.1/status     frame counter, fps and free memory (JSON)
 *
 * How it works: the Grove Vision AI V2 takes the picture and sends it to the
 * XIAO over the header UART (921600 baud) as base64 JPEG inside a JSON reply
 * to "AT+SAMPLE=1". The XIAO decodes it in place and serves it over Wi-Fi.
 * No AI model is needed for the picture.
 *
 * USB: the PC program usb_cam.py (same folder) switches the XIAO into a
 * pass-through "bridge" and reads the camera itself; see the bridge section.
 *
 * Board: XIAO_ESP32C3 (esp32 core 2.0.x), USB CDC On Boot: Enabled.
 * No extra libraries needed.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_http_server.h>

// ----------------------------- settings ------------------------------------
const char *AP_SSID     = "XIAO-Cam";
const char *AP_PASSWORD = "12345678";   // 8+ characters, or "" for an open network
const int   AP_CHANNEL  = 6;            // 1, 6 or 11; change if the picture stutters

// Camera picture size for the hotspot: 0 = 240x240, 1 = 480x480, 2 = 640x480 (largest)
#define HOTSPOT_RES_OPT 2

#define RX_MAX        (40 * 1024)       // one camera reply; holds a JPEG of up to ~29 KB as base64
#define JPG_MAX       (30 * 1024)       // biggest JPEG we serve (640x480 is ~8-20 KB)
#define UART_RX_SIZE  (8 * 1024)        // hardware UART receive buffer
#define UART_BAUD     921600
#define FRAME_TIMEOUT 2500              // ms to wait for one picture
// ---------------------------------------------------------------------------

HardwareSerial atSerial(0);  // UART0 = XIAO D6 (TX) / D7 (RX) -> Grove Vision AI V2

// All buffers are allocated once at start-up (the C3 heap fragments, so a late
// big malloc can fail). Each capture buffer receives the raw reply and the
// JPEG is decoded in place to its start, then front/back are swapped.
static uint8_t *capFront = nullptr, *capBack = nullptr;
static size_t capFrontLen = 0;
static uint8_t *sendBuf = nullptr;       // shared by /stream and /jpg, guarded by sendLock
static volatile uint32_t frameId = 0;
static SemaphoreHandle_t frameLock, sendLock;

static float fps = 0;
static uint32_t errors = 0, tooBig = 0;
static volatile int streamClients = 0;

static httpd_handle_t webHttpd = nullptr, streamHttpd = nullptr;

// ------------------------------ capture ------------------------------------

static void camSend(const char *cmd) { atSerial.write((const uint8_t *)cmd, strlen(cmd)); }

static void camDrain(uint32_t ms) {
  uint32_t t0 = millis();
  do {
    while (atSerial.available()) atSerial.read();
    delay(1);
  } while (millis() - t0 < ms);
}

static const uint8_t *findBytes(const uint8_t *hay, size_t hayLen, const char *needle) {
  size_t n = strlen(needle);
  if (hayLen < n) return nullptr;
  for (size_t i = 0; i + n <= hayLen; i++) {
    if (hay[i] == (uint8_t)needle[0] && memcmp(hay + i, needle, n) == 0) return hay + i;
  }
  return nullptr;
}

static inline int8_t b64Value(uint8_t c) {
  if (c >= 'A' && c <= 'Z') return c - 'A';
  if (c >= 'a' && c <= 'z') return c - 'a' + 26;
  if (c >= '0' && c <= '9') return c - '0' + 52;
  if (c == '+') return 62;
  if (c == '/') return 63;
  return -1;
}

// Decode base64 in buf[start..end) to buf[0..]. Safe in place: the write
// position always stays behind the read position.
static size_t b64DecodeInPlace(uint8_t *buf, size_t start, size_t end) {
  uint32_t acc = 0;
  int bits = 0;
  size_t w = 0;
  for (size_t r = start; r < end; r++) {
    int8_t v = b64Value(buf[r]);
    if (v < 0) {
      if (buf[r] == '=') break;
      continue;  // skip anything unexpected (e.g. an escaped '\')
    }
    acc = (acc << 6) | (uint32_t)v;
    bits += 6;
    if (bits >= 8) {
      bits -= 8;
      buf[w++] = (uint8_t)(acc >> bits);
      acc &= (1u << bits) - 1;
    }
  }
  return w;
}

// Ask the camera for one picture and put it in capFront. Returns true on success.
static bool grabFrame() {
  while (atSerial.available()) atSerial.read();  // leftovers of the previous reply
  camSend("AT+SAMPLE=1\r\n");

  uint8_t *buf = capBack;
  size_t len = 0, scan = 0;
  long keyEnd = -1, imgStart = -1;
  uint32_t t0 = millis();

  while (millis() - t0 < FRAME_TIMEOUT) {
    int n = atSerial.available();
    if (n <= 0) { delay(1); continue; }
    if (len + n > RX_MAX) {                 // picture bigger than our buffer
      tooBig++;
      camDrain(300);
      return false;
    }
    len += atSerial.read(buf + len, n);

    if (keyEnd < 0) {
      size_t from = scan > 8 ? scan - 8 : 0;
      const uint8_t *k = findBytes(buf + from, len - from, "\"image\":");
      if (k) {
        keyEnd = (k - buf) + 8;
        scan = keyEnd;
      } else {
        scan = len;
        if (len > 4096) {                   // only the short command reply so far; drop it
          memmove(buf, buf + len - 16, 16);
          len = scan = 16;
        }
        continue;
      }
    }
    if (imgStart < 0) {
      const uint8_t *q = (const uint8_t *)memchr(buf + scan, '"', len - scan);
      if (!q) { scan = len; continue; }
      imgStart = (q - buf) + 1;
      scan = imgStart;
    }
    const uint8_t *e = (const uint8_t *)memchr(buf + scan, '"', len - scan);
    if (!e) { scan = len; continue; }

    size_t jl = b64DecodeInPlace(buf, imgStart, e - buf);
    while (jl > 2 && buf[jl - 1] == 0) jl--;  // the camera pads each JPEG with ~33 zero bytes
    // A whole JPEG starts with FF D8 and ends with FF D9.
    if (jl < 4 || jl > JPG_MAX || buf[0] != 0xFF || buf[1] != 0xD8 || buf[jl - 2] != 0xFF || buf[jl - 1] != 0xD9) {
      if (jl > JPG_MAX) tooBig++;
      return false;
    }
    xSemaphoreTake(frameLock, portMAX_DELAY);
    capBack = capFront;
    capFront = buf;
    capFrontLen = jl;
    frameId++;
    xSemaphoreGive(frameLock);
    return true;
  }
  return false;
}

// Put the camera at the hotspot picture size (HOTSPOT_RES_OPT).
static void setHotspotResolution() {
  char res[32];
  snprintf(res, sizeof(res), "AT+SENSOR=1,1,%d\r\n", HOTSPOT_RES_OPT);
  camSend(res);
  camDrain(500);                            // sensor restart + auto-exposure
}

// Ask the camera board its name; true if it answers.
static bool cameraPresent() {
  camDrain(50);
  camSend("AT+NAME?\r\n");
  char reply[200];
  size_t n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 1500 && n < sizeof(reply) - 1) {
    if (atSerial.available()) reply[n++] = atSerial.read(); else delay(1);
  }
  reply[n] = 0;
  return strstr(reply, "Vision AI") != nullptr;
}

// Copy the newest frame into buf. Returns its length (0 = none yet).
static size_t copyLatest(uint8_t *buf, uint32_t *id) {
  xSemaphoreTake(frameLock, portMAX_DELAY);
  size_t n = capFrontLen;
  if (n) memcpy(buf, capFront, n);
  *id = frameId;
  xSemaphoreGive(frameLock);
  return n;
}

// ------------------------------- web ---------------------------------------

// The page tries the MJPEG stream on port 81 first. If that fails for any
// reason it falls back to fetching /jpg pictures back-to-back on port 80.
static const char INDEX_HTML[] PROGMEM = R"HTML(<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>XIAO Cam</title>
<style>
body{margin:0;background:#111;color:#ddd;font-family:sans-serif;text-align:center}
img{width:min(96vw,800px);height:auto;margin-top:12px;border-radius:6px;background:#222}
p{font-size:14px;opacity:.8;margin:8px}
a{color:#8cf}
</style></head><body>
<img id="v" alt="camera">
<p id="s">connecting...</p>
<p id="m"></p>
<p><a href="/jpg" download="snapshot.jpg">Save snapshot</a></p>
<script>
const v=document.getElementById('v'), m=document.getElementById('m');
let polling=false;
function poll(){
  polling=true;
  const i=new Image();
  i.onload=()=>{v.src=i.src; setTimeout(poll,20);};
  i.onerror=()=>setTimeout(poll,500);
  i.src='/jpg?t='+Date.now();
}
function fallback(why){
  if(polling) return;
  m.textContent='Snapshot mode ('+why+')';
  poll();
}
v.onerror=()=>fallback('stream port 81 failed');
v.src='http://'+location.hostname+':81/stream';
// Some browsers never fire onload/onerror for MJPEG; if nothing shows in 5 s, fall back.
setTimeout(()=>{ if(!polling && !(v.naturalWidth>0)) fallback('no stream after 5 s'); },5000);
setInterval(()=>fetch('/status').then(r=>r.json()).then(j=>{
 document.getElementById('s').textContent=j.fps.toFixed(1)+' fps - frame '+j.frame+' - '+Math.round(j.size/1024)+' KB';
}).catch(()=>{}),1000);
</script></body></html>)HTML";

static esp_err_t indexHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t statusHandler(httpd_req_t *req) {
  char json[240];
  snprintf(json, sizeof(json),
           "{\"frame\":%lu,\"fps\":%.2f,\"size\":%u,\"errors\":%lu,\"too_big\":%lu,\"heap\":%u,\"maxblock\":%u,"
           "\"wifi_clients\":%d,\"stream_clients\":%d}",
           (unsigned long)frameId, fps, (unsigned)capFrontLen, (unsigned long)errors, (unsigned long)tooBig,
           (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap(), WiFi.softAPgetStationNum(), streamClients);
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t jpgHandler(httpd_req_t *req) {
  if (xSemaphoreTake(sendLock, pdMS_TO_TICKS(3000)) != pdTRUE) {
    return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Busy");
  }
  uint32_t id;
  size_t n = copyLatest(sendBuf, &id);
  esp_err_t r;
  if (!n) {
    r = httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No picture yet - check the camera board");
  } else {
    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    r = httpd_resp_send(req, (const char *)sendBuf, n);
  }
  xSemaphoreGive(sendLock);
  return r;
}

#define BOUNDARY "frame0123456789"
static esp_err_t streamHandler(httpd_req_t *req) {
  streamClients++;
  Serial.println("Stream viewer connected");
  httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=" BOUNDARY);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");

  uint32_t lastId = 0, sent = 0;
  esp_err_t r = ESP_OK;
  char head[100];
  while (r == ESP_OK) {
    if (frameId == lastId) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }
    if (xSemaphoreTake(sendLock, pdMS_TO_TICKS(1000)) != pdTRUE) continue;
    size_t n = copyLatest(sendBuf, &lastId);
    if (n) {
      int hl = snprintf(head, sizeof(head),
                        "--" BOUNDARY "\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", (unsigned)n);
      r = httpd_resp_send_chunk(req, head, hl);
      if (r == ESP_OK) r = httpd_resp_send_chunk(req, (const char *)sendBuf, n);
      if (r == ESP_OK) r = httpd_resp_send_chunk(req, "\r\n", 2);
      if (r == ESP_OK) sent++;
    }
    xSemaphoreGive(sendLock);
    if (!n) vTaskDelay(pdMS_TO_TICKS(50));
  }
  streamClients--;
  Serial.printf("Stream viewer left after %lu frames\n", (unsigned long)sent);
  return r;
}

static void startServers() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 80;
  cfg.ctrl_port = 32768;
  cfg.max_uri_handlers = 8;
  cfg.max_open_sockets = 4;
  cfg.lru_purge_enable = true;
  esp_err_t e = httpd_start(&webHttpd, &cfg);
  if (e == ESP_OK) {
    httpd_uri_t u1 = {.uri = "/", .method = HTTP_GET, .handler = indexHandler, .user_ctx = nullptr};
    httpd_uri_t u2 = {.uri = "/jpg", .method = HTTP_GET, .handler = jpgHandler, .user_ctx = nullptr};
    httpd_uri_t u3 = {.uri = "/status", .method = HTTP_GET, .handler = statusHandler, .user_ctx = nullptr};
    httpd_register_uri_handler(webHttpd, &u1);
    httpd_register_uri_handler(webHttpd, &u2);
    httpd_register_uri_handler(webHttpd, &u3);
  }
  Serial.printf("Web server port 80: %s\n", e == ESP_OK ? "OK" : esp_err_to_name(e));

  // Separate server so a running stream does not block the page/snapshot.
  cfg.server_port = 81;
  cfg.ctrl_port = 32769;
  cfg.max_open_sockets = 2;
  e = httpd_start(&streamHttpd, &cfg);
  if (e == ESP_OK) {
    httpd_uri_t s = {.uri = "/stream", .method = HTTP_GET, .handler = streamHandler, .user_ctx = nullptr};
    httpd_register_uri_handler(streamHttpd, &s);
  }
  Serial.printf("Stream server port 81: %s\n", e == ESP_OK ? "OK" : esp_err_to_name(e));
}

// ------------------------------- main --------------------------------------

void setup() {
  Serial.setRxBufferSize(4096);
  Serial.setTxBufferSize(8192);
  Serial.begin(115200);
  delay(1500);  // give the USB serial monitor time to attach
  Serial.println("\n=== XIAO C3 hotspot camera ===");

  frameLock = xSemaphoreCreateMutex();
  sendLock = xSemaphoreCreateMutex();
  capFront = (uint8_t *)malloc(RX_MAX);
  capBack  = (uint8_t *)malloc(RX_MAX);
  sendBuf  = (uint8_t *)malloc(JPG_MAX);
  if (!capFront || !capBack || !sendBuf) Serial.println("ERROR: not enough memory for picture buffers");

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD, AP_CHANNEL);
  WiFi.setSleep(false);
  startServers();
  Serial.printf("Hotspot \"%s\" (password \"%s\") is up. Open http://%s\n",
                AP_SSID, AP_PASSWORD, WiFi.softAPIP().toString().c_str());

  atSerial.setRxBufferSize(UART_RX_SIZE);  // must be set before begin()
  atSerial.begin(UART_BAUD);                // default UART0 pins = D7 (RX) / D6 (TX)
  camSend("AT+BREAK\r\n");                  // stop anything SenseCraft left running
  camDrain(200);
  if (cameraPresent()) {
    Serial.println("Grove Vision AI V2 found");
  } else {
    Serial.println("WARNING: Grove Vision AI V2 did not answer. Check it is seated on the XIAO and powered.");
  }
  setHotspotResolution();

  Serial.printf("Free heap: %u bytes, largest block %u\n", (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap());
}

// ------------------------- USB bridge mode ----------------------------------
// When a PC program sends the line "BRIDGE" over the XIAO's USB serial port,
// the XIAO stops its own capture and passes bytes straight through between
// USB and the Grove Vision AI V2 (921600 baud). The PC then does everything
// itself, so picture size is not limited by the XIAO's memory.
// If the PC sends nothing for 3 seconds, the XIAO goes back to hotspot mode.
static bool bridgeMode = false;

static void checkForBridgeRequest() {
  static char line[16];
  static uint8_t pos = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line[pos] = 0;
      if (strcmp(line, "BRIDGE") == 0) {
        camSend("AT+BREAK\r\n");
        camDrain(100);
        bridgeMode = true;
        fps = 0;
        Serial.println("BRIDGE OK");
      }
      pos = 0;
    } else if (pos < sizeof(line) - 1) {
      line[pos++] = c;
    }
  }
}

static void runBridge() {
  static uint8_t buf[1024];
  static uint32_t lastPc = millis();
  int n;
  bool any = false;
  while ((n = Serial.available()) > 0) {
    n = Serial.read(buf, n > (int)sizeof(buf) ? sizeof(buf) : n);
    atSerial.write(buf, n);
    lastPc = millis();
    any = true;
  }
  while ((n = atSerial.available()) > 0) {
    n = atSerial.read(buf, n > (int)sizeof(buf) ? sizeof(buf) : n);
    Serial.write(buf, n);
    any = true;
  }
  if (millis() - lastPc > 3000) {          // PC program closed: back to hotspot mode
    bridgeMode = false;
    lastPc = millis();
    camSend("AT+BREAK\r\n");
    camDrain(50);
    setHotspotResolution();                 // the USB viewer may have changed it
    return;
  }
  if (!any) delayMicroseconds(200);
}

void loop() {
  static uint32_t lastReport = 0, framesSince = 0, failsInRow = 0;

  if (bridgeMode) { runBridge(); lastReport = millis(); framesSince = 0; return; }
  checkForBridgeRequest();
  if (bridgeMode) return;

  if (grabFrame()) {
    framesSince++;
    failsInRow = 0;
  } else {
    errors++;
    if (++failsInRow % 5 == 0) {
      Serial.println(tooBig ? "Pictures too big for the buffer: lower HOTSPOT_RES_OPT or raise RX_MAX."
                            : "No picture from the camera board (timeout). Retrying...");
      camSend("AT+BREAK\r\n");
      camDrain(50);
    }
  }

  uint32_t now = millis();
  if (now - lastReport >= 5000) {
    fps = framesSince * 1000.0f / (now - lastReport);
    Serial.printf("fps %.1f | frame %lu | %u bytes | errors %lu (too big %lu) | wifi clients %d | stream %d | heap %u (block %u)\n",
                  fps, (unsigned long)frameId, (unsigned)capFrontLen, (unsigned long)errors, (unsigned long)tooBig,
                  WiFi.softAPgetStationNum(), streamClients, (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap());
    lastReport = now;
    framesSince = 0;
  }
}
