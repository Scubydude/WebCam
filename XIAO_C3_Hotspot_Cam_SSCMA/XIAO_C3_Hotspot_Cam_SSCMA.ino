/*
 * XIAO ESP32C3 + Grove Vision AI V2  ->  Wi-Fi hotspot camera, USING SEEED'S SSCMA LIBRARY
 *
 * Same idea as XIAO_C3_Hotspot_Cam.ino, but the camera board is driven by
 * Seeed's own library (Seeed_Arduino_SSCMA) instead of our hand-written reader.
 * Because the library runs the AI model with every picture (AT+INVOKE), the
 * page also draws the AI boxes (label + score) on top of the picture.
 *
 *     http://192.168.4.1            page: picture + AI boxes
 *     http://192.168.4.1:81/stream  plain MJPEG stream, no boxes (VLC, OpenCV)
 *     http://192.168.4.1/jpg        one picture; AI boxes in the "X-Boxes" header
 *     http://192.168.4.1/status     fps, frame size, memory, AI timings (JSON)
 *     http://192.168.4.1/info       class names of the model on the Grove (JSON)
 *
 * NEEDS a model on the Grove Vision AI V2 (flash one with SenseCraft AI first).
 * The library only takes pictures out of AI results; with no model you get
 * no picture.
 *
 * Memory: the library keeps several copies of every picture while it works
 * (its 32 KB receive buffer, a JSON copy, its own String, and the String
 * last_image() returns). That is why this version defaults to 480x480;
 * 640x480 may run out of memory on the C3. 240x240 is the safest.
 *
 * Board: XIAO_ESP32C3 (esp32 core 2.0.x), USB CDC On Boot: Enabled.
 * Libraries: Seeed_Arduino_SSCMA, ArduinoJson (both already installed).
 * USB: the "BRIDGE" mode for usb_cam.py works the same as in the other sketch.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_http_server.h>
#include <mbedtls/base64.h>
#include <Seeed_Arduino_SSCMA.h>

// ----------------------------- settings ------------------------------------
const char *AP_SSID     = "XIAO-Cam";
const char *AP_PASSWORD = "12345678";   // 8+ characters, or "" for an open network
const int   AP_CHANNEL  = 6;            // 1, 6 or 11

// Camera picture size: 0 = 240x240, 1 = 480x480, 2 = 640x480 (may run out of memory with the library)
#define HOTSPOT_RES_OPT 1

#define JPG_MAX      (24 * 1024)        // biggest JPEG we keep (480x480 is ~8-15 KB)
#define BOXES_MAX    900                // room for the AI boxes as JSON text
#define CAM_UART_RX_SIZE (8 * 1024)     // (UART_RX_SIZE is already taken by the ESP32 SDK)
#define UART_BAUD    921600
// ---------------------------------------------------------------------------

SSCMA AI;
HardwareSerial atSerial(0);  // UART0 = XIAO D6 (TX) / D7 (RX) -> Grove Vision AI V2

// Front = newest good picture, back = being filled. Allocated once at start-up.
struct Frame {
  uint8_t *jpg;
  size_t len;
  char boxes[BOXES_MAX];
};
static Frame frameA, frameB;
static Frame *front = &frameA, *back = &frameB;
static uint8_t *sendBuf = nullptr;      // shared by /stream and /jpg, guarded by sendLock
static char sendBoxes[BOXES_MAX];
static volatile uint32_t frameId = 0;
static SemaphoreHandle_t frameLock, sendLock;

static String classesJson = "[]";       // model class names, from AT+INFO
static float fps = 0;
static uint32_t errors = 0, tooBig = 0;
static int lastCode = 0;
static perf_t lastPerf = {0, 0, 0};
static volatile int streamClients = 0;
static httpd_handle_t webHttpd = nullptr, streamHttpd = nullptr;

// ------------------------------ camera -------------------------------------

static void camSend(const char *cmd) { AI.write(cmd, strlen(cmd)); }

// Read and throw away whatever the camera sends for `ms` milliseconds.
static void camDrain(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    AI.fetch([](const char *, size_t) {});
    delay(1);
  }
}

static void setHotspotResolution() {
  char cmd[32];
  snprintf(cmd, sizeof(cmd), "AT+SENSOR=1,1,%d\r\n", HOTSPOT_RES_OPT);
  camSend(cmd);
  camDrain(600);  // sensor restart + auto-exposure
}

// Model class names. AT+INFO returns base64 text that holds JSON like {"classes":["person",...]}.
static void loadClassNames() {
  String b64 = AI.info(false);
  if (b64.length() == 0) return;
  size_t outLen = 0;
  size_t cap = b64.length() * 3 / 4 + 4;
  uint8_t *txt = (uint8_t *)malloc(cap + 1);
  if (!txt) return;
  if (mbedtls_base64_decode(txt, cap, &outLen, (const uint8_t *)b64.c_str(), b64.length()) == 0) {
    txt[outLen] = 0;
    JsonDocument doc;
    if (!deserializeJson(doc, (const char *)txt) && doc["classes"].is<JsonArray>()) {
      classesJson = "";
      serializeJson(doc["classes"], classesJson);
    }
  }
  free(txt);
}

// One AI run with picture. Returns true when a good JPEG is in `front`.
static bool grabFrame() {
  lastCode = AI.invoke(1, false, true);   // 1 run, no filter, include the picture
  if (lastCode != CMD_OK) return false;
  lastPerf = AI.perf();

  size_t jl = 0;
  {
    String img = AI.last_image();         // the library hands back a copy of the base64 text
    if (img.length() == 0) return false;
    int rc = mbedtls_base64_decode(back->jpg, JPG_MAX, &jl, (const uint8_t *)img.c_str(), img.length());
    if (rc != 0) {
      if (rc == MBEDTLS_ERR_BASE64_BUFFER_TOO_SMALL) tooBig++;  // JPEG bigger than JPG_MAX
      return false;
    }
  }                                        // the copy is freed here
  while (jl > 2 && back->jpg[jl - 1] == 0) jl--;  // the camera pads each JPEG with ~33 zero bytes
  uint8_t *j = back->jpg;
  if (jl < 4 || j[0] != 0xFF || j[1] != 0xD8 || j[jl - 2] != 0xFF || j[jl - 1] != 0xD9) return false;
  back->len = jl;

  // AI boxes as [[cx,cy,w,h,score,target],...] in picture pixels (x,y = box centre).
  size_t p = 0;
  back->boxes[p++] = '[';
  for (auto &b : AI.boxes()) {
    int n = snprintf(back->boxes + p, BOXES_MAX - p, "%s[%u,%u,%u,%u,%u,%u]", p > 1 ? "," : "",
                     b.x, b.y, b.w, b.h, b.score, b.target);
    if (n < 0 || p + n >= BOXES_MAX - 2) break;
    p += n;
  }
  back->boxes[p++] = ']';
  back->boxes[p] = 0;

  xSemaphoreTake(frameLock, portMAX_DELAY);
  Frame *t = front;
  front = back;
  back = t;
  frameId++;
  xSemaphoreGive(frameLock);
  return true;
}

// Copy the newest picture (and its boxes) for sending. Returns its length (0 = none yet).
static size_t copyLatest(uint8_t *buf, char *boxes, uint32_t *id) {
  xSemaphoreTake(frameLock, portMAX_DELAY);
  size_t n = front->len;
  if (n) memcpy(buf, front->jpg, n);
  if (boxes) strcpy(boxes, front->boxes);
  *id = frameId;
  xSemaphoreGive(frameLock);
  return n;
}

// ------------------------------- web ---------------------------------------

static const char INDEX_HTML[] PROGMEM = R"HTML(<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>XIAO Cam (SSCMA)</title>
<style>
body{margin:0;background:#111;color:#ddd;font-family:sans-serif;text-align:center}
canvas{width:min(96vw,800px);height:auto;margin-top:12px;border-radius:6px;background:#222}
p{font-size:14px;opacity:.8;margin:8px}
a{color:#8cf}
</style></head><body>
<canvas id="c" width="480" height="480"></canvas>
<p id="s">connecting...</p>
<p id="d"></p>
<p><a href="/jpg" download="snapshot.jpg">Save snapshot</a> &middot; <a href="/stream" id="raw">Plain stream</a></p>
<script>
const c=document.getElementById('c'), x=c.getContext('2d'), d=document.getElementById('d');
document.getElementById('raw').href='http://'+location.hostname+':81/stream';
const COLORS=['#ff3838','#2ecc71','#3498db','#f1c40f','#9b59b6','#e67e22','#1abc9c','#ff6ec7'];
let names=[];
fetch('/info').then(r=>r.json()).then(j=>names=j).catch(()=>{});
const sleep=ms=>new Promise(r=>setTimeout(r,ms));
async function run(){
  for(;;){
    try{
      const r=await fetch('/jpg?t='+Date.now());
      if(!r.ok){await sleep(500);continue;}
      const boxes=JSON.parse(r.headers.get('X-Boxes')||'[]');
      const bmp=await createImageBitmap(await r.blob());
      if(c.width!=bmp.width||c.height!=bmp.height){c.width=bmp.width;c.height=bmp.height;}
      x.drawImage(bmp,0,0); bmp.close&&bmp.close();
      x.lineWidth=2; x.font='16px sans-serif';
      const seen=[];
      for(const b of boxes){
        const [cx,cy,w,h,score,t]=b, col=COLORS[t%COLORS.length];
        const label=(names[t]||('class '+t))+' '+score+'%';
        seen.push(label);
        x.strokeStyle=col; x.strokeRect(cx-w/2,cy-h/2,w,h);
        const tw=x.measureText(label).width+8;
        x.fillStyle=col; x.fillRect(cx-w/2,cy-h/2-20,tw,20);
        x.fillStyle='#000'; x.fillText(label,cx-w/2+4,cy-h/2-5);
      }
      d.textContent=seen.length?seen.join(' | '):'no objects';
    }catch(e){await sleep(500);}
  }
}
run();
setInterval(()=>fetch('/status').then(r=>r.json()).then(j=>{
 document.getElementById('s').textContent=j.fps.toFixed(1)+' fps - frame '+j.frame+' - '+Math.round(j.size/1024)+' KB - AI '+j.inference_ms+' ms'+(j.last_code?' - camera error '+j.last_code:'');
}).catch(()=>{}),1000);
</script></body></html>)HTML";

static esp_err_t indexHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t infoHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, classesJson.c_str(), classesJson.length());
}

static esp_err_t statusHandler(httpd_req_t *req) {
  char json[320];
  snprintf(json, sizeof(json),
           "{\"frame\":%lu,\"fps\":%.2f,\"size\":%u,\"errors\":%lu,\"too_big\":%lu,\"last_code\":%d,"
           "\"preprocess_ms\":%u,\"inference_ms\":%u,\"postprocess_ms\":%u,"
           "\"heap\":%u,\"maxblock\":%u,\"wifi_clients\":%d,\"stream_clients\":%d}",
           (unsigned long)frameId, fps, (unsigned)front->len, (unsigned long)errors, (unsigned long)tooBig, lastCode,
           lastPerf.prepocess, lastPerf.inference, lastPerf.postprocess,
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
  size_t n = copyLatest(sendBuf, sendBoxes, &id);
  esp_err_t r;
  if (!n) {
    r = httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                            "No picture yet - is a model loaded on the Grove (SenseCraft AI)?");
  } else {
    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Access-Control-Expose-Headers", "X-Boxes");
    httpd_resp_set_hdr(req, "X-Boxes", sendBoxes);
    r = httpd_resp_send(req, (const char *)sendBuf, n);
  }
  xSemaphoreGive(sendLock);
  return r;
}

#define BOUNDARY "frame0123456789"
static esp_err_t streamHandler(httpd_req_t *req) {
  streamClients++;
  httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=" BOUNDARY);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  uint32_t lastId = 0;
  esp_err_t r = ESP_OK;
  char head[100];
  while (r == ESP_OK) {
    if (frameId == lastId) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }
    if (xSemaphoreTake(sendLock, pdMS_TO_TICKS(1000)) != pdTRUE) continue;
    size_t n = copyLatest(sendBuf, nullptr, &lastId);
    if (n) {
      int hl = snprintf(head, sizeof(head),
                        "--" BOUNDARY "\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", (unsigned)n);
      r = httpd_resp_send_chunk(req, head, hl);
      if (r == ESP_OK) r = httpd_resp_send_chunk(req, (const char *)sendBuf, n);
      if (r == ESP_OK) r = httpd_resp_send_chunk(req, "\r\n", 2);
    }
    xSemaphoreGive(sendLock);
    if (!n) vTaskDelay(pdMS_TO_TICKS(50));
  }
  streamClients--;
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
    httpd_uri_t u[] = {
        {.uri = "/", .method = HTTP_GET, .handler = indexHandler, .user_ctx = nullptr},
        {.uri = "/jpg", .method = HTTP_GET, .handler = jpgHandler, .user_ctx = nullptr},
        {.uri = "/status", .method = HTTP_GET, .handler = statusHandler, .user_ctx = nullptr},
        {.uri = "/info", .method = HTTP_GET, .handler = infoHandler, .user_ctx = nullptr},
    };
    for (auto &h : u) httpd_register_uri_handler(webHttpd, &h);
  }
  Serial.printf("Web server port 80: %s\n", e == ESP_OK ? "OK" : esp_err_to_name(e));

  cfg.server_port = 81;  // separate server so a running stream does not block the page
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
  delay(1500);
  Serial.println("\n=== XIAO C3 hotspot camera (SSCMA library) ===");

  frameLock = xSemaphoreCreateMutex();
  sendLock = xSemaphoreCreateMutex();
  frameA.jpg = (uint8_t *)malloc(JPG_MAX);
  frameB.jpg = (uint8_t *)malloc(JPG_MAX);
  sendBuf = (uint8_t *)malloc(JPG_MAX);
  frameA.len = frameB.len = 0;
  strcpy(frameA.boxes, "[]");
  strcpy(frameB.boxes, "[]");
  if (!frameA.jpg || !frameB.jpg || !sendBuf) Serial.println("ERROR: not enough memory for picture buffers");

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD, AP_CHANNEL);
  WiFi.setSleep(false);
  startServers();
  Serial.printf("Hotspot \"%s\" (password \"%s\") is up. Open http://%s\n",
                AP_SSID, AP_PASSWORD, WiFi.softAPIP().toString().c_str());

  atSerial.setRxBufferSize(CAM_UART_RX_SIZE);   // must be set before the library calls begin()
  bool found = false;
  for (int i = 0; i < 5 && !found; i++) {   // the library sends AT+ID? and AT+NAME?
    found = AI.begin(&atSerial, -1, UART_BAUD);  // true only if both AT+ID? and AT+NAME? answered
    if (!found) { camSend("AT+BREAK\r\n"); camDrain(300); }
  }
  Serial.println(found ? "Grove Vision AI V2 found: " + String(AI.name())
                       : "WARNING: Grove Vision AI V2 did not answer. Check it is seated and powered.");
  camSend("AT+BREAK\r\n");                  // stop anything SenseCraft left running
  camDrain(200);
  setHotspotResolution();
  loadClassNames();
  Serial.println("Model classes: " + classesJson);
  Serial.printf("Free heap: %u bytes, largest block %u\n", (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap());
}

// ------------------------- USB bridge mode ----------------------------------
// Same as the other sketch: the line "BRIDGE" from the PC (usb_cam.py) turns
// the XIAO into a straight USB <-> camera pass-through; 3 s of PC silence ends it.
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
  if (millis() - lastPc > 3000) {
    bridgeMode = false;
    lastPc = millis();
    camSend("AT+BREAK\r\n");
    camDrain(50);
    setHotspotResolution();
    return;
  }
  if (!any) delayMicroseconds(200);
}

void loop() {
  static uint32_t lastReport = 0, framesSince = 0, failsInRow = 0;

  if (bridgeMode) { runBridge(); lastReport = millis(); framesSince = 0; return; }
  checkForBridgeRequest();
  if (bridgeMode) return;

  bool ok = grabFrame();
  delay(1);  // the library busy-waits on the UART; let the idle task run so the watchdog stays happy
  if (ok) {
    framesSince++;
    failsInRow = 0;
  } else {
    errors++;
    if (++failsInRow % 5 == 0) {
      Serial.printf("No picture (library code %d, too big %lu, largest free block %u). "
                    "Is a model loaded on the Grove? Retrying...\n",
                    lastCode, (unsigned long)tooBig, (unsigned)ESP.getMaxAllocHeap());
      camSend("AT+BREAK\r\n");
      camDrain(50);
    }
  }

  uint32_t now = millis();
  if (now - lastReport >= 5000) {
    fps = framesSince * 1000.0f / (now - lastReport);
    Serial.printf("fps %.1f | frame %lu | %u bytes | boxes %s | AI %u ms | errors %lu | heap %u (block %u)\n",
                  fps, (unsigned long)frameId, (unsigned)front->len, front->boxes, lastPerf.inference,
                  (unsigned long)errors, (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap());
    lastReport = now;
    framesSince = 0;
  }
}
