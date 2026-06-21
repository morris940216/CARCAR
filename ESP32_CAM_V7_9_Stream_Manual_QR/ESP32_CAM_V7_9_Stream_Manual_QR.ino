/*
  ESP32-CAM V10.3 修正版
  V10 掃描成功核心 + 加回畫面 + 修正巨集衝突 + 掃描狀態即時顯示

  流程：
  1. VIEW 模式：顯示相機畫面，方便對準 QRCode
  2. 按「開始掃描 QRCode」
  3. 網頁先停止 /stream
  4. 呼叫 /startscan
  5. ESP32-CAM 重啟進入 SCAN 模式
  6. 使用 ESP32QRCodeReader 掃 QRCode
  7. 掃描成功後回傳主控 ESP32
  8. 掃描成功當作結束標準
  9. 自動重啟回 VIEW 模式，恢復畫面

  手機連：
  Lightning-Maixiang

  開：
  http://192.168.4.50/

  主控 ESP32 QRCode 回傳：
  http://192.168.4.1/qr?code=內容

  板子設定：
  Board：AI Thinker ESP32-CAM
  Upload Speed：115200
  Flash Mode：DIO
  Partition Scheme：Huge APP
  PSRAM：Enabled

  需要函式庫：
  ESP32QRCodeReader
*/

#include <WiFi.h>
#include <HTTPClient.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include <ESP32QRCodeReader.h>
#include <Preferences.h>
// ================= WiFi =================
const char* WIFI_SSID = "Lightning-Maixiang";
const char* WIFI_PASS = "12345678";

// ESP32-CAM 固定 IP
IPAddress local_IP(192, 168, 4, 50);
IPAddress gateway(192, 168, 4, 1);
IPAddress subnet(255, 255, 255, 0);

// 主控 ESP32
const char* MAIN_ESP32_HOST = "http://192.168.4.1";

// ================= ESP32QRCodeReader =================
// 保留 V10 成功掃描用法
ESP32QRCodeReader reader(CAMERA_MODEL_AI_THINKER);

// ================= AI Thinker ESP32-CAM 腳位 =================
// 注意：全部用 CAM_ 開頭，避免跟 ESP32QRCodeReader 函式庫撞名
#define CAM_PWDN_GPIO_NUM     32
#define CAM_RESET_GPIO_NUM    -1
#define CAM_XCLK_GPIO_NUM      0
#define CAM_SIOD_GPIO_NUM     26
#define CAM_SIOC_GPIO_NUM     27

#define CAM_Y9_GPIO_NUM       35
#define CAM_Y8_GPIO_NUM       34
#define CAM_Y7_GPIO_NUM       39
#define CAM_Y6_GPIO_NUM       36
#define CAM_Y5_GPIO_NUM       21
#define CAM_Y4_GPIO_NUM       19
#define CAM_Y3_GPIO_NUM       18
#define CAM_Y2_GPIO_NUM        5
#define CAM_VSYNC_GPIO_NUM    25
#define CAM_HREF_GPIO_NUM     23
#define CAM_PCLK_GPIO_NUM     22

// ================= HTTP Server =================
httpd_handle_t httpd = NULL;

static const char* STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=frame";
static const char* STREAM_BOUNDARY = "\r\n--frame\r\n";
static const char* STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

// ================= RTC 狀態 =================
// 0 = 看畫面模式
// 1 = 掃描 QRCode 模式
int bootMode = 0;
Preferences prefs;

RTC_DATA_ATTR char rtcLastQr[128] = "NONE";
RTC_DATA_ATTR char rtcLastStatus[128] = "尚未掃描";
RTC_DATA_ATTR char rtcLastPost[128] = "尚未回傳";

bool restartPending = false;
unsigned long restartAtMs = 0;

TaskHandle_t qrTaskHandle = NULL;

unsigned long scanStartMs = 0;
const unsigned long MIN_SCAN_TIME_MS = 5000;

// ================= URL Encode =================
String urlEncode(String str) {
  String encoded = "";

  for (int i = 0; i < str.length(); i++) {
    char c = str.charAt(i);

    if (isalnum((unsigned char)c)) {
      encoded += c;
    } else if (c == ' ') {
      encoded += "%20";
    } else {
      char buf[4];
      sprintf(buf, "%%%02X", (unsigned char)c);
      encoded += buf;
    }
  }

  return encoded;
}

// ================= 安全寫入 RTC 字串 =================
void setRtcText(char *dst, const String &src, int maxLen) {
  String s = src;
  s.replace("\"", "'");
  s.toCharArray(dst, maxLen);
}

void loadBootMode() {
  prefs.begin("camqr", false);
  bootMode = prefs.getInt("mode", 0);
  prefs.end();

  Serial.print("Loaded bootMode = ");
  Serial.println(bootMode);
}

void saveBootMode(int mode) {
  prefs.begin("camqr", false);
  prefs.putInt("mode", mode);
  prefs.end();

  bootMode = mode;

  Serial.print("Saved bootMode = ");
  Serial.println(bootMode);
}

// ================= WiFi =================
void connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);

  if (!WiFi.config(local_IP, gateway, subnet)) {
    Serial.println("Static IP config failed");
  }

  WiFi.begin(WIFI_SSID, WIFI_PASS);

  Serial.print("Connecting to WiFi: ");
  Serial.println(WIFI_SSID);

  unsigned long startMs = millis();

  while (WiFi.status() != WL_CONNECTED) {
    delay(300);
    Serial.print(".");

    if (millis() - startMs > 20000) {
      Serial.println();
      Serial.println("WiFi timeout, retry only");

      WiFi.disconnect();
      delay(500);
      WiFi.begin(WIFI_SSID, WIFI_PASS);

      startMs = millis();
    }
  }

  Serial.println();
  Serial.println("WiFi connected");
  Serial.print("ESP32-CAM IP: ");
  Serial.println(WiFi.localIP());
}

// ================= JPEG 相機畫面模式 =================
bool initCameraView() {
  camera_config_t config;

  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;

  config.pin_d0       = CAM_Y2_GPIO_NUM;
  config.pin_d1       = CAM_Y3_GPIO_NUM;
  config.pin_d2       = CAM_Y4_GPIO_NUM;
  config.pin_d3       = CAM_Y5_GPIO_NUM;
  config.pin_d4       = CAM_Y6_GPIO_NUM;
  config.pin_d5       = CAM_Y7_GPIO_NUM;
  config.pin_d6       = CAM_Y8_GPIO_NUM;
  config.pin_d7       = CAM_Y9_GPIO_NUM;

  config.pin_xclk     = CAM_XCLK_GPIO_NUM;
  config.pin_pclk     = CAM_PCLK_GPIO_NUM;
  config.pin_vsync    = CAM_VSYNC_GPIO_NUM;
  config.pin_href     = CAM_HREF_GPIO_NUM;

  config.pin_sccb_sda = CAM_SIOD_GPIO_NUM;
  config.pin_sccb_scl = CAM_SIOC_GPIO_NUM;
  config.pin_pwdn     = CAM_PWDN_GPIO_NUM;
  config.pin_reset    = CAM_RESET_GPIO_NUM;

  // 10MHz 比較穩，降低 FB-OVF 機率
  config.xclk_freq_hz = 10000000;
  config.pixel_format = PIXFORMAT_JPEG;

  // 看畫面用 QVGA，方便對準 QRCode
  config.frame_size   = FRAMESIZE_QVGA;
  config.jpeg_quality = 14;
  config.fb_count     = 1;
  config.grab_mode    = CAMERA_GRAB_LATEST;

  if (psramFound()) {
    config.fb_location = CAMERA_FB_IN_PSRAM;
  } else {
    config.fb_location = CAMERA_FB_IN_DRAM;
  }

  esp_err_t err = esp_camera_init(&config);

  if (err != ESP_OK) {
    Serial.printf("Camera view init failed: 0x%x\n", err);
    return false;
  }

  sensor_t *s = esp_camera_sensor_get();

  if (s) {
    s->set_framesize(s, FRAMESIZE_QVGA);
    s->set_quality(s, 14);
    s->set_brightness(s, 1);
    s->set_contrast(s, 1);
    s->set_saturation(s, 0);

    // 畫面上下顛倒時改成 1
    s->set_vflip(s, 0);

    // 畫面左右相反時改成 1
    s->set_hmirror(s, 0);
  }

  Serial.println("Camera VIEW mode OK");
  return true;
}

// ================= 回傳 QRCode 給主控 ESP32 =================
void sendQRCodeToMain(String qrText) {
  if (WiFi.status() != WL_CONNECTED) {
    connectWiFi();
  }

  String url = String(MAIN_ESP32_HOST) + "/qr?code=" + urlEncode(qrText);

  HTTPClient http;
  http.begin(url);

  int httpCode = http.GET();

  Serial.print("Send QR to main: ");
  Serial.println(qrText);
  Serial.print("HTTP code: ");
  Serial.println(httpCode);

  if (httpCode > 0) {
    setRtcText(rtcLastPost, "已回傳主控 ESP32，HTTP " + String(httpCode), sizeof(rtcLastPost));
  } else {
    setRtcText(rtcLastPost, "回傳失敗，HTTP " + String(httpCode), sizeof(rtcLastPost));
  }

  http.end();
}

// ================= QRCode 掃描 Task =================
void qrCodeTask(void *pvParameters) {
  struct QRCodeData qrCodeData;

  Serial.println("QRCode scan task running");
  Serial.flush();

  scanStartMs = millis();

  setRtcText(rtcLastStatus, "掃描中，請把 QRCode 放在鏡頭前 8～15 cm", sizeof(rtcLastStatus));

  unsigned long lastPrintMs = 0;

  while (true) {
    bool canFinish = millis() - scanStartMs >= MIN_SCAN_TIME_MS;

    if (reader.receiveQrCode(&qrCodeData, 100)) {
      if (qrCodeData.valid) {
        String payload = String((const char *)qrCodeData.payload);
        payload.trim();

        if (payload.length() > 0) {
          setRtcText(rtcLastQr, payload, sizeof(rtcLastQr));

          Serial.print("QRCode detected: ");
          Serial.println(payload);
          Serial.flush();

          if (!canFinish) {
            setRtcText(rtcLastStatus, "已看到 QRCode，請放穩，準備確認", sizeof(rtcLastStatus));
            delay(300);
            continue;
          }

          setRtcText(rtcLastStatus, "掃描成功，正在回傳主控並回到畫面", sizeof(rtcLastStatus));

          sendQRCodeToMain(payload);

          // 只有掃描成功才回 VIEW
          saveBootMode(0);
          restartPending = true;
          restartAtMs = millis() + 1200;

          vTaskDelete(NULL);
        }
      } else {
        setRtcText(rtcLastStatus, "看到 QRCode，但解碼失敗，請放穩或避免反光", sizeof(rtcLastStatus));
        Serial.println("Invalid QRCode");
        Serial.flush();
      }
    } else {
      setRtcText(rtcLastStatus, "掃描中，請靠近鏡頭並對準中央", sizeof(rtcLastStatus));

      if (millis() - lastPrintMs > 1000) {
        lastPrintMs = millis();

        Serial.print("Scanning... no QRCode yet, elapsed=");
        Serial.print((millis() - scanStartMs) / 1000);
        Serial.println("s");
        Serial.flush();
      }
    }

    vTaskDelay(80 / portTICK_PERIOD_MS);
  }
}

// ================= Stream Handler =================
static esp_err_t stream_handler(httpd_req_t *req) {
  if (bootMode != 0) {
    httpd_resp_send_404(req);
    return ESP_OK;
  }

  camera_fb_t *fb = NULL;
  esp_err_t res = ESP_OK;
  char part_buf[64];

  res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);

  if (res != ESP_OK) {
    return res;
  }

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  while (true) {
    fb = esp_camera_fb_get();

    if (!fb) {
      Serial.println("Stream capture failed");
      res = ESP_FAIL;
      break;
    }

    if (fb->format != PIXFORMAT_JPEG) {
      esp_camera_fb_return(fb);
      delay(50);
      continue;
    }

    size_t hlen = snprintf(part_buf, sizeof(part_buf), STREAM_PART, fb->len);

    res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));

    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, part_buf, hlen);
    }

    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
    }

    esp_camera_fb_return(fb);

    if (res != ESP_OK) {
      break;
    }

    delay(90);
  }

  return res;
}

// ================= VIEW 模式首頁 =================
String makeViewPage() {
  String html =
    "<!doctype html><html><head><meta charset='utf-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no'>"
    "<title>ESP32-CAM QR V10.3</title>"
    "<style>"
    "body{margin:0;background:linear-gradient(145deg,#06111f,#143554);color:white;font-family:Arial,'Noto Sans TC',sans-serif;text-align:center}"
    ".box{padding:16px;max-width:760px;margin:auto}"
    ".card{background:rgba(255,255,255,.12);border:1px solid rgba(255,255,255,.18);border-radius:22px;padding:16px;margin:12px 0;box-shadow:0 12px 28px rgba(0,0,0,.2)}"
    "button{border:0;border-radius:16px;padding:15px 18px;margin:7px;font-size:18px;font-weight:900;background:linear-gradient(135deg,#31e58e,#4cb7ff);color:#06111f}"
    "button:active{transform:scale(.96)}"
    "img{width:100%;max-width:640px;border-radius:16px;background:#000;margin-top:12px}"
    ".qr{font-size:24px;font-weight:900;color:#31e58e;word-break:break-all}"
    ".s{font-size:18px;color:#ffd166;line-height:1.6}"
    ".tip{font-size:14px;color:#b8c7d8;line-height:1.8}"
    "</style></head><body>"
    "<div class='box'>"
    "<h2>ESP32-CAM QRCode V10.3</h2>"

    "<div class='card'>"
    "<div>最後掃到：</div>"
    "<div class='qr'>" + String(rtcLastQr) + "</div>"
    "<p class='s'>" + String(rtcLastStatus) + "</p>"
    "<p class='tip'>" + String(rtcLastPost) + "</p>"
    "<button onclick='startScan()'>開始掃描 QRCode</button>"
    "<p class='tip'>請先用下方畫面把 QRCode 對準中央，距離約 8～15 cm，然後按開始掃描。掃描成功後會自動回到畫面。</p>"
    "</div>"

    "<div class='card'>"
    "<h3>相機畫面</h3>"
    "<img id='cam' src='/stream'>"
    "</div>"

    "</div>"

    "<script>"
    "function startScan(){"
    "let img=document.getElementById('cam');"
    "if(img){img.src='';}"
    "document.body.innerHTML='<div style=\"padding:30px;color:white;font-family:Arial;text-align:center\"><h2>正在切換到 QRCode 掃描模式...</h2><p>已停止相機串流，請等 3 秒。</p><p id=\"msg\">正在送出掃描指令...</p></div>';"
    "setTimeout(()=>{"
    "fetch('http://192.168.4.50/startscan?_='+Date.now(),{cache:'no-store'})"
    ".then(r=>r.text())"
    ".then(t=>{"
    "document.getElementById('msg').innerText='掃描模式啟動中，請保持 QRCode 不要移動';"
    "setTimeout(()=>location.href='/',3200);"
    "})"
    ".catch(e=>{"
    "document.getElementById('msg').innerText='送出失敗，請重新整理後再按一次';"
    "setTimeout(()=>location.href='/',3000);"
    "});"
    "},900);"
    "}"
    "</script>"

    "</body></html>";

  return html;
}

// ================= SCAN 模式首頁 =================
String makeScanPage() {
  String html =
    "<!doctype html><html><head><meta charset='utf-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no'>"
    "<title>ESP32-CAM Scanning</title>"
    "<style>"
    "body{margin:0;background:linear-gradient(145deg,#06111f,#143554);color:white;font-family:Arial,'Noto Sans TC',sans-serif;text-align:center}"
    ".box{padding:20px;max-width:720px;margin:auto}"
    ".card{background:rgba(255,255,255,.12);border:1px solid rgba(255,255,255,.18);border-radius:22px;padding:18px;margin:12px 0;box-shadow:0 12px 28px rgba(0,0,0,.2)}"
    ".qr{font-size:26px;font-weight:900;color:#31e58e;word-break:break-all}"
    ".s{font-size:20px;color:#ffd166;line-height:1.7}"
    "button{border:0;border-radius:16px;padding:15px 18px;margin:7px;font-size:18px;font-weight:900;background:#ff5468;color:white}"
    "</style></head><body>"
    "<div class='box'>"
    "<h2>QRCode 掃描中</h2>"
    "<div class='card'>"
    "<div>最後掃到：</div>"
    "<div id='qr' class='qr'>" + String(rtcLastQr) + "</div>"
    "<p id='status' class='s'>" + String(rtcLastStatus) + "</p>"
    "<p>請把 QRCode 放在鏡頭前 8～15 cm，保持不要晃動。</p>"
    "<button onclick='cancelScan()'>取消掃描，回到畫面</button>"
    "</div>"
    "</div>"

    "<script>"
    "function update(){"
    "fetch('/status?_='+Date.now(),{cache:'no-store'})"
    ".then(r=>r.json())"
    ".then(j=>{"
    "document.getElementById('qr').innerText=j.qr;"
    "document.getElementById('status').innerText=j.status;"
    "if(j.mode==0){location.href='/';}"
    "})"
    ".catch(e=>{});"
    "}"
    "function cancelScan(){"
    "fetch('/cancel?_='+Date.now(),{cache:'no-store'}).then(()=>setTimeout(()=>location.href='/',1500));"
    "}"
    "setInterval(update,700);"
    "</script>"

    "</body></html>";

  return html;
}

// ================= HTTP Handlers =================
static esp_err_t root_handler(httpd_req_t *req) {
  String html;

  if (bootMode == 0) {
    html = makeViewPage();
  } else {
    html = makeScanPage();
  }

  httpd_resp_set_type(req, "text/html");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  return httpd_resp_send(req, html.c_str(), html.length());
}

static esp_err_t startscan_handler(httpd_req_t *req) {
  Serial.println();
  Serial.println("========== STARTSCAN HANDLER CALLED ==========");
  Serial.println("Stop stream request received.");
  Serial.println("Switch bootMode to SCAN.");
  Serial.flush();

  setRtcText(rtcLastStatus, "準備進入掃描模式", sizeof(rtcLastStatus));
  setRtcText(rtcLastPost, "等待掃描成功後回傳", sizeof(rtcLastPost));

  saveBootMode(1);

  httpd_resp_set_type(req, "text/plain");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_send(req, "START SCAN OK", HTTPD_RESP_USE_STRLEN);

  restartPending = true;
  restartAtMs = millis() + 1000;

  return ESP_OK;
}

static esp_err_t cancel_handler(httpd_req_t *req) {
  Serial.println("Cancel scan request received.");
  Serial.flush();

  setRtcText(rtcLastStatus, "已取消掃描，回到畫面", sizeof(rtcLastStatus));

  saveBootMode(0);

  httpd_resp_set_type(req, "text/plain");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_send(req, "CANCEL", HTTPD_RESP_USE_STRLEN);

  restartPending = true;
  restartAtMs = millis() + 1000;

  return ESP_OK;
}

static esp_err_t status_handler(httpd_req_t *req) {
  String json = "{";
  json += "\"mode\":" + String(bootMode) + ",";
  json += "\"qr\":\"" + String(rtcLastQr) + "\",";
  json += "\"status\":\"" + String(rtcLastStatus) + "\",";
  json += "\"post\":\"" + String(rtcLastPost) + "\"";
  json += "}";

  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  return httpd_resp_send(req, json.c_str(), json.length());
}

// ================= Start HTTP Server =================
void startHttpServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();

  config.server_port = 80;
  config.ctrl_port = 32768;
  config.max_uri_handlers = 10;
  config.stack_size = 8192;

  httpd_uri_t root_uri = {
    .uri      = "/",
    .method   = HTTP_GET,
    .handler  = root_handler,
    .user_ctx = NULL
  };

  httpd_uri_t stream_uri = {
    .uri      = "/stream",
    .method   = HTTP_GET,
    .handler  = stream_handler,
    .user_ctx = NULL
  };

  httpd_uri_t start_uri = {
    .uri      = "/startscan",
    .method   = HTTP_GET,
    .handler  = startscan_handler,
    .user_ctx = NULL
  };

  httpd_uri_t cancel_uri = {
    .uri      = "/cancel",
    .method   = HTTP_GET,
    .handler  = cancel_handler,
    .user_ctx = NULL
  };

  httpd_uri_t status_uri = {
    .uri      = "/status",
    .method   = HTTP_GET,
    .handler  = status_handler,
    .user_ctx = NULL
  };

  esp_err_t err = httpd_start(&httpd, &config);

  if (err == ESP_OK) {
    httpd_register_uri_handler(httpd, &root_uri);
    httpd_register_uri_handler(httpd, &stream_uri);
    httpd_register_uri_handler(httpd, &start_uri);
    httpd_register_uri_handler(httpd, &cancel_uri);
    httpd_register_uri_handler(httpd, &status_uri);

    Serial.println("HTTP server started");
  } else {
    Serial.printf("HTTP server failed: 0x%x\n", err);
  }
}

// ================= Setup =================
void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("ESP32-CAM V10.3 Start");
  loadBootMode();

  connectWiFi();

  if (bootMode == 0) {
    Serial.println("Boot mode: VIEW");

    if (!initCameraView()) {
      Serial.println("Camera view init failed");
      setRtcText(rtcLastStatus, "相機畫面初始化失敗", sizeof(rtcLastStatus));
    }

    startHttpServer();

    Serial.println("Open:");
    Serial.println("http://192.168.4.50/");
  } else {
    Serial.println();
    Serial.println("========== BOOT MODE: SCAN ==========");
    Serial.println("Starting HTTP server for scan page...");
    Serial.flush();

    startHttpServer();

    setRtcText(rtcLastStatus, "掃描模式啟動中", sizeof(rtcLastStatus));

    Serial.println("Setting up QRCode reader...");
    Serial.flush();

    reader.setup();
    reader.beginOnCore(1);

    Serial.println("QRCode reader started.");
    Serial.flush();

    xTaskCreatePinnedToCore(
      qrCodeTask,
      "qrCodeTask",
      8 * 1024,
      NULL,
      4,
      &qrTaskHandle,
      1
    );

    Serial.println("QRCode scanner task created.");
    Serial.println("Open:");
    Serial.println("http://192.168.4.50/");
    Serial.flush();
  }
}

// ================= Loop =================
void loop() {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi disconnected, reconnecting only...");
    connectWiFi();
  }

  if (restartPending && millis() >= restartAtMs) {
    Serial.println("Restarting...");
    Serial.flush();
    delay(100);
    ESP.restart();
  }

  delay(20);
}