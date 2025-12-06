#include "esp_camera.h"
#include <WiFi.h>
#include <WebServer.h>

//===== WiFi thông tin =====
const char* ssid = "Spotdog";
const char* password = "123456789";

//===== UART2 Configuration =====
HardwareSerial mySerial(2);
#define UART2_RX 02
#define UART2_TX 14

//===== Chân kết nối camera cho board AI Thinker =====
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

WebServer server(80);

//===== Biến global cho camera stream =====
WiFiClient streamClient;
volatile bool isStreaming = false;
SemaphoreHandle_t streamMutex;

void startCameraServer();

//===== Task stream camera (chạy trên Core 0) =====
void streamTask(void *pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(50); // 20fps
  
  while(true) {
    if(xSemaphoreTake(streamMutex, portMAX_DELAY)) {
      if(isStreaming && streamClient.connected()) {
        camera_fb_t * fb = esp_camera_fb_get();
        if(fb) {
          String header = "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + 
                         String(fb->len) + "\r\n\r\n";
          
          streamClient.print(header);
          streamClient.write(fb->buf, fb->len);
          streamClient.print("\r\n");
          
          esp_camera_fb_return(fb);
        }
      } else {
        isStreaming = false;
      }
      xSemaphoreGive(streamMutex);
    }
    
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

void setup() {
  Serial.begin(9600);
  Serial.setDebugOutput(true);
  Serial.println();
  Serial.println("ESP32-CAM Robot Dog Starting...");

  mySerial.begin(115200, SERIAL_8N1, UART2_RX, UART2_TX);
  Serial.println("UART2 initialized on RX=GPIO2, TX=GPIO14");

  // Tạo mutex cho stream
  streamMutex = xSemaphoreCreateMutex();

  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  
  if(psramFound()){
    Serial.println("PSRAM found!");
    config.frame_size = FRAMESIZE_SVGA;
    config.jpeg_quality = 10;
    config.fb_count = 2;
  } else {
    Serial.println("PSRAM not found!");
    config.frame_size = FRAMESIZE_SVGA;
    config.jpeg_quality = 12;
    config.fb_count = 1;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init FAILED with error 0x%x\n", err);
    return;
  }
  Serial.println("Camera initialized successfully!");

  // Tạo task stream trên Core 0
  xTaskCreatePinnedToCore(
    streamTask,
    "CameraStream",
    4096,
    NULL,
    1,
    NULL,
    0  // Core 0
  );
  Serial.println("Camera stream task created on Core 0");

  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    Serial.print(".");
    delay(500);
  }
  Serial.println();
  Serial.println("WiFi connected!");
  Serial.print("ESP32-CAM IP Address: ");
  Serial.println(WiFi.localIP());

  startCameraServer();
  Serial.println("Setup complete!");
}

void loop() {
  server.handleClient();
  delay(1);
}

void startCameraServer() {
  server.on("/", []() {
    String html = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0, user-scalable=no">
    <title>Robot Dog Control - Hoang Cong Khuong</title>
    <style>
        @import url('https://fonts.googleapis.com/css2?family=Orbitron:wght@400;700;900&display=swap');

        * {
            margin: 0;
            padding: 0;
            box-sizing: border-box;
            -webkit-tap-highlight-color: transparent;
        }

        html, body {
            width: 100%;
            height: 100%;
            overflow: hidden;
        }

        body {
            font-family: 'Orbitron', sans-serif;
            background: #0a0e27;
            display: flex;
            flex-direction: column;
            position: relative;
        }

        body::before {
            content: '';
            position: fixed;
            top: 0;
            left: 0;
            width: 100%;
            height: 100%;
            background: 
                radial-gradient(circle at 20% 50%, rgba(120, 119, 198, 0.3) 0%, transparent 50%),
                radial-gradient(circle at 80% 80%, rgba(88, 86, 214, 0.3) 0%, transparent 50%),
                radial-gradient(circle at 40% 20%, rgba(255, 0, 150, 0.2) 0%, transparent 50%);
            z-index: 0;
            animation: gradientShift 15s ease infinite;
        }

        @keyframes gradientShift {
            0%, 100% { opacity: 1; transform: scale(1); }
            50% { opacity: 0.8; transform: scale(1.1); }
        }

        .header {
            text-align: center;
            padding: 15px 0;
            animation: fadeInDown 1s ease;
            position: relative;
            z-index: 1;
        }

        .header h1 {
            font-size: 2em;
            background: linear-gradient(45deg, #ff006e, #8338ec, #3a86ff, #06ffa5);
            background-size: 300% 300%;
            -webkit-background-clip: text;
            -webkit-text-fill-color: transparent;
            background-clip: text;
            animation: gradientText 5s ease infinite;
            font-weight: 900;
            letter-spacing: 4px;
            filter: drop-shadow(0 0 10px rgba(131, 56, 236, 0.6));
        }

        @keyframes gradientText {
            0%, 100% { background-position: 0% 50%; }
            50% { background-position: 100% 50%; }
        }

        .header .subtitle {
            font-size: 0.9em;
            background: linear-gradient(90deg, #06ffa5, #3a86ff);
            -webkit-background-clip: text;
            -webkit-text-fill-color: transparent;
            background-clip: text;
            margin-top: 5px;
            font-weight: 700;
            letter-spacing: 3px;
        }

        .main-container {
            display: flex;
            flex: 1;
            gap: 15px;
            padding: 0 15px 15px 15px;
            animation: fadeInUp 1s ease;
            position: relative;
            z-index: 1;
            overflow: hidden;
        }

        .control-panel {
            background: rgba(255, 255, 255, 0.05);
            backdrop-filter: blur(20px);
            border-radius: 20px;
            padding: 20px;
            box-shadow: 
                0 8px 32px rgba(0, 0, 0, 0.4),
                inset 0 0 20px rgba(255, 255, 255, 0.05),
                0 0 40px rgba(131, 56, 236, 0.2);
            border: 2px solid rgba(255, 255, 255, 0.1);
            display: flex;
            flex-direction: column;
            align-items: center;
            justify-content: center;
        }

        .side-panel {
            width: 250px;
            flex-shrink: 0;
        }

        .direction-control {
            display: grid;
            grid-template-columns: repeat(3, 1fr);
            gap: 10px;
            width: 100%;
        }

        .dir-btn {
            width: 70px;
            height: 70px;
            border: none;
            border-radius: 15px;
            background: linear-gradient(135deg, rgba(58, 134, 255, 0.2), rgba(131, 56, 236, 0.2));
            backdrop-filter: blur(10px);
            border: 2px solid rgba(58, 134, 255, 0.3);
            color: #fff;
            font-size: 1.8em;
            cursor: pointer;
            transition: all 0.2s ease;
            position: relative;
            overflow: hidden;
            touch-action: manipulation;
        }

        .dir-btn::before {
            content: '';
            position: absolute;
            top: 50%;
            left: 50%;
            width: 0;
            height: 0;
            border-radius: 50%;
            background: rgba(255, 255, 255, 0.3);
            transform: translate(-50%, -50%);
            transition: width 0.4s, height 0.4s;
        }

        .dir-btn:active {
            transform: scale(0.9);
            background: linear-gradient(135deg, rgba(58, 134, 255, 0.5), rgba(131, 56, 236, 0.5));
            border-color: rgba(58, 134, 255, 0.8);
            box-shadow: 0 0 30px rgba(58, 134, 255, 0.6);
        }

        .dir-btn:active::before {
            width: 100%;
            height: 100%;
        }

        .dir-btn:nth-child(1) { grid-column: 2; }
        .dir-btn:nth-child(2) { grid-column: 1; grid-row: 2; }
        .dir-btn:nth-child(3) { grid-column: 3; grid-row: 2; }
        .dir-btn:nth-child(4) { grid-column: 2; grid-row: 3; }

        .camera-container {
            flex: 1;
            display: flex;
            flex-direction: column;
        }

        .camera-frame {
            width: 100%;
            height: 100%;
            background: linear-gradient(135deg, rgba(10, 14, 39, 0.8), rgba(30, 30, 60, 0.6));
            border-radius: 20px;
            display: flex;
            align-items: center;
            justify-content: center;
            position: relative;
            overflow: hidden;
            border: 3px solid rgba(255, 0, 110, 0.3);
            box-shadow: 
                0 0 40px rgba(255, 0, 110, 0.3),
                inset 0 0 30px rgba(0, 0, 0, 0.5);
        }

        .camera-frame img {
            width: 100%;
            height: 100%;
            object-fit: contain;
        }

        .stream-info {
            position: absolute;
            top: 15px;
            left: 15px;
            background: rgba(0, 0, 0, 0.7);
            padding: 8px 15px;
            border-radius: 10px;
            color: #06ffa5;
            font-size: 0.75em;
            border: 1px solid rgba(6, 255, 165, 0.3);
            z-index: 10;
        }

        .action-control {
            display: flex;
            flex-direction: column;
            gap: 20px;
            width: 100%;
        }

        .action-btn {
            padding: 25px;
            border: none;
            border-radius: 15px;
            background: linear-gradient(135deg, rgba(255, 0, 110, 0.3), rgba(131, 56, 236, 0.3));
            backdrop-filter: blur(10px);
            border: 2px solid rgba(255, 0, 110, 0.4);
            color: #fff;
            font-size: 1.1em;
            font-weight: 700;
            cursor: pointer;
            transition: all 0.2s ease;
            text-transform: uppercase;
            letter-spacing: 2px;
            font-family: 'Orbitron', sans-serif;
            position: relative;
            overflow: hidden;
            touch-action: manipulation;
        }

        .action-btn:active {
            transform: scale(0.95);
            background: linear-gradient(135deg, rgba(255, 0, 110, 0.5), rgba(131, 56, 236, 0.5));
            border-color: rgba(255, 0, 110, 0.8);
            box-shadow: 
                0 10px 40px rgba(255, 0, 110, 0.4),
                0 0 30px rgba(131, 56, 236, 0.4);
        }

        .action-btn.standup { 
            border-color: rgba(6, 255, 165, 0.4);
            background: linear-gradient(135deg, rgba(6, 255, 165, 0.3), rgba(58, 134, 255, 0.3));
        }

        .action-btn.standup:active {
            background: linear-gradient(135deg, rgba(6, 255, 165, 0.5), rgba(58, 134, 255, 0.5));
            border-color: rgba(6, 255, 165, 0.8);
            box-shadow: 
                0 10px 40px rgba(6, 255, 165, 0.4),
                0 0 30px rgba(58, 134, 255, 0.4);
        }

        .action-btn.sitdown { 
            border-color: rgba(255, 200, 0, 0.4);
            background: linear-gradient(135deg, rgba(255, 200, 0, 0.3), rgba(255, 0, 110, 0.3));
        }

        .action-btn.sitdown:active {
            background: linear-gradient(135deg, rgba(255, 200, 0, 0.5), rgba(255, 0, 110, 0.5));
            border-color: rgba(255, 200, 0, 0.8);
            box-shadow: 
                0 10px 40px rgba(255, 200, 0, 0.4),
                0 0 30px rgba(255, 0, 110, 0.4);
        }

        .status-bar {
            position: fixed;
            bottom: 10px;
            right: 10px;
            background: rgba(0, 0, 0, 0.8);
            backdrop-filter: blur(10px);
            padding: 8px 15px;
            border-radius: 30px;
            border: 2px solid rgba(6, 255, 165, 0.3);
            display: flex;
            align-items: center;
            gap: 10px;
            z-index: 100;
        }

        .status-indicator {
            width: 10px;
            height: 10px;
            border-radius: 50%;
            background: #06ffa5;
            box-shadow: 0 0 20px #06ffa5;
            animation: pulse 2s ease infinite;
        }

        @keyframes pulse {
            0%, 100% { opacity: 1; transform: scale(1); }
            50% { opacity: 0.6; transform: scale(1.2); }
        }

        .status-text {
            color: #06ffa5;
            font-size: 0.8em;
            font-weight: 700;
        }

        @keyframes fadeInDown {
            from {
                opacity: 0;
                transform: translateY(-30px);
            }
            to {
                opacity: 1;
                transform: translateY(0);
            }
        }

        @keyframes fadeInUp {
            from {
                opacity: 0;
                transform: translateY(30px);
            }
            to {
                opacity: 1;
                transform: translateY(0);
            }
        }

        @media (max-height: 600px) {
            .header h1 {
                font-size: 1.5em;
            }
            .header .subtitle {
                font-size: 0.7em;
            }
            .dir-btn {
                width: 60px;
                height: 60px;
                font-size: 1.5em;
            }
            .action-btn {
                padding: 18px;
                font-size: 0.95em;
            }
        }
    </style>
</head>
<body>
    <div class="header">
        <h1>ROBOT DOG</h1>
        <div class="subtitle">Hoang Cong Khuong</div>
    </div>

    <div class="main-container">
        <div class="control-panel side-panel">
            <div class="direction-control">
                <button class="dir-btn" id="btn-up">▲</button>
                <button class="dir-btn" id="btn-left">◀</button>
                <button class="dir-btn" id="btn-right">▶</button>
                <button class="dir-btn" id="btn-down">▼</button>
            </div>
        </div>

        <div class="camera-container control-panel">
            <div class="camera-frame">
                <div class="stream-info">ESP32 CAM LIVE</div>
                <img src="/stream" alt="Camera Stream">
            </div>
        </div>

        <div class="control-panel side-panel">
            <div class="action-control">
                <button class="action-btn standup" id="btn-standup">STAND UP</button>
                <button class="action-btn sitdown" id="btn-sitdown">SIT DOWN</button>
            </div>
        </div>
    </div>

    <div class="status-bar">
        <div class="status-indicator"></div>
        <div class="status-text">ONLINE</div>
    </div>

    <script>
        function sendCommand(cmd) {
            fetch('/command?cmd=' + cmd)
                .then(response => response.json())
                .then(data => console.log('Command sent:', data))
                .catch(error => console.error('Error:', error));
        }

        document.body.addEventListener('touchmove', function(e) {
            if (e.target.closest('.camera-frame')) return;
            e.preventDefault();
        }, { passive: false });

        document.getElementById('btn-up').addEventListener('touchstart', (e) => {
            e.preventDefault();
            sendCommand('F');
        });

        document.getElementById('btn-down').addEventListener('touchstart', (e) => {
            e.preventDefault();
            sendCommand('B');
        });

        document.getElementById('btn-left').addEventListener('touchstart', (e) => {
            e.preventDefault();
            sendCommand('L');
        });

        document.getElementById('btn-right').addEventListener('touchstart', (e) => {
            e.preventDefault();
            sendCommand('R');
        });

        document.getElementById('btn-standup').addEventListener('touchstart', (e) => {
            e.preventDefault();
            sendCommand('U');
        });

        document.getElementById('btn-sitdown').addEventListener('touchstart', (e) => {
            e.preventDefault();
            sendCommand('D');
        });

        ['btn-up', 'btn-down', 'btn-left', 'btn-right', 'btn-standup', 'btn-sitdown'].forEach(id => {
            document.getElementById(id).addEventListener('click', function(e) {
                e.preventDefault();
                this.dispatchEvent(new Event('touchstart'));
            });
        });
    </script>
</body>
</html>
)rawliteral";
    
    server.send(200, "text/html", html);
  });

  // Stream endpoint
  server.on("/stream", HTTP_GET, []() {
    if(xSemaphoreTake(streamMutex, pdMS_TO_TICKS(100))) {
      streamClient = server.client();
      String response = "HTTP/1.1 200 OK\r\n";
      response += "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n\r\n";
      streamClient.print(response);
      isStreaming = true;
      xSemaphoreGive(streamMutex);
      Serial.println("Stream started");
    }
  });
  
  // Command endpoint
  server.on("/command", HTTP_GET, []() {
    if (server.hasArg("cmd")) {
      String cmd = server.arg("cmd");
      
      // Gửi lệnh qua UART2: chỉ gửi ký tự đầu (không kèm newline)
      if (cmd.length() > 0) {
        mySerial.write(cmd.charAt(0));
        Serial.print("UART2 sent: ");
        Serial.println(cmd);
      }
      
      // Phản hồi JSON
      String response = "{\"status\":\"ok\",\"command\":\"" + cmd + "\"}";
      server.send(200, "application/json", response);
    } else {
      server.send(400, "application/json", "{\"status\":\"error\",\"message\":\"No command\"}");
    }
  });
  
  server.begin();
  Serial.println("WebServer started with FreeRTOS!");
  Serial.print("Open browser: http://");
  Serial.println(WiFi.localIP());
}