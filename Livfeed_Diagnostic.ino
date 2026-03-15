#include "esp_camera.h"
#include <Arduino_GFX_Library.h>

// --- 1. DISPLAY PINS ---
#define SCK_PIN 1
#define MOSI_PIN 2
#define CS_PIN 42
#define DC_PIN 41
#define RST_PIN 40

// --- 2. CAMERA PINS (ESP32-S3) ---
#define XCLK_GPIO_NUM 15
#define SIOD_GPIO_NUM 4
#define SIOC_GPIO_NUM 5
#define Y9_GPIO_NUM 16
#define Y8_GPIO_NUM 17
#define Y7_GPIO_NUM 18
#define Y6_GPIO_NUM 12
#define Y5_GPIO_NUM 10
#define Y4_GPIO_NUM 8
#define Y3_GPIO_NUM 9
#define Y2_GPIO_NUM 11
#define VSYNC_GPIO_NUM 6
#define HREF_GPIO_NUM 7
#define PCLK_GPIO_NUM 13

Arduino_DataBus *bus = new Arduino_ESP32SPI(DC_PIN, CS_PIN, SCK_PIN, MOSI_PIN);
Arduino_GFX *gfx = new Arduino_ILI9341(bus, RST_PIN, 1 /* rotation */, false);

unsigned long lastMillis = 0;
int frameCount = 0;
int fps = 0;

// Structure for 10 resizable boxes
struct BBox {
  int minX, minY, maxX, maxY;
  bool active;
};

void setup() {
  Serial.begin(115200);
  pinMode(RST_PIN, OUTPUT);
  digitalWrite(RST_PIN, LOW); delay(100);
  digitalWrite(RST_PIN, HIGH); delay(100);
  
  gfx->begin(60000000); 
  gfx->invertDisplay(false); 
  gfx->fillScreen(0x0000);

  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM; config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM; config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM; config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM; config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM; config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM; config.pin_href = HREF_GPIO_NUM;
  config.pin_sscb_sda = SIOD_GPIO_NUM; config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = -1; config.pin_reset = -1;
  config.xclk_freq_hz = 12000000; 
  config.pixel_format = PIXFORMAT_RGB565;
  config.frame_size = FRAMESIZE_QVGA; 
  config.fb_count = 2; 
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.grab_mode = CAMERA_GRAB_LATEST;

  esp_camera_init(&config);
  sensor_t * s = esp_camera_sensor_get();
  s->set_whitebal(s, 1);
  s->set_contrast(s, 1); // Slight boost to help distinguish lesions from green
}

void loop() {
  camera_fb_t *fb = esp_camera_fb_get();
  if (fb) {
    // 1. FAST BYTE SWAP
    uint32_t *p32 = (uint32_t *)fb->buf;
    size_t total32 = (fb->width * fb->height) / 2;
    while (total32--) {
        uint32_t p = *p32;
        *p32++ = ((p & 0xFF00FF00) >> 8) | ((p & 0x00FF00FF) << 8);
    }

    uint16_t *pixels = (uint16_t *)fb->buf;
    int infectedHits = 0;
    BBox boxes[10];
    for(int i=0; i<10; i++) boxes[i].active = false;

    // 2. RENDER FEED
    gfx->draw16bitRGBBitmap(0, 0, pixels, 320, 240);

    // 3. SCANNING & CONTRAST-AWARE LOGIC
    for (int y = 40; y < 220; y += 8) {
      for (int x = 40; x < 280; x += 8) {
        uint16_t pixel = pixels[y * 320 + x];
        
        // Convert to Normalized RGB
        float r = ((pixel >> 11) & 0x1F) / 31.0;
        float g = ((pixel >> 5) & 0x3F) / 63.0;
        float b = (pixel & 0x1F) / 31.0;

        // RGB to HSV Math
        float maxVal = max(r, max(g, b));
        float minVal = min(r, min(g, b));
        float delta = maxVal - minVal;
        float h = 0;
        if (delta > 0) {
          if (maxVal == r) h = 60 * fmod(((g - b) / delta), 6);
          else if (maxVal == g) h = 60 * (((b - r) / delta) + 2);
          else h = 60 * (((r - g) / delta) + 4);
        }
        if (h < 0) h += 360;
        float s = (maxVal == 0) ? 0 : (delta / maxVal) * 255;
        float v = maxVal * 255;

        // --- CALIBRATED TRIGGER ---
        // Your Python Hue: 10-30. 
        // We accept s >= 20 to catch the white/pale lesions caused by high contrast.
        bool isBlight = (h >= 10 && h <= 35 && s >= 20 && v >= 40);
        bool isPaleBlight = (h >= 10 && h <= 45 && s < 20 && v > 170); // High contrast "White" spots

        if (isBlight || isPaleBlight) { 
          infectedHits++;
          bool placed = false;
          // Clustering into 10 boxes
          for(int i=0; i<10; i++) {
            if(boxes[i].active && abs(x - (boxes[i].minX + boxes[i].maxX)/2) < 55 && abs(y - (boxes[i].minY + boxes[i].maxY)/2) < 55) {
                if(x < boxes[i].minX) boxes[i].minX = x; if(x > boxes[i].maxX) boxes[i].maxX = x;
                if(y < boxes[i].minY) boxes[i].minY = y; if(y > boxes[i].maxY) boxes[i].maxY = y;
                placed = true; break;
            }
          }
          if(!placed) {
            for(int i=0; i<10; i++) {
              if(!boxes[i].active) {
                boxes[i].minX = x; boxes[i].maxX = x; boxes[i].minY = y; boxes[i].maxY = y;
                boxes[i].active = true; break;
              }
            }
          }
        }
      }
    }

    // 4. DRAW DYNAMIC BOXES
    for(int i=0; i<10; i++) {
      if(boxes[i].active) {
        gfx->drawRect(boxes[i].minX - 4, boxes[i].minY - 4, (boxes[i].maxX - boxes[i].minX) + 8, (boxes[i].maxY - boxes[i].minY) + 8, 0xF800);
      }
    }

    // 5. CALIBRATED PERCENTAGE MATH
    // Multiplier increased to 180.0 to compensate for visual contrast loss
    float percent = ((float)infectedHits * 180.0 / (320 * 240)) * 100.0;
    if (percent > 100.0) percent = 100.0;

    // 6. UI OVERLAY
    gfx->fillRect(0, 0, 160, 65, 0x0000); 
    
    uint16_t statColor;
    String status;
    if (percent < 2.0) { status = "HEALTHY"; statColor = 0x07E0; }
    else if (percent < 10.0) { status = "EARLY WARNING"; statColor = 0xFFE0; }
    else if (percent < 25.0) { status = "INFECTED"; statColor = 0xFD20; }
    else { status = "SEVERE"; statColor = 0xF800; }

    gfx->setTextColor(statColor); gfx->setCursor(5, 8); gfx->print("STAT: " + status);
    gfx->setTextColor(0xFFFF); gfx->setCursor(5, 28); gfx->print("AREA: " + String(percent, 2) + "%");
    
    frameCount++; 
    if (millis() - lastMillis >= 1000) { fps = frameCount; frameCount = 0; lastMillis = millis(); }
    gfx->setCursor(5, 48); gfx->print("FPS: " + String(fps));
    
    esp_camera_fb_return(fb);
  }
}