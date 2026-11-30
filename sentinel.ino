#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <WiFi.h>
#include <esp_wifi.h>

#define TFT_CS   8   
#define TFT_DC   17  
#define TFT_RST  18  
#define TFT_MOSI 16  
#define TFT_SCLK 15  
#define TFT_MISO -1  

#define RF_PIN         1   
#define BUZZER_PIN     5   
#define LED_PIN        6   
#define BTN_MODE_PIN   7   
#define BTN_THRESH_PIN 4   

#define CYBER_BLACK    0x0000
#define CYBER_PANEL    0x0841  
#define CYBER_GRID     0x2104  
#define CYBER_CYAN     0x07FF  
#define CYBER_WHITE    0xFFFF  
#define CYBER_ALERT    0xF800  
#define CYBER_MUTED    0x528A  
#define CYBER_ORANGE   0xFD20  

SPIClass hspi = SPIClass(HSPI);
Adafruit_ILI9341 tft = Adafruit_ILI9341(&hspi, TFT_DC, TFT_CS, TFT_RST);

const int screenWidth = 240;
const int screenHeight = 320;

unsigned long lastSensorMicros = 0;
const unsigned long sensorIntervalMicros = 500; 

unsigned long lastDisplayMicros = 0;
const unsigned long displayIntervalMicros = 20000; 

int uiMode =          0;             
int latchingToggleState = 0; 

int modeBtnState = HIGH;
int lastModeReading = HIGH;
unsigned long modeDebounceTime = 0;

int threshBtnState = HIGH;
int lastThreshReading = HIGH;
unsigned long threshDebounceTime = 0;
unsigned long threshPressStartTime = 0;
const unsigned long debounceDelay = 40;
const unsigned long longPressThreshold = 600; 

unsigned long comboPressStartTime = 0;
bool comboHandled = false;
const unsigned long comboHoldThreshold = 1000; 

int burstCounter = 0;
int requiredBursts = 2;         
float burstThreshold = 1.125f;        

unsigned long alertTriggerMicros = 0;
const unsigned long alertDurationMicros = 3000000UL; 
bool alertActiveState = false;

float peakLowestVoltage = 3.3f;
bool lastRenderedAlertState = false;
int lastDrawnBarWidth = -1;
unsigned int totalSpikeCount = 0; 
bool spikeCountIncremented = false; 

const int scopeWidth = 180;
float scopeHistory[scopeWidth];
int scopeIndex = 0;

unsigned long lastAudioClickMillis = 0;

int detectedMacCount = 0;
int lastDetectedRssi = -999;
const int targetRssiThreshold = -48; 

void wifiPacketCallback(void* buf, wifi_promiscuous_pkt_type_t type);

void setup() {
  Serial.begin(230400);
  delay(200);

  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  pinMode(BTN_MODE_PIN, INPUT_PULLUP);
  pinMode(BTN_THRESH_PIN, INPUT_PULLUP);
  
  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(LED_PIN, LOW);

  analogSetAttenuation(ADC_11db);

  for(int i = 0; i < scopeWidth; i++) {
    scopeHistory[i] = 3.3f;
  }

  hspi.begin(TFT_SCLK, TFT_MISO, TFT_MOSI, TFT_CS);
  tft.begin();
  tft.setRotation(0); 
  tft.fillScreen(CYBER_BLACK);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_promiscuous_rx_cb(&wifiPacketCallback);

  runStartupAnimation();
  drawDashboardLayout();
}

void wifiPacketCallback(void* buf, wifi_promiscuous_pkt_type_t type) {
  if (uiMode != 4) return; 

  wifi_promiscuous_pkt_t *pkt = (wifi_promiscuous_pkt_t*)buf;
  int rssi = pkt->rx_ctrl.rssi;

  if (rssi >= targetRssiThreshold) {
    lastDetectedRssi = rssi;
    detectedMacCount++;
    
    alertTriggerMicros = micros();
    alertActiveState = true;
  }
}

void loop() {
  unsigned long currentMicros = micros();
  unsigned long currentMillis = millis();
  float voltage = 0.0f;
  int rawAdc = 0;

  int modeReading = digitalRead(BTN_MODE_PIN);
  int threshReading = digitalRead(BTN_THRESH_PIN);

  if (modeReading == LOW && threshReading == LOW) {
    if (comboPressStartTime == 0) {
      comboPressStartTime = currentMillis;
      comboHandled = false;
    } else if (!comboHandled && (currentMillis - comboPressStartTime >= comboHoldThreshold)) {
      requiredBursts = (requiredBursts % 5) + 1;
      comboHandled = true;

      tft.fillScreen(CYBER_BLACK);
      drawHudFrame(false);
      tft.fillRoundRect(20, 110, 200, 100, 6, CYBER_PANEL);
      tft.setTextColor(CYBER_ORANGE, CYBER_PANEL);
      tft.setTextSize(2);
      tft.setCursor(40, 128);
      tft.print("BURST FILTER");
      tft.setTextColor(CYBER_WHITE, CYBER_PANEL);
      tft.setTextSize(3);
      tft.setCursor(80, 160);
      tft.print("-> ");
      tft.print(requiredBursts);
      delay(900);

      tft.fillScreen(CYBER_BLACK);
      drawDashboardLayout();
      lastRenderedAlertState = !alertActiveState;
      lastDrawnBarWidth = -1;
    }
    lastModeReading = modeReading;
    lastThreshReading = threshReading;
  } else {
    comboPressStartTime = 0;
    comboHandled = false;

    if (modeReading != lastModeReading) {
      modeDebounceTime = currentMillis;
    }
    if ((currentMillis - modeDebounceTime) > debounceDelay) {
      if (modeReading != modeBtnState) {
        modeBtnState = modeReading;
        if (modeBtnState == LOW) {
          latchingToggleState = (latchingToggleState + 1) % 5; 
          uiMode = latchingToggleState;
          
          tft.fillScreen(CYBER_BLACK);
          drawDashboardLayout();
          lastRenderedAlertState = !alertActiveState; 
          lastDrawnBarWidth = -1;
        }
      }
    }
    lastModeReading = modeReading;

    if (threshReading != lastThreshReading) {
      threshDebounceTime = currentMillis;
    }
    if ((currentMillis - threshDebounceTime) > debounceDelay) {
      if (threshReading != threshBtnState) {
        threshBtnState = threshReading;
        
        if (threshBtnState == LOW) {
          threshPressStartTime = currentMillis;
        } else {
          unsigned long pressDuration = currentMillis - threshPressStartTime;
          
          if (pressDuration < longPressThreshold) {
            burstThreshold += 0.025f;
            if (burstThreshold > 2.500f) burstThreshold = 0.800f; 
          } else {
            burstThreshold -= 0.100f;
            if (burstThreshold < 0.800f) burstThreshold = 2.500f; 
          }
          
          totalSpikeCount = 0;
          peakLowestVoltage = 3.3f;

          tft.fillScreen(CYBER_BLACK);
          drawDashboardLayout();
          lastRenderedAlertState = !alertActiveState;
          lastDrawnBarWidth = -1;
        }
      }
    }
    lastThreshReading = threshReading;
  }

  if (uiMode != 4 && (currentMicros - lastSensorMicros >= sensorIntervalMicros)) {
    lastSensorMicros = currentMicros;

    rawAdc = analogRead(RF_PIN);
    voltage = rawAdc * (3.3f / 4095.0f);
    
    bool burstConfirmed = updateBurstCounter(voltage);
    manageAlertTimer(burstConfirmed, currentMicros);

    if (alertActiveState) {
      if (!spikeCountIncremented) {
        totalSpikeCount++;
        spikeCountIncremented = true;
      }
    } else {
      spikeCountIncremented = false; 
    }

    if (voltage <= burstThreshold) {
      if (voltage < peakLowestVoltage) {
        peakLowestVoltage = voltage;
      }
    } else if (!alertActiveState) {
      peakLowestVoltage = 3.3f; 
    }
  } else if (uiMode == 4) {
    manageAlertTimer(false, currentMicros);
  }

  if (uiMode == 3) {
    handleAudioClicker(voltage, currentMillis);
  } else {
    updateAlertPeripherals(currentMillis);
  }

  if (currentMicros - lastDisplayMicros >= displayIntervalMicros) {
    lastDisplayMicros = currentMicros;

    if (uiMode != 4) {
      rawAdc = analogRead(RF_PIN);
      voltage = rawAdc * (3.3f / 4095.0f);
      
      scopeHistory[scopeIndex] = voltage;
      scopeIndex = (scopeIndex + 1) % scopeWidth;

      if (voltage >= 0.0f && voltage <= 3.3f) {
        updateDashboardUI(rawAdc, voltage);
      }
    } else {
      updateDashboardUI(0, 0.0f);
    }
  }
}

bool updateBurstCounter(float voltage) {
  if (voltage <= burstThreshold) {
    burstCounter++;
    if (burstCounter > requiredBursts) {
      burstCounter = requiredBursts; 
    }
  } else {
    if (burstCounter > 0) {
      burstCounter--;
    }
  }
  return (burstCounter >= requiredBursts);
}

void manageAlertTimer(bool burstConfirmed, unsigned long currentMicros) {
  if (burstConfirmed) {
    alertTriggerMicros = currentMicros;
    alertActiveState = true;
  }

  if (alertActiveState && (currentMicros - alertTriggerMicros >= alertDurationMicros)) {
    alertActiveState = false;
  }
}

void updateAlertPeripherals(unsigned long currentMillis) {
  if (alertActiveState) {
    digitalWrite(LED_PIN, HIGH);

    static unsigned long buzzerTimer = 0;
    static bool buzzerOn = false;

    if (!buzzerOn && (currentMillis - buzzerTimer >= 1200)) {
      buzzerTimer = currentMillis;
      digitalWrite(BUZZER_PIN, HIGH);
      buzzerOn = true;
    } else if (buzzerOn && (currentMillis - buzzerTimer >= 100)) {
      digitalWrite(BUZZER_PIN, LOW);
      buzzerOn = false;
    }
  } else {
    digitalWrite(LED_PIN, LOW);
    digitalWrite(BUZZER_PIN, LOW);
  }
}

void handleAudioClicker(float voltage, unsigned long currentMillis) {
  float signalDelta = 3.3f - voltage;
  if (signalDelta < 0.0f) signalDelta = 0.0f;

  unsigned long clickInterval = 450;
  if (voltage <= burstThreshold) {
    clickInterval = 15; 
    digitalWrite(LED_PIN, HIGH);
  } else {
    digitalWrite(LED_PIN, LOW);
    clickInterval = (unsigned long)(450 - (signalDelta * 180.0f));
    if (clickInterval < 25) clickInterval = 25;
    if (clickInterval > 500) clickInterval = 500;
  }

  if (currentMillis - lastAudioClickMillis >= clickInterval) {
    lastAudioClickMillis = currentMillis;
    digitalWrite(BUZZER_PIN, HIGH);
    delayMicroseconds(600); 
    digitalWrite(BUZZER_PIN, LOW);
  }
}

void runStartupAnimation() {
  tft.fillScreen(CYBER_BLACK);
  
  tft.setTextColor(CYBER_CYAN, CYBER_BLACK);
  tft.setTextSize(3);
  tft.setCursor(45, 95);
  tft.print("SENTINEL");
  
  tft.setTextSize(1);
  tft.setTextColor(CYBER_MUTED, CYBER_BLACK);
  tft.setCursor(75, 135);
  tft.print("INITIALIZING...");

  unsigned long startAnim = millis();
  float phase = 0.0f;
  while (millis() - startAnim < 1200) {
    tft.fillRect(16, 170, 208, 60, CYBER_BLACK);
    tft.drawRect(16, 170, 208, 60, CYBER_PANEL);

    for (int x = 18; x < 222; x++) {
      int y1 = 200 + (int)(18.0f * sin(((x + phase) * 0.08f)));
      int y2 = 200 + (int)(18.0f * sin(((x + 1 + phase) * 0.08f)));
      tft.drawLine(x, y1, x + 1, y2, CYBER_CYAN);
    }
    
    phase += 0.4f;
    delay(15);
  }

  tft.fillScreen(CYBER_BLACK);
}

void drawHudFrame(bool alert) {
  uint16_t frameColor = alert ? CYBER_ALERT : CYBER_MUTED;
  uint16_t reticleColor = alert ? CYBER_ALERT : CYBER_CYAN;

  tft.drawRect(4, 4, screenWidth - 8, screenHeight - 8, frameColor); 
  tft.drawRect(6, 6, screenWidth - 12, screenHeight - 12, CYBER_GRID);

  tft.drawFastHLine(4, 4, 12, reticleColor); 
  tft.drawFastVLine(4, 4, 12, reticleColor);
  
  tft.drawFastHLine(screenWidth - 16, 4, 12, reticleColor); 
  tft.drawFastVLine(screenWidth - 5, 4, 12, reticleColor);
  
  tft.drawFastHLine(4, screenHeight - 5, 12, reticleColor); 
  tft.drawFastVLine(4, screenHeight - 16, 12, reticleColor);
  
  tft.drawFastHLine(screenWidth - 16, screenHeight - 5, 12, reticleColor); 
  tft.drawFastVLine(screenWidth - 5, screenHeight - 16, 12, reticleColor);
}

void drawDashboardLayout() {
  drawHudFrame(alertActiveState);

  tft.fillRoundRect(10, 10, screenWidth - 20, 26, 3, CYBER_PANEL); 
  tft.setTextColor(CYBER_CYAN);
  tft.setTextSize(1);
  tft.setCursor(16, 19);
  
  if (uiMode == 0) {
    tft.print("SENTINEL // [STANDARD]");
  } else if (uiMode == 1) {
    tft.print("SENTINEL // [ENGINEERING]");
  } else if (uiMode == 2) {
    tft.print("SENTINEL // [SPECTRUM SCOPE]");
  } else if (uiMode == 3) {
    tft.print("SENTINEL // [PULSE CLICKER]");
  } else {
    tft.print("SENTINEL // [WIFI PROXIMITY]");
  }

  tft.drawFastHLine(10, 40, screenWidth - 20, CYBER_MUTED);

  if (uiMode == 0) {
    tft.drawRoundRect(12, 48, 216, 70, 4, CYBER_PANEL);
    tft.setTextColor(CYBER_CYAN);
    tft.setTextSize(1);
    tft.setCursor(20, 58);
    tft.print("RF POWER LEVEL");

    int threshX = 20 + (int)((burstThreshold / 3.3f) * 200.0f);
    if (threshX > 218) threshX = 218; 
    tft.fillRect(threshX - 1, 78, 3, 32, CYBER_ORANGE); 

    tft.drawRoundRect(12, 126, 216, 78, 4, CYBER_PANEL);
    tft.setTextColor(CYBER_MUTED);
    tft.setCursor(20, 136);
    tft.print("LIVE SENSOR VOLTAGE");

    tft.drawRoundRect(12, 212, 216, 48, 4, CYBER_PANEL);
    tft.setTextColor(CYBER_MUTED);
    tft.setCursor(20, 220);
    tft.print("STATUS MATRIX");
    
  } else if (uiMode == 1) {
    tft.drawRoundRect(12, 48, screenWidth - 24, 64, 4, CYBER_PANEL);
    tft.drawRoundRect(12, 116, screenWidth - 24, 64, 4, CYBER_PANEL);
    tft.drawRoundRect(12, 184, screenWidth - 24, 80, 4, CYBER_PANEL);

    tft.setTextColor(CYBER_MUTED);
    tft.setCursor(20, 56);
    tft.print("LIVE VOLTAGE (V):");

    tft.setCursor(20, 124);
    tft.print("PEAK DROP HOLD (V):");

    tft.setCursor(20, 192);
    tft.print("ACTIVE THRESHOLD & FILTER:");

    tft.setTextColor(CYBER_CYAN);
    tft.setCursor(14, 292);
    tft.print("BTN2: +0.025V / LONG: -0.100V");

  } else if (uiMode == 2) {
    tft.drawRoundRect(12, 48, 216, 130, 4, CYBER_PANEL);
    tft.setTextColor(CYBER_CYAN);
    tft.setTextSize(1);
    tft.setCursor(20, 56);
    tft.print("REAL-TIME SPECTRUM SCOPE");

    tft.drawRoundRect(12, 188, 216, 78, 4, CYBER_PANEL);
    tft.setTextColor(CYBER_MUTED);
    tft.setCursor(20, 196);
    tft.print("FORENSIC SPIKE COUNTER");

    tft.setTextColor(CYBER_CYAN);
    tft.setCursor(14, 292);
    tft.print("HUD ACTIVE // AUTO-RESET");

  } else if (uiMode == 3) {
    tft.drawRoundRect(12, 48, 216, 110, 4, CYBER_PANEL);
    tft.setTextColor(CYBER_CYAN);
    tft.setTextSize(1);
    tft.setCursor(20, 56);
    tft.print("ACOUSTIC SIGNAL DETECTOR");

    tft.drawRoundRect(12, 168, 216, 98, 4, CYBER_PANEL);
    tft.setTextColor(CYBER_MUTED);
    tft.setCursor(20, 176);
    tft.print("PULSE FREQUENCY METRIC");

    tft.setTextColor(CYBER_CYAN);
    tft.setCursor(14, 292);
    tft.print("ACOUSTIC PULSE TRACKER");
  } else {
    tft.drawRoundRect(12, 48, 216, 110, 4, CYBER_PANEL);
    tft.setTextColor(CYBER_CYAN);
    tft.setTextSize(1);
    tft.setCursor(20, 56);
    tft.print("2.4GHz PROXIMITY GATE");

    tft.drawRoundRect(12, 168, 216, 98, 4, CYBER_PANEL);
    tft.setTextColor(CYBER_MUTED);
    tft.setCursor(20, 176);
    tft.print("RSSI THRESHOLD METRICS");

    tft.setTextColor(CYBER_CYAN);
    tft.setCursor(14, 292);
    tft.print("MODE 4 // PROMISCUOUS SNIFFER");
  }
}

void updateDashboardUI(int rawAdc, float voltage) {
  if (alertActiveState != lastRenderedAlertState) {
    lastRenderedAlertState = alertActiveState;
    drawHudFrame(alertActiveState); 

    if (uiMode == 0 || uiMode == 4) {
      uint16_t badgeColor = alertActiveState ? CYBER_ALERT : CYBER_PANEL;
      tft.fillRoundRect(14, 234, 212, 22, 3, badgeColor);
      
      tft.setTextSize(1);
      tft.setTextColor(CYBER_WHITE);
      if (alertActiveState) {
        tft.setCursor(44, 241);
        tft.print(uiMode == 4 ? "! TARGET IN RANGE !" : "! RF SIGNAL DETECTED !");
      } else {
        tft.setCursor(102, 241);
        tft.print("NOMINAL");
      }
    }
  }

  if (uiMode == 0) {
    int barMaxWidth = 200;
    int currentBarWidth = (int)((voltage / 3.3f) * barMaxWidth);
    if (currentBarWidth > barMaxWidth) currentBarWidth = barMaxWidth;
    if (currentBarWidth < 0) currentBarWidth = 0;

    if (currentBarWidth != lastDrawnBarWidth) {
      lastDrawnBarWidth = currentBarWidth;
      tft.fillRect(20, 78, barMaxWidth, 28, CYBER_BLACK); 
      uint16_t barColor = (voltage <= burstThreshold) ? CYBER_ALERT : CYBER_CYAN; 
      tft.fillRect(20, 78, currentBarWidth, 28, barColor);
      
      int threshX = 20 + (int)((burstThreshold / 3.3f) * 200.0f);
      if (threshX > 218) threshX = 218;
      tft.fillRect(threshX - 1, 78, 3, 28, CYBER_ORANGE);
    }

    tft.setTextSize(3);
    tft.setTextColor(CYBER_CYAN, CYBER_BLACK);
    tft.setCursor(20, 158);
    tft.print(voltage, 3);
    tft.print(" V  ");

  } else if (uiMode == 1) {
    tft.setTextSize(2);
    tft.setTextColor(CYBER_CYAN, CYBER_BLACK);
    tft.setCursor(20, 78);
    tft.print(voltage, 4);
    tft.print(" V  ");

    tft.setTextColor(alertActiveState ? CYBER_ALERT : CYBER_WHITE, CYBER_BLACK);
    tft.setCursor(20, 146);
    tft.print(peakLowestVoltage, 4);
    tft.print(" V  ");

    tft.setTextSize(1);
    tft.setTextColor(CYBER_CYAN, CYBER_BLACK);
    tft.setCursor(20, 218);
    tft.print("THR: ");
    tft.print(burstThreshold, 3);
    tft.print("V");

    tft.setCursor(20, 240);
    tft.setTextColor(CYBER_ORANGE, CYBER_BLACK);
    tft.print("BURST FILTER: [ ");
    tft.print(requiredBursts);
    tft.print(" / 5 CHECKS ]");

  } else if (uiMode == 2) {
    tft.fillRect(16, 68, 208, 108, CYBER_BLACK);

    tft.drawFastHLine(16, 102, 208, CYBER_GRID);
    tft.drawFastHLine(16, 138, 208, CYBER_GRID);

    int scopeThreshY = 172 - (int)((burstThreshold / 3.3f) * 96.0f);
    if (scopeThreshY >= 68 && scopeThreshY <= 175) {
      tft.drawFastHLine(16, scopeThreshY, 208, CYBER_ORANGE);
      tft.drawFastHLine(16, scopeThreshY + 1, 208, CYBER_ORANGE);
    }

    for (int i = 0; i < scopeWidth - 1; i++) {
      int idx1 = (scopeIndex + i) % scopeWidth;
      int idx2 = (scopeIndex + i + 1) % scopeWidth;

      float v1 = scopeHistory[idx1];
      float v2 = scopeHistory[idx2];
      if (v1 > 3.3f) v1 = 3.3f; if (v1 < 0.0f) v1 = 0.0f;
      if (v2 > 3.3f) v2 = 3.3f; if (v2 < 0.0f) v2 = 0.0f;

      int py1 = 172 - (int)((v1 / 3.3f) * 96.0f);
      int py2 = 172 - (int)((v2 / 3.3f) * 96.0f);
      int px1 = 24 + i;
      int px2 = 25 + i;

      uint16_t traceColor = ((v1 <= burstThreshold) || (v2 <= burstThreshold)) ? CYBER_ALERT : CYBER_CYAN;
      tft.drawLine(px1, py1, px2, py2, traceColor);
    }

    tft.setTextSize(3);
    tft.setTextColor(alertActiveState ? CYBER_ALERT : CYBER_CYAN, CYBER_BLACK);
    tft.setCursor(20, 216);
    tft.print(totalSpikeCount);
    tft.print("   ");

    tft.setTextSize(1);
    tft.setTextColor(CYBER_WHITE, CYBER_BLACK);
    tft.setCursor(120, 228);
    tft.print("THR: ");
    tft.print(burstThreshold, 3);
    tft.print("V");

  } else if (uiMode == 3) {
    tft.fillRect(16, 70, 208, 84, CYBER_BLACK);
    tft.fillRect(16, 184, 208, 76, CYBER_BLACK);

    tft.setTextSize(2);
    tft.setTextColor(voltage <= burstThreshold ? CYBER_ALERT : CYBER_CYAN, CYBER_BLACK);
    tft.setCursor(20, 84);
    if (voltage <= burstThreshold) {
      tft.print("SIGNAL LOCKED");
    } else if (voltage < 2.5f) {
      tft.print("PROXIMITY SCAN");
    } else {
      tft.print("BACKGROUND NOM");
    }

    tft.setTextSize(1);
    tft.setTextColor(CYBER_WHITE, CYBER_BLACK);
    tft.setCursor(20, 118);
    tft.print("VOLTAGE: ");
    tft.print(voltage, 3);
    tft.print(" V");

    tft.setTextSize(2);
    tft.setTextColor(CYBER_CYAN, CYBER_BLACK);
    tft.setCursor(20, 198);
    if (voltage <= burstThreshold) {
      tft.print("RATE: MAX >>");
    } else {
      tft.print("RATE: DYNAMIC");
    }

    tft.setTextSize(1);
    tft.setTextColor(CYBER_MUTED, CYBER_BLACK);
    tft.setCursor(20, 230);
    tft.print("THRESHOLD: ");
    tft.print(burstThreshold, 3);
    tft.print(" V");
  } else {
    tft.fillRect(16, 70, 208, 84, CYBER_BLACK);
    tft.fillRect(16, 184, 208, 76, CYBER_BLACK);

    tft.setTextSize(2);
    tft.setTextColor(alertActiveState ? CYBER_ALERT : CYBER_CYAN, CYBER_BLACK);
    tft.setCursor(20, 84);
    if (alertActiveState) {
      tft.print("TARGET IN RANGE");
    } else {
      tft.print("SCANNING 2.4GHz");
    }

    tft.setTextSize(1);
    tft.setTextColor(CYBER_WHITE, CYBER_BLACK);
    tft.setCursor(20, 118);
    tft.print("PEAK RSSI: ");
    tft.print(lastDetectedRssi);
    tft.print(" dBm");

    tft.setTextSize(2);
    tft.setTextColor(CYBER_CYAN, CYBER_BLACK);
    tft.setCursor(20, 198);
    tft.print("HITS: ");
    tft.print(detectedMacCount);

    tft.setTextSize(1);
    tft.setTextColor(CYBER_MUTED, CYBER_BLACK);
    tft.setCursor(20, 230);
    tft.print("GATE: >= -48 dBm (~: 1.5m)");
  }
}
