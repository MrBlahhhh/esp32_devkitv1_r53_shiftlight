#define STATUS_LED 2  // Built-in LED on ESP32 DevKit V1 (GPIO2)

// === Core Includes ===
#include <Arduino.h>
#include <WiFi.h>
#include <FastLED.h>
#include <driver/twai.h>
#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// --------------------- CONFIG ---------------------
//#define SIMULATE_RPM          // <-- UNCOMMENT to simulate RPM

// === SHIFT LIGHTS (WS2812B) ===
#define LED_PIN         GPIO_NUM_4
#define NUM_LEDS        8             // Only shift lights
#define LED_TYPE        WS2812B
#define COLOR_ORDER     GRB

// === CAN PINS (Safe on DevKit V1) ===
#define TWAI_TX_PIN     GPIO_NUM_21
#define TWAI_RX_PIN     GPIO_NUM_22

// === TIMING ===
const unsigned long updateInterval      = 100;   // 10 Hz
const unsigned long blinkInterval       = 100;   // 5 Hz red blink >7100 RPM
const unsigned long statusBlinkInterval = 500;   // 1 Hz blink for error
const unsigned long debugInterval       = 1000;
const unsigned long logInterval         = 10000;
const unsigned long simInterval         = 100;
const unsigned long simPeriod           = 10000;
const unsigned long rpmTimeout          = 2000;  // 2 sec without RPM → error

// --------------------- STATE ---------------------
unsigned long lastUpdateTime     = 0;
unsigned long lastRedBlinkTime   = 0;
unsigned long lastStatusBlink    = 0;
unsigned long lastDebugPrint     = 0;
unsigned long lastLogTime        = 0;
unsigned long lastSimTime        = 0;
unsigned long lastRpmRxTime      = 0;

bool ledsChanged       = false;
bool redBlinkState     = false;
bool statusBlinkState  = false;

uint32_t rxMsgCount        = 0;
uint32_t errorCount        = 0;
uint32_t canUpdateCount    = 0;
uint32_t canUpdateCountPrev = 0;

bool canConnected = false;

CRGB leds[NUM_LEDS];
uint16_t rpm = 0;

// --------------------- PROTOTYPES ---------------------
void updateShiftLEDs();
void updateStatusLED();
void simulateRPM();

// --------------------- SETUP ---------------------
void setup() {
  Serial.begin(115200);
  delay(100);

  // === Initialize Built-in LED (GPIO2) ===
  pinMode(STATUS_LED, OUTPUT);
  digitalWrite(STATUS_LED, LOW);  // Start off

  // === Initialize WS2812B Shift Lights ===
  FastLED.addLeds<LED_TYPE, LED_PIN, COLOR_ORDER>(leds, NUM_LEDS);
  FastLED.setBrightness(75);
  fill_solid(leds, NUM_LEDS, CRGB::Black);
  FastLED.show();

#ifndef SIMULATE_RPM
  // === Initialize CAN (TWAI) ===
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(TWAI_TX_PIN, TWAI_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
    Serial.println("Failed to install TWAI driver");
    canConnected = false;
  } else if (twai_start() != ESP_OK) {
    Serial.println("Failed to start TWAI");
    canConnected = false;
  } else {
    Serial.println("TWAI initialized: GPIO21(TX), GPIO22(RX)");
    canConnected = true;
  }
#else
  Serial.println("RPM simulation enabled");
#endif

  lastLogTime = millis();
  lastUpdateTime = millis();
  lastRpmRxTime = millis();  // Start timeout
}

// --------------------- LOOP ---------------------
void loop() {
  unsigned long currentTime = millis();

#ifdef SIMULATE_RPM
  if (currentTime - lastSimTime >= simInterval) {
    simulateRPM();
    lastSimTime = currentTime;
  }
#else
  // --- CAN Health Check ---
  twai_status_info_t status;
  if (twai_get_status_info(&status) == ESP_OK) {
    if (status.state == TWAI_STATE_BUS_OFF && canConnected) {
      Serial.println("CAN Bus-off → recovery");
      canConnected = false;
      twai_initiate_recovery();
    } else if (status.state == TWAI_STATE_STOPPED && canConnected) {
      Serial.println("CAN stopped → restarting");
      canConnected = false;
      twai_start();
    } else if (status.state == TWAI_STATE_RUNNING) {
      canConnected = true;
    }
  }

  // --- Receive CAN ---
  twai_message_t message;
  esp_err_t result = twai_receive(&message, 0);
  if (result == ESP_OK) {
    rxMsgCount++;
    if (message.identifier == 0x316 && message.data_length_code >= 4) {
      uint16_t raw = (message.data[3] << 8) | message.data[2];
      rpm = raw / 6.4f;
      canUpdateCount++;
      lastRpmRxTime = currentTime;  // Fresh RPM
    }
  } else if (result != ESP_ERR_TIMEOUT) {
    errorCount++;
  }

  // --- Debug Print ---
  if (currentTime - lastDebugPrint >= debugInterval) {
    twai_get_status_info(&status);
    Serial.printf("CAN:%s Rx:%lu Err:%lu RPM:%d\n",
                  canConnected ? "OK" : "ERR", rxMsgCount, errorCount, rpm);
    lastDebugPrint = currentTime;
  }
#endif

  // --- Update at 10 Hz ---
  if (currentTime - lastUpdateTime >= updateInterval) {
    updateShiftLEDs();
    updateStatusLED();
    if (ledsChanged) {
      FastLED.show();
      ledsChanged = false;
    }
    lastUpdateTime = currentTime;
  }

  // --- Log CAN rate ---
  if (currentTime - lastLogTime >= logInterval) {
    float elapsed = (currentTime - lastLogTime) / 1000.0f;
    float hz = (canUpdateCount - canUpdateCountPrev) / elapsed;
    Serial.printf("CAN Rate: %.2f Hz\n", hz);
    canUpdateCountPrev = canUpdateCount;
    lastLogTime = currentTime;
  }

  vTaskDelay(1);  // 1 ms delay
}

// ====================== SHIFT LIGHTS (WS2812B) ======================
void updateShiftLEDs() {
  unsigned long currentTime = millis();  // <-- FIXED: declared here

  static int lastNumPairs = -1;
  static CRGB lastColor = CRGB::Black;
  static bool lastRedBlink = false;

  int numPairs = constrain(map(rpm, 0, 7100, 0, 4), 0, 4);
  CRGB color;
  bool currentRedBlink = redBlinkState;

  if (rpm < 3500) {
    color = CRGB::Black;
  } else if (rpm < 6000) {
    color = CRGB::Green;
  } else if (rpm <= 7100) {
    uint8_t t = map(rpm, 6000, 7100, 0, 255);
    color = CRGB(t, 255 - t, 0); // Yellow → Orange
  } else {
    if (currentTime - lastRedBlinkTime >= blinkInterval) {
      redBlinkState = !redBlinkState;
      lastRedBlinkTime = currentTime;
    }
    currentRedBlink = redBlinkState;
    color = currentRedBlink ? CRGB::Red : CRGB::Black;
    numPairs = 4;
  }

  if (numPairs != lastNumPairs || color != lastColor || currentRedBlink != lastRedBlink) {
    fill_solid(leds, NUM_LEDS, CRGB::Black);
    if (numPairs >= 1) { leds[0] = leds[7] = color; }
    if (numPairs >= 2) { leds[1] = leds[6] = color; }
    if (numPairs >= 3) { leds[2] = leds[5] = color; }
    if (numPairs >= 4) { leds[3] = leds[4] = color; }

    ledsChanged = true;
    lastNumPairs = numPairs;
    lastColor = color;
    lastRedBlink = currentRedBlink;
  }
}

// ====================== STATUS LED (Built-in GPIO2) ======================
void updateStatusLED() {
  unsigned long currentTime = millis();  // <-- FIXED: declared here

  bool hasFreshRpm = (currentTime - lastRpmRxTime <= rpmTimeout);
  bool canHealthy = canConnected && hasFreshRpm;

  if (canHealthy) {
    digitalWrite(STATUS_LED, HIGH);  // Solid ON
  } else {
    if (currentTime - lastStatusBlink >= statusBlinkInterval) {
      statusBlinkState = !statusBlinkState;
      digitalWrite(STATUS_LED, statusBlinkState ? HIGH : LOW);
      lastStatusBlink = currentTime;
    }
  }
}

// ====================== SIMULATION ======================
void simulateRPM() {
  unsigned long cycleTime = millis() % simPeriod;
  rpm = 1000 + (cycleTime * 8000 / simPeriod);
  canUpdateCount++;
  lastRpmRxTime = millis();  // Simulate fresh data
}