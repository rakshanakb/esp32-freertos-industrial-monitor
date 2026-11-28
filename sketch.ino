/*
 * Industrial Monitoring Node  —  ESP32 + FreeRTOS  (simulated in Wokwi)
 * Author: Rakshana K B
 *
 * What it does
 *   - Samples a "current sensor" (potentiometer on ADC) every 100 ms and a DHT22 every 2 s
 *   - Protection task trips a relay (fail-safe: de-energise) on
 *       * over-current   (filtered value > limit for 3 consecutive samples = 300 ms)
 *       * instant trip   (raw value > 1.5 x limit, e.g. a short circuit)
 *       * over-temperature
 *       * sensor failure (no samples for 500 ms)
 *   - Trip is latched; reset by push-button (ISR), serial command or MQTT, only if the fault is gone
 *   - OLED shows live values, UART command shell, MQTT telemetry + remote commands
 *
 * Tasks (priority: higher number = more important)
 *   protect  4  core1  owns the relay, consumes samples from a queue
 *   sensor   3  core1  periodic sampling with vTaskDelayUntil
 *   shell    2  core1  UART command line
 *   display  1  core1  OLED refresh every 250 ms
 *   mqtt     1  core0  WiFi + MQTT (kept on the other core so network delays never block protection)
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "DHTesp.h"

// ---------------- Pins ----------------
#define PIN_CURRENT    34   // potentiometer -> simulated current sensor (ADC1)
#define PIN_DHT        15
#define PIN_RELAY      26   // HIGH = relay energised = load ON
#define PIN_ALARM_LED  25
#define PIN_RESET_BTN  27   // active LOW, internal pull-up

// ---------------- Settings ----------------
#define SAMPLE_PERIOD_MS     100
#define DHT_PERIOD_MS        2000
#define SENSOR_TIMEOUT_MS    500
#define TRIP_DEBOUNCE_N      3        // 3 x 100 ms = 300 ms
#define INSTANT_TRIP_FACTOR  1.5f
#define I_FULL_SCALE_A       10.0f    // ADC full scale (4095) = 10 A
#define AVG_N                8        // moving-average window

const char*    WIFI_SSID       = "Wokwi-GUEST";   // Wokwi's virtual WiFi, no password
const char*    MQTT_HOST       = "broker.hivemq.com";
const uint16_t MQTT_PORT       = 1883;
// Public broker: change "rakshana-imn" to something unique to you
const char*    TOPIC_TELEMETRY = "rakshana-imn/telemetry";
const char*    TOPIC_CMD       = "rakshana-imn/cmd";

// ---------------- Types ----------------
enum TripReason : uint8_t { TRIP_NONE = 0, TRIP_OVERCURRENT, TRIP_INSTANT, TRIP_OVERTEMP, TRIP_SENSOR_FAIL };
const char* TRIP_NAME[] = { "NONE", "OVERCURRENT", "INSTANT", "OVERTEMP", "SENSOR_FAIL" };

struct Sample {
  float    current;       // filtered (moving average), A
  float    currentInst;   // raw, A
  float    temp;          // degC (NAN until first valid read)
  float    hum;           // %RH
  uint32_t tick;
};

struct NodeState {
  Sample     last       = {0, 0, NAN, NAN, 0};
  float      iLimit     = 5.0f;    // A
  float      tLimit     = 60.0f;   // degC
  bool       tripped    = false;
  TripReason reason     = TRIP_NONE;
  uint32_t   tripCount  = 0;
  bool       mqttOk     = false;
};

// ---------------- Globals ----------------
NodeState         gState;
SemaphoreHandle_t gStateMutex;   // protects gState
SemaphoreHandle_t gLogMutex;     // protects Serial output
SemaphoreHandle_t gResetSem;     // binary semaphore: "reset requested" (ISR / shell / MQTT)
QueueHandle_t     gSampleQ;      // sensor -> protection
volatile uint32_t gQueueOverruns = 0;

TaskHandle_t hProtect, hSensor, hShell, hDisplay, hMqtt;

Adafruit_SSD1306 oled(128, 64, &Wire, -1);
DHTesp           dht;
WiFiClient       net;
PubSubClient     mqtt(net);

// ---------------- Helpers ----------------
void logf(const char* fmt, ...) {
  char buf[256];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  xSemaphoreTake(gLogMutex, portMAX_DELAY);
  Serial.println(buf);
  xSemaphoreGive(gLogMutex);
}

NodeState snapshot() {
  xSemaphoreTake(gStateMutex, portMAX_DELAY);
  NodeState s = gState;
  xSemaphoreGive(gStateMutex);
  return s;
}

// ---------------- ISR ----------------
void IRAM_ATTR onResetButton() {
  static TickType_t lastTick = 0;
  TickType_t now = xTaskGetTickCountFromISR();
  if (now - lastTick < pdMS_TO_TICKS(200)) return;   // software debounce
  lastTick = now;
  BaseType_t woken = pdFALSE;
  xSemaphoreGiveFromISR(gResetSem, &woken);           // keep the ISR short: just signal
  if (woken) portYIELD_FROM_ISR();
}

// ---------------- Sensor task ----------------
void sensorTask(void*) {
  float window[AVG_N] = {0};
  float sum = 0;
  uint8_t idx = 0;
  float temp = NAN, hum = NAN;
  TickType_t lastDht  = 0;
  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    float amps = analogRead(PIN_CURRENT) * I_FULL_SCALE_A / 4095.0f;
    sum -= window[idx];
    window[idx] = amps;
    sum += amps;
    idx = (idx + 1) % AVG_N;

    if (xTaskGetTickCount() - lastDht >= pdMS_TO_TICKS(DHT_PERIOD_MS)) {
      TempAndHumidity th = dht.getTempAndHumidity();
      if (dht.getStatus() == DHTesp::ERROR_NONE) { temp = th.temperature; hum = th.humidity; }
      lastDht = xTaskGetTickCount();
    }

    Sample s = { sum / AVG_N, amps, temp, hum, (uint32_t)xTaskGetTickCount() };
    if (xQueueSend(gSampleQ, &s, 0) != pdTRUE) gQueueOverruns++;

    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));   // fixed period, no drift
  }
}

// ---------------- Protection task ----------------
void applyTrip(TripReason r, const Sample& s) {
  digitalWrite(PIN_RELAY, LOW);        // act first, log after
  digitalWrite(PIN_ALARM_LED, HIGH);
  xSemaphoreTake(gStateMutex, portMAX_DELAY);
  gState.tripped = true;
  gState.reason  = r;
  gState.tripCount++;
  xSemaphoreGive(gStateMutex);
  logf("[TRIP] %s  I=%.2f A (inst %.2f A)  T=%.1f C", TRIP_NAME[r], s.current, s.currentInst, s.temp);
}

void protectionTask(void*) {
  Sample s = {0, 0, NAN, NAN, 0};
  uint8_t overCount = 0;

  for (;;) {
    if (xQueueReceive(gSampleQ, &s, pdMS_TO_TICKS(SENSOR_TIMEOUT_MS)) != pdTRUE) {
      if (!snapshot().tripped) applyTrip(TRIP_SENSOR_FAIL, s);   // no data = unsafe
      continue;
    }

    xSemaphoreTake(gStateMutex, portMAX_DELAY);
    gState.last   = s;
    float iLim    = gState.iLimit;
    float tLim    = gState.tLimit;
    bool  tripped = gState.tripped;
    xSemaphoreGive(gStateMutex);

    // Evaluate fault conditions on every sample
    TripReason fault = TRIP_NONE;
    if (s.currentInst > iLim * INSTANT_TRIP_FACTOR) {
      fault = TRIP_INSTANT;
    } else if (s.current > iLim) {
      if (overCount < 255) overCount++;
      if (overCount >= TRIP_DEBOUNCE_N) fault = TRIP_OVERCURRENT;
    } else {
      overCount = 0;
    }
    if (fault == TRIP_NONE && !isnan(s.temp) && s.temp > tLim) fault = TRIP_OVERTEMP;

    if (!tripped && fault != TRIP_NONE) applyTrip(fault, s);

    // Reset request (button ISR, shell or MQTT)
    if (xSemaphoreTake(gResetSem, 0) == pdTRUE) {
      if (!tripped) {
        logf("[RESET] nothing to reset");
      } else if (fault != TRIP_NONE) {
        logf("[RESET] refused: fault still present (%s)", TRIP_NAME[fault]);
      } else {
        xSemaphoreTake(gStateMutex, portMAX_DELAY);
        gState.tripped = false;
        gState.reason  = TRIP_NONE;
        xSemaphoreGive(gStateMutex);
        overCount = 0;
        digitalWrite(PIN_ALARM_LED, LOW);
        digitalWrite(PIN_RELAY, HIGH);
        logf("[RESET] fault cleared, load re-energised");
      }
    }
  }
}

// ---------------- Command handling (shared by UART and MQTT) ----------------
void printStatus() {
  NodeState st = snapshot();
  logf("I=%.2f A (inst %.2f) | T=%.1f C  H=%.0f %% | Ilim=%.1f A  Tlim=%.1f C | %s %s | trips=%lu | MQTT %s",
       st.last.current, st.last.currentInst, st.last.temp, st.last.hum, st.iLimit, st.tLimit,
       st.tripped ? "TRIPPED" : "RUNNING", st.tripped ? TRIP_NAME[st.reason] : "",
       (unsigned long)st.tripCount, st.mqttOk ? "up" : "down");
}

void printTasks() {
  logf("Free stack (bytes): protect=%u sensor=%u shell=%u display=%u mqtt=%u | queue overruns=%lu",
       (unsigned)uxTaskGetStackHighWaterMark(hProtect), (unsigned)uxTaskGetStackHighWaterMark(hSensor),
       (unsigned)uxTaskGetStackHighWaterMark(hShell),   (unsigned)uxTaskGetStackHighWaterMark(hDisplay),
       (unsigned)uxTaskGetStackHighWaterMark(hMqtt),    (unsigned long)gQueueOverruns);
}

void handleCommand(const char* line) {
  char a[16] = {0}, b[16] = {0};
  float v = 0;
  int n = sscanf(line, "%15s %15s %f", a, b, &v);
  if (n <= 0) return;

  if (!strcmp(a, "help")) {
    logf("Commands: status | tasks | reset | set ilimit <0.1-10 A> | set tlimit <1-125 C>");
  } else if (!strcmp(a, "status")) {
    printStatus();
  } else if (!strcmp(a, "tasks")) {
    printTasks();
  } else if (!strcmp(a, "reset")) {
    xSemaphoreGive(gResetSem);
  } else if (!strcmp(a, "set") && n == 3 && !strcmp(b, "ilimit") && v >= 0.1f && v <= I_FULL_SCALE_A) {
    xSemaphoreTake(gStateMutex, portMAX_DELAY); gState.iLimit = v; xSemaphoreGive(gStateMutex);
    logf("Current limit set to %.2f A", v);
  } else if (!strcmp(a, "set") && n == 3 && !strcmp(b, "tlimit") && v >= 1 && v <= 125) {
    xSemaphoreTake(gStateMutex, portMAX_DELAY); gState.tLimit = v; xSemaphoreGive(gStateMutex);
    logf("Temperature limit set to %.1f C", v);
  } else {
    logf("Invalid command '%s' (type help)", line);
  }
}

// ---------------- Shell task ----------------
void shellTask(void*) {
  char line[64];
  size_t len = 0;
  for (;;) {
    while (Serial.available()) {
      char c = Serial.read();
      if (c == '\r') continue;
      if (c == '\n') {
        line[len] = '\0';
        if (len) handleCommand(line);
        len = 0;
      } else if (len < sizeof(line) - 1) {
        line[len++] = c;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ---------------- Display task ----------------
void displayTask(void*) {
  for (;;) {
    NodeState st = snapshot();
    oled.clearDisplay();
    oled.setTextColor(SSD1306_WHITE);
    oled.setTextSize(1);
    oled.setCursor(0, 0);
    oled.println("INDUSTRIAL MON. NODE");
    oled.printf("I : %5.2f A  lim %.1f\n", st.last.current, st.iLimit);
    oled.printf("T : %5.1f C  lim %.0f\n", st.last.temp, st.tLimit);
    oled.printf("RH: %5.0f %%  MQTT %s\n", st.last.hum, st.mqttOk ? "ok" : "--");
    oled.setTextSize(2);
    oled.setCursor(0, 36);
    oled.println(st.tripped ? "TRIPPED" : "RUNNING");
    oled.setTextSize(1);
    oled.printf("%s  trips:%lu", st.tripped ? TRIP_NAME[st.reason] : "load ON", (unsigned long)st.tripCount);
    oled.display();
    vTaskDelay(pdMS_TO_TICKS(250));
  }
}

// ---------------- MQTT task ----------------
void setMqttOk(bool ok) {
  xSemaphoreTake(gStateMutex, portMAX_DELAY); gState.mqttOk = ok; xSemaphoreGive(gStateMutex);
}

void mqttCallback(char* topic, byte* payload, unsigned int len) {
  char buf[64];
  if (len > sizeof(buf) - 1) len = sizeof(buf) - 1;
  memcpy(buf, payload, len);
  buf[len] = '\0';
  logf("[MQTT] command: %s", buf);
  handleCommand(buf);
}

void mqttTask(void*) {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, "", 6);
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(mqttCallback);
  TickType_t lastPub = 0;

  for (;;) {
    if (WiFi.status() != WL_CONNECTED) {
      setMqttOk(false);
      static uint32_t lastMsg = 0;
      if (millis() - lastMsg > 5000) {
        logf("[WiFi] not connected, status=%d", (int)WiFi.status());
        lastMsg = millis();
      }
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }
    if (!mqtt.connected()) {
      setMqttOk(false);
      String id = "imn-" + String((uint32_t)random(0x7FFFFFFF), HEX);
      if (mqtt.connect(id.c_str())) {
        mqtt.subscribe(TOPIC_CMD);
        setMqttOk(true);
        logf("[MQTT] connected, publishing to %s", TOPIC_TELEMETRY);
      } else {
        logf("[MQTT] connect failed (rc=%d), retrying in 3 s", mqtt.state());
        vTaskDelay(pdMS_TO_TICKS(3000));
        continue;
      }
    }
    mqtt.loop();

    if (xTaskGetTickCount() - lastPub >= pdMS_TO_TICKS(2000)) {
      NodeState st = snapshot();
      char json[200];
      snprintf(json, sizeof(json),
               "{\"current\":%.2f,\"temp\":%.1f,\"hum\":%.0f,\"ilimit\":%.1f,\"tripped\":%s,\"reason\":\"%s\",\"trips\":%lu}",
               st.last.current, isnan(st.last.temp) ? -1.0f : st.last.temp, isnan(st.last.hum) ? -1.0f : st.last.hum,
               st.iLimit, st.tripped ? "true" : "false", TRIP_NAME[st.reason], (unsigned long)st.tripCount);
      mqtt.publish(TOPIC_TELEMETRY, json);
      lastPub = xTaskGetTickCount();
    }
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

// ---------------- Setup ----------------
void setup() {
  Serial.begin(115200);

  pinMode(PIN_RELAY, OUTPUT);
  pinMode(PIN_ALARM_LED, OUTPUT);
  digitalWrite(PIN_RELAY, HIGH);        // load ON at start
  digitalWrite(PIN_ALARM_LED, LOW);
  pinMode(PIN_RESET_BTN, INPUT_PULLUP);
  analogReadResolution(12);

  dht.setup(PIN_DHT, DHTesp::DHT22);
  Wire.begin(21, 22);
  if (!oled.begin(SSD1306_SWITCHCAPVCC, 0x3C)) Serial.println("OLED init failed");

  // RTOS objects must exist before any task or ISR uses them
  gStateMutex = xSemaphoreCreateMutex();   // mutex = priority inheritance
  gLogMutex   = xSemaphoreCreateMutex();
  gResetSem   = xSemaphoreCreateBinary();
  gSampleQ    = xQueueCreate(10, sizeof(Sample));

  attachInterrupt(digitalPinToInterrupt(PIN_RESET_BTN), onResetButton, FALLING);

  xTaskCreatePinnedToCore(protectionTask, "protect", 4096, NULL, 4, &hProtect, 1);
  xTaskCreatePinnedToCore(sensorTask,     "sensor",  4096, NULL, 3, &hSensor,  1);
  xTaskCreatePinnedToCore(shellTask,      "shell",   4096, NULL, 2, &hShell,   1);
  xTaskCreatePinnedToCore(displayTask,    "display", 4096, NULL, 1, &hDisplay, 1);
  xTaskCreatePinnedToCore(mqttTask,       "mqtt",    8192, NULL, 1, &hMqtt,    0);

  logf("Industrial Monitoring Node started. Type 'help'.");
}

void loop() {
  vTaskDelete(NULL);   // all work is done in FreeRTOS tasks
}
