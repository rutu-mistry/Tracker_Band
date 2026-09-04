#include <Wire.h>
#include <PCF8574.h>
#include <SPI.h>
#include "dw3000.h"
#include "esp_sleep.h"
#include "driver/rtc_io.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

// ==== PCF8574 Config ====
PCF8574 pcf8574(0x27);
#define P0_LED1 0
#define P1_LED2 1
#define P2_LED3 3
#define P3_LED4 2
#define P4_MOTOR 4
#define P5_BATTERY_LED 5
// ==== Button Config ====
#define BUTTON_PIN 3

#define VOL_DIV_PIN 0

// Voltage divider values (30kΩ + 7.5kΩ)
const float R1 = 3000.0;
const float R2 = 10000.0;
const float ADC_REF = 3.3;       // Reference voltage
const int ADC_MAX_VALUE = 4096;  // 12-bit ADC

const float LOW_VOLTAGE_THRESHOLD = 3.5;
adc_oneshot_unit_handle_t adc_handle;
adc_cali_handle_t cali_handle;
bool adcCalibrated = false;

const unsigned long BATTERY_BLINK_INTERVAL = 500; // ms, blink rate
unsigned long lastBatteryBlinkTime = 0;
bool batteryLedOn = false;

volatile bool buttonPressed = false;
int buttonState = HIGH;
int lastButtonState = HIGH;
unsigned long lastDebounceTime = 100;
const unsigned long debounceDelay = 200;
// ==== Distance Settings ====
//float distanceThresholds[] = { 1.0, 2.0, 3.0, 4.0 };  // testing thresholds
float distanceThresholds[] = { 3.0, 7.5, 10.0, 30.0 };  // final thresholds
const int maxThresholdIndex = 4;                        // Only 4 distance steps (index 0 to 3), 4 is OFF
int currentThresholdIndex = 0;
float currentDistance = 0.0;
// ==== Motor Control ====
bool motorVibrating = false; 

unsigned long motorStartTime = 0;
unsigned long lastMotorCycle = 0;

const unsigned long MOTOR_ON_TIME  = 15000;   // 15 seconds
const unsigned long MOTOR_OFF_TIME = 15000;   // 1 minute
unsigned long lastDistanceMeasurement = 0;
const unsigned long measurementInterval = 300;
// ==== DW3000 Config ====
const uint8_t PIN_RST = 8;
const uint8_t PIN_IRQ = 1;
const uint8_t PIN_SS = 7;
#define RNG_DELAY_MS 200
#define TX_ANT_DLY 16385
#define RX_ANT_DLY 16385
#define POLL_TX_TO_RESP_RX_DLY_UUS 240
#define RESP_RX_TIMEOUT_UUS 400
#define ALL_MSG_COMMON_LEN 10
#define ALL_MSG_SN_IDX 2
#define RESP_MSG_POLL_RX_TS_IDX 10
#define RESP_MSG_RESP_TX_TS_IDX 14
#define RESP_MSG_TS_LEN 4
#define FILTER_SIZE 5
#define MEDIAN_SIZE 5

float medianBuffer[MEDIAN_SIZE];
uint8_t medianIndex = 0;
bool medianFilled = false;
float distanceBuffer[FILTER_SIZE];
uint8_t distanceIndex = 0;
bool bufferFilled = false;
static dwt_config_t config = {
    5,
    DWT_PLEN_1024,
    DWT_PAC32,
    9,
    9,
    1,
    DWT_BR_6M8,
    DWT_PHRMODE_STD,
    DWT_PHRRATE_STD,
    (1025 + 64 - 32),
    DWT_STS_MODE_OFF,
    DWT_STS_LEN_64,
    DWT_PDOA_M0
};
static uint8_t tx_poll_msg[] = { 0x41, 0x88, 0, 0xCA, 0xDE, 'W', 'A', 'V', 'E', 0xE0, 0, 0 };
static uint8_t rx_resp_msg[] = { 0x41, 0x88, 0, 0xCA, 0xDE, 'V', 'E', 'W', 'A', 0xE1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
static uint8_t rx_buffer[20];
static uint8_t frame_seq_nb = 0;
static uint32_t status_reg = 0;
static double tof;
extern dwt_txconfig_t txconfig_options;
void IRAM_ATTR buttonISR() {
  static unsigned long lastIsrTime = 0;
  unsigned long now = millis();
  if (now - lastIsrTime > 200) {   // ignore anything within 200ms of last accepted press
    buttonPressed = true;
    lastIsrTime = now;
  }
}
inline void resp_msg_get_ts(const uint8_t *ts_field, uint32_t *ts) {
  *ts = 0;
  for (int i = 0; i < RESP_MSG_TS_LEN; i++) {
    *ts += ((uint32_t)ts_field[i] << (i * 8));
  }
}
float medianFilter(float newValue)
{
    medianBuffer[medianIndex] = newValue;

    medianIndex++;

    if (medianIndex >= MEDIAN_SIZE)
    {
        medianIndex = 0;
        medianFilled = true;
    }

    int count = medianFilled ? MEDIAN_SIZE : medianIndex;

    float temp[MEDIAN_SIZE];

    for (int i = 0; i < count; i++)
        temp[i] = medianBuffer[i];

    // Bubble sort
    for (int i = 0; i < count - 1; i++)
    {
        for (int j = i + 1; j < count; j++)
        {
            if (temp[j] < temp[i])
            {
                float t = temp[i];
                temp[i] = temp[j];
                temp[j] = t;
            }
        }
    }

    return temp[count / 2];
}

void setupBatteryADC() {
  adc_oneshot_unit_init_cfg_t init_cfg = { .unit_id = ADC_UNIT_1 };
  adc_oneshot_new_unit(&init_cfg, &adc_handle);

  adc_oneshot_chan_cfg_t chan_cfg = {
    .atten = ADC_ATTEN_DB_11,
    .bitwidth = ADC_BITWIDTH_12,
  };
  adc_oneshot_config_channel(adc_handle, ADC_CHANNEL_0, &chan_cfg);  // GPIO0 = ADC1_CH0

  adc_cali_curve_fitting_config_t cali_cfg = {
    .unit_id = ADC_UNIT_1,
    .atten = ADC_ATTEN_DB_11,
    .bitwidth = ADC_BITWIDTH_12,
  };
  adcCalibrated = (adc_cali_create_scheme_curve_fitting(&cali_cfg, &cali_handle) == ESP_OK);
}

void setup() {
  Serial.begin(115200);
  setupBatteryADC();
  delay(500);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), buttonISR, FALLING);
  Serial.print("Reset reason: ");
  Serial.println(esp_reset_reason());
  esp_sleep_wakeup_cause_t wakeup_reason = esp_sleep_get_wakeup_cause();
  Serial.print("Wakeup reason: ");
  Serial.println(wakeup_reason);
  currentThresholdIndex = 0;

  if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_GPIO)
  {
      Serial.println("Wakeup by button");
  }

  updateLEDs();
  Wire.begin(18, 19);
  if (!pcf8574.begin()) {
    Serial.println("PCF8574 init failed");
    while (1) delay(100);
  }
  for (int i = 0; i < 8; i++) {
    if (i == P4_MOTOR) {
      pcf8574.write(i, LOW);  // P4 motor pin LOW initially
    } else {
      pcf8574.write(i, HIGH);  // All others HIGH
    }
  }
  spiBegin(PIN_IRQ, PIN_RST);
  spiSelect(PIN_SS);
  delay(2);
  if (!dwt_checkidlerc() || dwt_initialise(DWT_DW_INIT) == DWT_ERROR || dwt_configure(&config)) {
    Serial.println("DW3000 Init or Config failed");
    while (1) delay(100);
  }
  dwt_setleds(DWT_LEDS_ENABLE | DWT_LEDS_INIT_BLINK);
  dwt_configuretxrf(&txconfig_options);
  dwt_setrxantennadelay(RX_ANT_DLY);
  dwt_settxantennadelay(TX_ANT_DLY);
  dwt_setrxaftertxdelay(POLL_TX_TO_RESP_RX_DLY_UUS);
  dwt_setrxtimeout(RESP_RX_TIMEOUT_UUS);
  dwt_setlnapamode(DWT_LNA_ENABLE | DWT_PA_ENABLE);
  updateLEDs();
  lastDistanceMeasurement = millis();
}
void loop() {
  static int lastRaw = -1;
  int raw = digitalRead(BUTTON_PIN);
  if (raw != lastRaw) {
    Serial.print("Raw BUTTON_PIN state: ");
    Serial.println(raw);
    lastRaw = raw;
  }
  float batteryVoltage = readBatteryVoltage();
  Serial.println(batteryVoltage);   // TEMP DEBUG — remove later
  unsigned long now = millis();

  if (batteryVoltage < LOW_VOLTAGE_THRESHOLD) {
      pcf8574.write(P5_BATTERY_LED, LOW);  // solid ON
      batteryLedOn = true;

      // Throttled serial warning (once per second, not every 10ms loop)
      static unsigned long lastLowBattLog = 0;
      if (now - lastLowBattLog >= 1000) {
          Serial.print("WARNING: Low power detected - ");
          Serial.print(batteryVoltage);
          Serial.println(" V");
          lastLowBattLog = now;
      }
  } else {
      pcf8574.write(P5_BATTERY_LED, HIGH);  // solid off
      batteryLedOn = false;
  }

  handleButton();
  unsigned long currentTime = millis();
  if (currentThresholdIndex < maxThresholdIndex && (currentTime - lastDistanceMeasurement >= measurementInterval)) {
    measureDistance();
    lastDistanceMeasurement = currentTime;
    controlMotor();
  }
  delay(10);
}

float readBatteryVoltage() {
  const int N = 16;
  long sum = 0;
  for (int i = 0; i < N; i++) {
    int raw;
    adc_oneshot_read(adc_handle, ADC_CHANNEL_0, &raw);
    sum += raw;
    delayMicroseconds(500);
  }
  int raw_avg = sum / N;

  int mv = 0;
  if (adcCalibrated) {
    adc_cali_raw_to_voltage(cali_handle, raw_avg, &mv);
  } else {
    mv = (raw_avg * 3300) / 4095;  // fallback if calibration unavailable
  }

  float voltageAtPin = mv / 1000.0f;
  float batteryVoltage = voltageAtPin * (R1 + R2) / R2;
  return batteryVoltage;
}

void handleButton()
{
    if (!buttonPressed)
        return;

    buttonPressed = false;

    currentThresholdIndex++;

    if (currentThresholdIndex >= maxThresholdIndex)
    {
        Serial.println("OFF Mode");
        goToSleep();
        return;
    }

    Serial.print("BUTTON PRESSED - Index = ");
    Serial.println(currentThresholdIndex);

    updateLEDs();
}

void updateLEDs() {
  pcf8574.write(P0_LED1, HIGH);
  pcf8574.write(P1_LED2, HIGH);
  pcf8574.write(P2_LED3, HIGH);
  pcf8574.write(P3_LED4, HIGH);
  if (currentThresholdIndex == 0) pcf8574.write(P0_LED1, LOW);
  else if (currentThresholdIndex == 1) pcf8574.write(P1_LED2, LOW);
  else if (currentThresholdIndex == 2) pcf8574.write(P2_LED3, LOW);
  else if (currentThresholdIndex == 3) pcf8574.write(P3_LED4, LOW);
}

void measureDistance() {
  tx_poll_msg[ALL_MSG_SN_IDX] = frame_seq_nb;
  dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
  dwt_writetxdata(sizeof(tx_poll_msg), tx_poll_msg, 0);
  dwt_writetxfctrl(sizeof(tx_poll_msg), 0, 1);
  dwt_starttx(DWT_START_TX_IMMEDIATE | DWT_RESPONSE_EXPECTED);

  unsigned long pollStart = millis();
  const unsigned long POLL_TIMEOUT_MS = 20;
  bool timedOut = false;

  while (!((status_reg = dwt_read32bitreg(SYS_STATUS_ID)) &
           (SYS_STATUS_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR))) {
    if (millis() - pollStart > POLL_TIMEOUT_MS) {
      timedOut = true;
      break;
    }
  }

  frame_seq_nb++;

  if (timedOut) {
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR | SYS_STATUS_TXFRS_BIT_MASK);
    Serial.println("measureDistance: TIMEOUT waiting for response");
    return;
  }

  if (status_reg & SYS_STATUS_RXFCG_BIT_MASK) {
    dwt_readrxdata(rx_resp_msg, sizeof(rx_resp_msg), 0);
    uint32_t poll_tx_ts, resp_rx_ts, resp_tx_ts, poll_rx_ts;
    poll_tx_ts = dwt_readtxtimestamplo32();
    resp_rx_ts = dwt_readrxtimestamplo32();
    resp_msg_get_ts(&rx_resp_msg[RESP_MSG_POLL_RX_TS_IDX], &poll_rx_ts);
    resp_msg_get_ts(&rx_resp_msg[RESP_MSG_RESP_TX_TS_IDX], &resp_tx_ts);
    double Ra = resp_rx_ts - poll_tx_ts;
    double Rb = resp_tx_ts - poll_rx_ts;
    tof = (Ra - Rb) / 2.0 * DWT_TIME_UNITS;

    float rawDistance = tof * 299702547.0;

    currentDistance = medianFilter(rawDistance);
    distanceBuffer[distanceIndex] = currentDistance;
    distanceIndex++;

    if (distanceIndex >= FILTER_SIZE)
    {
        distanceIndex = 0;
        bufferFilled = true;
    }

    float sum = 0;
    int count = bufferFilled ? FILTER_SIZE : distanceIndex;

    for(int i=0;i<count;i++)
        sum += distanceBuffer[i];

    currentDistance = sum / count;
  }
  dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
}

void controlMotor() {
    if (currentThresholdIndex >= maxThresholdIndex) return;
    float threshold = distanceThresholds[currentThresholdIndex];

    Serial.print("Threshold: ");
    Serial.print(threshold);
    Serial.print("  Distance: ");
    Serial.println(currentDistance);

    if (currentDistance > threshold) {
        if (!motorVibrating) {
            pcf8574.write(P4_MOTOR, HIGH);
            motorVibrating = true;
            Serial.println("Motor ON");
        }
    } else {
        if (motorVibrating) {
            pcf8574.write(P4_MOTOR, LOW);
            motorVibrating = false;
            Serial.println("Motor OFF");
        }
    }
}

void stopMotor() {
  pcf8574.write(P4_MOTOR, LOW);  // Motor OFF when LOW
  motorVibrating = false;
}
void goToSleep() {
  delay(500);
  Serial.println("Going to sleep...");
  pcf8574.write(P0_LED1, HIGH);
  pcf8574.write(P1_LED2, HIGH);
  pcf8574.write(P2_LED3, HIGH);
  pcf8574.write(P3_LED4, HIGH);
  pcf8574.write(P4_MOTOR, LOW);
  // Configure the button pin for wakeup
  detachInterrupt(digitalPinToInterrupt(BUTTON_PIN));
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  esp_deep_sleep_enable_gpio_wakeup((1ULL << BUTTON_PIN), ESP_GPIO_WAKEUP_GPIO_LOW);
  delay(100);
  esp_deep_sleep_start();
}