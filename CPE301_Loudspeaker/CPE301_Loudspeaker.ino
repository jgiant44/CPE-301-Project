// CPE 301  
// Group 44
// James Giant
// Chantal Ebonia

// Bluetooth loudspeaker with sound-reactive lighting | Classic ESP32-WROOM
//
// !!!!!NOTE TO GRADER!!!!!
// Grader guide: C1-C7 are the course implementation and project requirements
// C1 pins, thresholds and timing       C2 setup and loop
// C3 interrupt, buttons and states     C4 GPIO and PWM registers
// C5 ADC1 and sensor transitions       C6 RTC and UART0 registers
// C7 display data and 60-second timer

// Support below C7: shared ADC power, screen drawing, DSP and media control.
// RTC.cpp implements DS3231 registers. Audio.cpp contains the Bluetooth stack interface.

#include <Arduino.h>
#include <soc/soc.h>
#include <soc/gpio_reg.h>
#include <soc/gpio_periph.h>
#include <soc/gpio_sig_map.h>
#include <soc/io_mux_reg.h>
#include <soc/sens_reg.h>
#include <soc/rtc_io_reg.h>
#include <soc/ledc_reg.h>
#include <soc/dport_reg.h>
#include <soc/uart_reg.h>
#include <esp_timer.h>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <cmath>
#include "RTC.h"

#if !defined(CONFIG_IDF_TARGET_ESP32)
#error "Select the classic ESP32 Dev Module. The register map is chip specific."
#endif

// ===== C1. Course inputs, outputs, state and timing =====
const int LED_OFF     = 32;    // White: OFF / powered standby
const int LED_IDLE    = 33;    // Green: ON / IDLE
const int LED_ACTIVE  = 16;    // Yellow: playing + loud enough
const int LED_ERROR   = 17;    // Red: excessive sound or sensor fault
const int LED_RING    = 13;    // 2N2222A base through 1 kohm; 8-LED ring

const int BTN_ON      = 35;    // ON interrupt; EXTERNAL 10 kohm pull-up
const int BTN_OFF     = 36;    // OFF polling; EXTERNAL 10 kohm pull-up
const int BTN_RESET   = 39;    // RESET polling; EXTERNAL 10 kohm pull-up
const int MIC_PIN     = 34;    // ADC1 channel 6 (MAX4466 OUT)

// Display uses SPI, RTC uses separate I2C pins (21/22).
const int TFT_SCK     = 18;
const int TFT_MOSI    = 23;
const int TFT_DC      = 19;
const int TFT_CS      = 4;
const int TFT_RST     = 14;
const int RTC_SDA     = 21;
const int RTC_SCL     = 22;

enum State { OFF_STATE, IDLE_STATE, ACTIVE_STATE, ERROR_STATE };
State state = OFF_STATE;

const int ERROR_THRESHOLD = 2500;    // raw ADC p-p
const int ERROR_CONFIRM_WINDOWS = 2; // two 50 ms raw windows
const uint32_t MIC_SAMPLE_RATE_HZ = 2000;
const uint32_t MIC_SAMPLE_PERIOD_US = 1000000UL / MIC_SAMPLE_RATE_HZ;
const float BASS_ENTER_RMS = 20.0f;  // filtered ADC RMS counts
const float BASS_EXIT_RMS = 15.0f;   // hysteresis; below ENTER
const float BASS_FULL_BRIGHTNESS_RMS = 140.0f; // independent of ERROR threshold
const int ACTIVE_CONFIRM_WINDOWS = 2;
const int IDLE_CONFIRM_WINDOWS = 10;
const unsigned long MIC_WINDOW_MS = 50;
const unsigned long MEASUREMENT_AVG_MS = 333;
const unsigned long DISPLAY_MS = 333;
const unsigned long MINUTE_MS = 60000; // rubric timing
const unsigned long RTC_POLL_MS = 1000;

const uint32_t DEBOUNCE_MS = 200;
const bool RTC_AUTO_SET_IF_UNSET = true;
volatile bool onRequested = false;
bool errorLatched = false;
bool redrawScreen = true;
bool previousOff = true, previousReset = true;
uint32_t lastOn = 0, lastOff = 0, lastReset = 0;
uint32_t lastMinute = 0, lastDisplay = 0, lastSensorLog = 0, lastRtcPoll = 0;
uint32_t minuteNumber = 0;
int minuteReading = 0;
int ringDuty = 0;
const char* faultText = "Sensor Fault";
int soundLevel = 0;         // RAW peak-to-peak ADC counts, for ERROR
float bassRms = 0.0f;     // 40-200 Hz, ADC RMS counts (not dB SPL)
float bassEnvelope = 0.0f;// smoothed bass level for state + LED PWM
uint16_t micSamplesLastWindow = 0;

// Completed 333ms block averages of successive 50ms microphone windows.
// 50ms windows crossing a 333ms block boundary are weighted proportionally.
// This is an average of P-P VALUES, not an average of raw biased ADC samples.
// ERROR is ALWAYS evaluated using each unsmoothed 50ms soundLevel above.
uint32_t adcWeightedSum = 0;
float bassWeightedSum = 0.0f;
uint16_t avgAccumulatedMs = 0;
int peakInAvgBlock = 0;
int displayedRawAvg = 0;          // raw peak-to-peak ADC counts, 333ms mean
int displayedRawPeak = 0;         // largest raw 50ms p-p in last 333ms block
float displayedBassAvg = 0.0f;   // filtered bass RMS mean, 333ms block
bool measurementAverageReady = false;
int errorTripPp = 0;              // last unsmoothed 50ms p-p that caused ERROR
int highCount = 0;
int lowCount = 0;
int railCount = 0;
int errorCount = 0;
RTCDateTime rtcNow;
RTCStatus rtcStatus = RTC_OFFLINE;
char uartInput[64] = {};
uint8_t uartLength = 0;

// C1 extra features: music status, filter settings and Bluetooth controls.
#include "Audio.h"
const int LED_BT      = 2;     // Blue: blink while pairing, solid if connected
const float BASS_HIGH_PASS_HZ = 40.0f;
const float BASS_LOW_PASS_HZ = 200.0f;
const float BASS_ATTACK = 0.60f;     // smoothing for each ~50 ms window
const float BASS_RELEASE = 0.45f;
// On RESET after an ERROR, request PLAY from the still-connected source.
// Set false to require a manual PLAY press on the phone after RESET.
const bool AUTO_RESUME_AFTER_RESET = true;
const unsigned long ERROR_PAUSE_RETRY_MS = 1200;
bool audioEnabled = false;
bool audioPausedForError = false; // true if an AVRCP PAUSE was requested
unsigned long lastErrorPause = 0;
unsigned long lastBtLog = 0;
char previousBt[20] = "";

// ===== C2. Course entry points =====
void setup() {
  setupGPIO();
  updateStatusLEDs();
  setupPWM();
  setupADC();
  setupUART();
  setupRTC();
  logMessage("STATE -> OFF | RING OFF");
  attachInterrupt(digitalPinToInterrupt(BTN_ON), onButtonISR, FALLING);

  // Support: initialize the filter and the GC9A01 display after the controls.
  setupBassFilter();
  setupDisplay();
}

void loop() {
  handleButtons();
  processUARTInput();
  if (monitoring()) sampleMicrophoneWindow();
  uint32_t now = millis();
  if (now - lastRtcPoll >= RTC_POLL_MS) {
    lastRtcPoll = now;
    pollRTC(true);
  }
  serviceReports(now);

  if (redrawScreen || now - lastDisplay >= DISPLAY_MS) {
    lastDisplay = now;
    drawScreen();
  }
  updateBluetoothStatus();
  serviceAudioPause();
  vTaskDelay(1);  // Give FreeRTOS one tick. The minute timer uses elapsed time.
}

// ===== C3. Start interrupt, button priority and four-state controller =====
bool monitoring() {
  return state == IDLE_STATE || state == ACTIVE_STATE;
}

void ARDUINO_ISR_ATTR onButtonISR() {
  onRequested = true; 
}

void handleButtons() {
  const uint32_t now = millis();
  const bool offNow = getGPIO(BTN_OFF);
  const bool resetNow = getGPIO(BTN_RESET);
  const bool offEdge = !offNow && previousOff;
  const bool resetEdge = !resetNow && previousReset;
  previousOff = offNow;
  previousReset = resetNow;

  noInterrupts();
  const bool onEvent = onRequested;
  onRequested = false;
  interrupts();

  // All switches pull low. Holding OFF also suppresses START and RESET.
  if (!offNow) {
    if (offEdge && (lastOff == 0 || now - lastOff >= DEBOUNCE_MS)) {
      lastOff = now;
      transitionTo(OFF_STATE);
    }
    return;
  }

  if (state == OFF_STATE) {
    if (onEvent && (lastOn == 0 || now - lastOn >= DEBOUNCE_MS)) {
      lastOn = now;
      // OFF alone cannot clear a previous fault.
      if (errorLatched) {
        transitionTo(ERROR_STATE);
      } else {
        resetSensorHistory();
        transitionTo(IDLE_STATE);
        startReportClock();
      }
    }
    return;  // RESET cannot start the speaker from standby.
  }

  if (resetEdge && (lastReset == 0 || now - lastReset >= DEBOUNCE_MS)) {
    lastReset = now;
    setRingBrightness(0);
    errorLatched = false;
    resetSensorHistory();
    logMessage("RESET | history cleared");
    transitionTo(IDLE_STATE);
    startReportClock();
    redrawScreen = true;
  }
}

const char* stateName(State s) {
  switch (s) {
    case OFF_STATE: return "OFF";
    case IDLE_STATE: return "IDLE";
    case ACTIVE_STATE: return "ACTIVE";
    case ERROR_STATE: return "ERROR";
  }
  return "UNKNOWN";
}

void transitionTo(State next) {
  if (state == next) return;
  const State old = state;
  if (next != ACTIVE_STATE) setRingBrightness(0);  // Before logging or Bluetooth.
  if (next == ERROR_STATE) errorLatched = true;
  state = next;
  updateStatusLEDs();
  redrawScreen = true;
  pollRTC(false);
  logMessage("STATE -> %s", stateName(state));

  // Extra: the audio call happens only after the state outputs are updated.
  if (!syncAudio(old)) {
    faultText = "Audio Fault";
    transitionTo(ERROR_STATE);
    logMessage("ERROR: I2S startup failed");
  }
}

void sensorFault(const char* reason) {
  faultText = "Sensor Fault";
  transitionTo(ERROR_STATE);
  logMessage("ERROR: %s | raw50=%d p-p | limit=%d", reason, soundLevel, ERROR_THRESHOLD);
}

void resetSensorHistory() {
  soundLevel = 0;
  bassRms = 0.0f;
  bassEnvelope = 0.0f;
  micSamplesLastWindow = 0;
  adcWeightedSum = 0;
  bassWeightedSum = 0.0f;
  avgAccumulatedMs = 0;
  peakInAvgBlock = 0;
  displayedRawAvg = 0;
  displayedRawPeak = 0;
  displayedBassAvg = 0.0f;
  measurementAverageReady = false;
  errorTripPp = 0;
  highCount = 0;
  lowCount = 0;
  railCount = 0;
  errorCount = 0;
  clearBassFilter();  // Extra DSP history
}

// ===== C4. Digital I/O and 5 kHz PWM =====
// ESP32 has separate register banks for GPIO0-31 and GPIO32-39.
void setGPIO(int pin, bool high) {
  if (pin < 32) {
    REG_WRITE(high ? GPIO_OUT_W1TS_REG : GPIO_OUT_W1TC_REG, 1UL << pin);
  } else {
    REG_WRITE(high ? GPIO_OUT1_W1TS_REG : GPIO_OUT1_W1TC_REG,
              1UL << (pin - 32));
  }
}

bool getGPIO(int pin) {
  if (pin < 32) return (REG_READ(GPIO_IN_REG) >> pin) & 1U;
  return (REG_READ(GPIO_IN1_REG) >> (pin - 32)) & 1U;
}


void setupGPIO() {
  // GPIO34-39 are input-only. These three buttons have external pull-ups.
  const int inputs[] = {BTN_ON, BTN_OFF, BTN_RESET};
  for (int pin : inputs) {
    REG_SET_FIELD(GPIO_PIN_MUX_REG[pin], MCU_SEL, PIN_FUNC_GPIO);
    REG_SET_BIT(GPIO_PIN_MUX_REG[pin], FUN_IE);
  }
  const int outputs[] = {LED_OFF, LED_IDLE, LED_ACTIVE, LED_ERROR, LED_RING, LED_BT};
  for (int pin : outputs) {
    setGPIO(pin, false);
    REG_SET_FIELD(GPIO_PIN_MUX_REG[pin], MCU_SEL, PIN_FUNC_GPIO);
    REG_CLR_BIT(GPIO_PIN_MUX_REG[pin], FUN_PU | FUN_PD);
    REG_WRITE(GPIO_FUNC0_OUT_SEL_CFG_REG + 4 * pin, SIG_GPIO_OUT_IDX | GPIO_FUNC0_OEN_SEL);
    if (pin < 32) REG_WRITE(GPIO_ENABLE_W1TS_REG, 1UL << pin);
    else REG_WRITE(GPIO_ENABLE1_W1TS_REG, 1UL << (pin - 32));
  }
  previousOff = getGPIO(BTN_OFF);
  previousReset = getGPIO(BTN_RESET);
}

void updateStatusLEDs() {
  // Clear the old state before setting the next. Blue is a separate link indicator.
  setGPIO(LED_OFF, false);
  setGPIO(LED_IDLE, false);
  setGPIO(LED_ACTIVE, false);
  setGPIO(LED_ERROR, false);
  switch (state) {
    case OFF_STATE:    setGPIO(LED_OFF, true); break;
    case IDLE_STATE:   setGPIO(LED_IDLE, true); break;
    case ACTIVE_STATE: setGPIO(LED_ACTIVE, true); break;
    case ERROR_STATE:  setGPIO(LED_ERROR, true); break;
  }
}

void setupPWM() {
  // Use low-speed LEDC timer 0 and channel 0. The divider has 8 fractional bits.
  DPORT_SET_PERI_REG_MASK(DPORT_PERIP_CLK_EN_REG, DPORT_LEDC_CLK_EN);
  DPORT_CLEAR_PERI_REG_MASK(DPORT_PERIP_RST_EN_REG, DPORT_LEDC_RST);
  REG_SET_BIT(LEDC_CONF_REG, LEDC_APB_CLK_SEL);
  const uint32_t divider = 80000000UL / 5000UL;  // 80 MHz / (5 kHz * 256) * 256
  REG_WRITE(LEDC_LSTIMER0_CONF_REG, LEDC_TICK_SEL_LSTIMER0 | LEDC_LSTIMER0_PARA_UP |
            (divider << LEDC_DIV_NUM_LSTIMER0_S) | 8U);
  REG_WRITE(LEDC_LSCH0_HPOINT_REG, 0);
  REG_WRITE(LEDC_LSCH0_CONF0_REG, LEDC_SIG_OUT_EN_LSCH0);
  writeDuty(0);
  REG_WRITE(GPIO_FUNC0_OUT_SEL_CFG_REG + 4 * LED_RING, LEDC_LS_SIG_OUT0_IDX);
}

void writeDuty(int duty) {
  // The low four duty bits are fractional. Request one update, with no fade.
  REG_WRITE(LEDC_LSCH0_DUTY_REG, (uint32_t)duty << 4);
  REG_WRITE(LEDC_LSCH0_CONF1_REG, LEDC_DUTY_START_LSCH0 | LEDC_DUTY_INC_LSCH0 |
            (1UL << LEDC_DUTY_NUM_LSCH0_S) | (1UL << LEDC_DUTY_CYCLE_LSCH0_S));
  REG_SET_BIT(LEDC_LSCH0_CONF0_REG, LEDC_PARA_UP_LSCH0);
}

void setRingBrightness(int level) {
  int duty = (state == ACTIVE_STATE) ? level : 0;
  if (duty < 0) duty = 0;
  if (duty > 230) duty = 230;
  if (ringDuty == duty) return;
  const bool wasOn = ringDuty > 0;
  writeDuty(duty);
  ringDuty = duty;
  if (wasOn != (duty > 0)) {
    pollRTC(false);
    logMessage("RING %s | duty=%d", duty ? "ON" : "OFF", duty);
  }
}

void applyBassBrightness() {
  if (state != ACTIVE_STATE) {
    setRingBrightness(0);
    return;
  }
  // ERROR_THRESHOLD is intentionally NOT used to scale brightness.
  const float span = BASS_FULL_BRIGHTNESS_RMS - BASS_EXIT_RMS;
  float normalized = (bassEnvelope - BASS_EXIT_RMS) / span;
  if (normalized < 0.0f) normalized = 0.0f;
  if (normalized > 1.0f) normalized = 1.0f;
  const int pwm = (int)(normalized * 230.0f + 0.5f);
  setRingBrightness(pwm);
}

// ===== C5. ADC1 channel 6, GPIO34. Direct 12-bit conversions =====
void setupADC() {
  reserveAdcPower();  // Shared power only. The code below configures and reads ADC1.
  REG_SET_BIT(RTC_IO_ADC_PAD_REG, RTC_IO_ADC1_MUX_SEL);
  REG_CLR_BIT(RTC_IO_ADC_PAD_REG, RTC_IO_ADC1_FUN_SEL_M | RTC_IO_ADC1_FUN_IE);
  REG_CLR_BIT(SENS_SAR_READ_CTRL_REG, SENS_SAR1_DIG_FORCE);
  REG_SET_BIT(SENS_SAR_MEAS_START1_REG, SENS_MEAS1_START_FORCE | SENS_SAR1_EN_PAD_FORCE);
  REG_SET_FIELD(SENS_SAR_MEAS_START1_REG, SENS_SAR1_EN_PAD, 1U << 6);
  REG_SET_FIELD(SENS_SAR_START_FORCE_REG, SENS_SAR1_BIT_WIDTH, 3);
  REG_SET_FIELD(SENS_SAR_READ_CTRL_REG, SENS_SAR1_SAMPLE_BIT, 3);
  REG_SET_FIELD(SENS_SAR_READ_CTRL_REG, SENS_SAR1_CLK_DIV, 1);
  REG_SET_BIT(SENS_SAR_READ_CTRL_REG, SENS_SAR1_DATA_INV);
  REG_SET_BIT(SENS_SAR_ATTEN1_REG, 3UL << (2 * 6));  // Highest attenuation on CH6.

  // Disable the internal hall sensor and amplifier for an external microphone.
  REG_SET_BIT(SENS_SAR_TOUCH_CTRL1_REG, SENS_XPD_HALL_FORCE | SENS_HALL_PHASE_FORCE);
  REG_CLR_BIT(RTC_IO_HALL_SENS_REG, RTC_IO_XPD_HALL);
  REG_SET_FIELD(SENS_SAR_MEAS_WAIT2_REG, SENS_FORCE_XPD_AMP, SENS_FORCE_XPD_AMP_PD);
  REG_CLR_BIT(SENS_SAR_MEAS_CTRL_REG, SENS_AMP_RST_FB_FSM_M |
              SENS_AMP_SHORT_REF_FSM_M | SENS_AMP_SHORT_REF_GND_FSM_M);
  REG_SET_FIELD(SENS_SAR_MEAS_WAIT1_REG, SENS_SAR_AMP_WAIT1, 1);
  REG_SET_FIELD(SENS_SAR_MEAS_WAIT1_REG, SENS_SAR_AMP_WAIT2, 1);
  REG_SET_FIELD(SENS_SAR_MEAS_WAIT2_REG, SENS_SAR_AMP_WAIT3, 1);
}

bool readMicADC(int& raw) {
  const int64_t deadline = esp_timer_get_time() + 1000;
  while (REG_GET_FIELD(SENS_SAR_SLAVE_ADDR1_REG, SENS_MEAS_STATUS) != 0)
    if (esp_timer_get_time() >= deadline) return false;
  REG_CLR_BIT(SENS_SAR_MEAS_START1_REG, SENS_MEAS1_START_SAR);
  REG_SET_BIT(SENS_SAR_MEAS_START1_REG, SENS_MEAS1_START_SAR);
  while (!(REG_READ(SENS_SAR_MEAS_START1_REG) & SENS_MEAS1_DONE_SAR))
    if (esp_timer_get_time() >= deadline) return false;
  raw = REG_READ(SENS_SAR_MEAS_START1_REG) & 0xFFFU;
  return true;
}

void sampleMicrophoneWindow() {
  int minimum = 4095;
  int maximum = 0;
  int raw = 0;
  float bassEnergy = 0.0f;
  unsigned count = 0;
  const uint64_t start = esp_timer_get_time();
  const uint64_t finish = start + MIC_WINDOW_MS * 1000ULL;
  uint64_t nextSample = start;

  // Target 100 readings in 50 ms. ADC remains on GPIO34 (ADC1 CH6).
  // Pacing is based on the microsecond timer, not on Bluetooth/I2S PCM.
  // Runs only in IDLE / ACTIVE; Bluetooth runs in other ESP32 tasks.
  while (esp_timer_get_time() < finish) {
    const uint64_t nowUs = esp_timer_get_time();
    if (nowUs < nextSample) continue;
    if (!readMicADC(raw)) {
      sensorFault("ADC timeout");
      return;
    }

    if (raw < minimum) minimum = raw;
    if (raw > maximum) maximum = raw;
    const float filtered = filterSample(raw);  // DSP equations are below C7.
    bassEnergy += filtered * filtered;
    ++count;
    nextSample += MIC_SAMPLE_PERIOD_US;
    // If anything delayed us by multiple samples, avoid catch-up bursts.
    const uint64_t afterRead = esp_timer_get_time();
    if (afterRead > nextSample + MIC_SAMPLE_PERIOD_US)
      nextSample = afterRead + MIC_SAMPLE_PERIOD_US;
  }

  if (count < 20) {
    sensorFault("too few samples");
    return;
  }
  micSamplesLastWindow = (uint16_t)count;
  soundLevel = maximum - minimum;
  bassRms = sqrtf(bassEnergy / (float)count);
  const float smoothing = bassRms > bassEnvelope ? BASS_ATTACK : BASS_RELEASE;
  bassEnvelope += smoothing * (bassRms - bassEnvelope);
  accumulateDisplayMeasurements();
  evaluateWindow(minimum, maximum, audioPlaying());
}

void evaluateWindow(int minimum, int maximum, bool playing) {
  // Raw fault decisions take priority over the filtered lighting response.
  if (!monitoring()) return;
  railCount = (maximum <= 20 || minimum >= 4075) ? railCount + 1 : 0;
  if (railCount >= 10) {
    sensorFault("ADC stuck at rail");
    return;
  }
  errorCount = (soundLevel >= ERROR_THRESHOLD) ? errorCount + 1 : 0;
  if (errorCount >= ERROR_CONFIRM_WINDOWS) {
    errorTripPp = soundLevel;
    sensorFault("microphone over limit");
    return;
  }

  // ACTIVE is based on microphone BASS and Bluetooth stream playing.
  if (state == IDLE_STATE) {
    highCount = (playing && bassEnvelope >= BASS_ENTER_RMS)
                    ? highCount + 1 : 0;
    lowCount = 0;
    if (highCount >= ACTIVE_CONFIRM_WINDOWS) {
      highCount = 0;
      transitionTo(ACTIVE_STATE);
      applyBassBrightness();
    }
  } else if (state == ACTIVE_STATE) {
    if (!playing) {
      setRingBrightness(0);
      highCount = 0;
      lowCount = 0;
      transitionTo(IDLE_STATE);
      return;
    }
    lowCount = (bassEnvelope <= BASS_EXIT_RMS) ? lowCount + 1 : 0;
    if (lowCount >= IDLE_CONFIRM_WINDOWS) {
      lowCount = 0;
      highCount = 0;
      transitionTo(IDLE_STATE);
    } else {
      applyBassBrightness();
    }
  }
}

// ===== C6. UART0 register I/O, DS3231 clock and event log =====
void setupUART() {
  // Keep the ESP32 boot console pins TX0=1 / RX0=3. APB=80 MHz, 115200 8N1.
  const uint32_t div16 = (80000000UL * 16UL + 57600UL) / 115200UL;
  REG_SET_BIT(UART_CONF0_REG(0), UART_TICK_REF_ALWAYS_ON);
  REG_CLR_BIT(UART_CONF0_REG(0), UART_PARITY_EN | UART_TX_FLOW_EN);
  REG_SET_FIELD(UART_CONF0_REG(0), UART_BIT_NUM, 3);
  REG_SET_FIELD(UART_CONF0_REG(0), UART_STOP_BIT_NUM, 1);
  REG_WRITE(UART_CLKDIV_REG(0), (div16 >> 4) | ((div16 & 15U) << UART_CLKDIV_FRAG_S));
}

void uartWriteText(const char* text) {
  const uint32_t started = millis();
  while (*text) {
    if (REG_GET_FIELD(UART_STATUS_REG(0), UART_TXFIFO_CNT) < 127)
      REG_WRITE(UART_FIFO_AHB_REG(0), (uint8_t)*text++);
    else if ((uint32_t)(millis() - started) >= 40) return;
  }
}

void logMessage(const char* format, ...) {
  char message[160];
  char output[240];
  va_list args;
  va_start(args, format);
  vsnprintf(message, sizeof(message), format, args);
  va_end(args);

  if (rtcStatus == RTC_VALID) {
    snprintf(output, sizeof(output), "%04u-%02u-%02u %02u:%02u:%02u | %s\r\n",
             (unsigned)rtcNow.year, (unsigned)rtcNow.month, (unsigned)rtcNow.day,
             (unsigned)rtcNow.hour, (unsigned)rtcNow.minute, (unsigned)rtcNow.second, message);
  } else {
    snprintf(output, sizeof(output), "uptime=%lus | %s\r\n",
             millis() / 1000UL, message);
  }
  uartWriteText(output);
}

// ------------------------ DS3231 RTC ------------------------------
void pollRTC(bool notify) {
  RTCStatus old = rtcStatus;
  rtcStatus = rtcRead(rtcNow);
  if (notify && rtcStatus != old) {
    if (rtcStatus == RTC_VALID)
      logMessage("RTC: ready; clock is running");
    else if (rtcStatus == RTC_UNSET)
      logMessage("RTC: clock unset; use TIME YYYY-MM-DD HH:MM:SS");
    else
      logMessage("RTC: offline; verify 3.3V, GND, SDA21, SCL22");
  }
}

void setupRTC() {
  if (!rtcBegin(RTC_SDA, RTC_SCL)) {
    rtcStatus = RTC_OFFLINE;
    logMessage("RTC: I2C bus could not initialize");
    return;
  }
  pollRTC(false);
  if (rtcStatus == RTC_UNSET && RTC_AUTO_SET_IF_UNSET) {
    if (rtcSetFromBuildTime(__DATE__, __TIME__)) {
      pollRTC(false);
      logMessage("RTC: initially set from compilation time; adjust using TIME command");
    } else {
      logMessage("RTC: first-time initialization failed");
    }
  }
  if (rtcStatus == RTC_VALID)
    logMessage("RTC: valid DS3231 time at 0x68");
  else if (rtcStatus == RTC_UNSET)
    logMessage("RTC: present but time unset; send TIME YYYY-MM-DD HH:MM:SS");
  else
    logMessage("RTC: not detected at 0x68 (other features will still work)");
  lastRtcPoll = millis();
}


// Additional utility: set or verify the clock from the USB monitor.
void parseUARTCommand(const char* command) {
  if (strncmp(command, "TIME ", 5) == 0) {
    RTCDateTime t;
    unsigned int y, m, d, h, mi, sec;
    char extra = 0;
    int count = sscanf(command + 5, "%u-%u-%u %u:%u:%u %c",
                       &y, &m, &d, &h, &mi, &sec, &extra);
    if (count != 6 || y < 2000 || y > 2199 || m > 255 || d > 255 ||
        h > 255 || mi > 255 || sec > 255) {
      logMessage("TIME format: TIME 2026-11-23 15:53:00");
      return;
    }
    t.year = y; t.month = m; t.day = d;
    t.hour = h; t.minute = mi; t.second = sec;
    if (!rtcSet(t)) {
      logMessage("RTC: could not set time (check module and valid date)");
      return;
    }
    pollRTC(false);
    logMessage(rtcStatus == RTC_VALID ? "RTC: time set" : "RTC: check readback");
    redrawScreen = true;
  } else if (strcmp(command, "TIME?") == 0) {
    pollRTC(false);
    if (rtcStatus == RTC_VALID) {
      logMessage("RTC: readback OK");
    } else {
      logMessage("RTC: no valid clock (status=%d)", (int)rtcStatus);
    }
  } else if (command[0] != '\0') {
    logMessage("Unknown command. Use TIME YYYY-MM-DD HH:MM:SS or TIME?");
  }
}

void processUARTInput() {
  uint8_t b;
  // Limit UART parsing work so it doesn't starve microphone/Bluetooth tasks.
  for (int i = 0; i < 48; ++i) {
    if (REG_GET_FIELD(UART_STATUS_REG(0), UART_RXFIFO_CNT) == 0) break;
    b = REG_READ(UART_FIFO_REG(0)) & 0xFFU;
    if (b == '\n' || b == '\r') {
      if (uartLength > 0) {
        uartInput[uartLength] = '\0';
        parseUARTCommand(uartInput);
        uartLength = 0;
      }
    } else if (b >= 32 && b <= 126) {
      if (uartLength < sizeof(uartInput) - 1)
        uartInput[uartLength++] = (char)b;
      else
        uartLength = 0; // discard overlong input
    }
  }
}


// ===== C7. One-minute TFT snapshot and live data =====
void startReportClock() {
  lastMinute = lastSensorLog = millis();
  minuteReading = 0;
  minuteNumber = 0;
}

void serviceReports(uint32_t now) {
  if (!monitoring()) return;

  // Print RTC timestamp and current state every 5 seconds
  if (now - lastSensorLog >= 5000U) {
    lastSensorLog = now;
    logMessage("%s", stateName(state));
  }

  // 60-second sensor report
  if (now - lastMinute >= MINUTE_MS) {
    lastMinute += MINUTE_MS;
    ++minuteNumber;
    minuteReading = measurementAverageReady ? displayedRawAvg : soundLevel;
    pollRTC(true);

    logMessage("60s REPORT #%lu | %s | ADC=%d p-p | bass333=%.1f RMS | PWM=%d",
               (unsigned long)minuteNumber, stateName(state), minuteReading,
               displayedBassAvg, ringDuty);

    redrawScreen = true;
  }
}

// -------- 333MS MEASUREMENT AVERAGING (DISPLAY ONLY) ------------
// Averaging P-P values preserves the acoustically useful amplitude metric.
// Averaging instantaneous ADC values would instead tend toward the MAX4466
// DC bias (~midscale) and would NOT represent sound loudness.
// A 50ms analysis window can straddle a 333ms averaging boundary, so its
// contribution is divided proportionally. Bass LED response remains at 50ms.
void accumulateDisplayMeasurements() {
  unsigned remainingMs = MIC_WINDOW_MS;
  while (remainingMs > 0U) {
    const unsigned capacity = MEASUREMENT_AVG_MS - avgAccumulatedMs;
    const unsigned portion = remainingMs < capacity ? remainingMs : capacity;

    adcWeightedSum += (uint32_t)soundLevel * portion;
    bassWeightedSum += bassRms * (float)portion;
    if (soundLevel > peakInAvgBlock) peakInAvgBlock = soundLevel;
    avgAccumulatedMs += portion;
    remainingMs -= portion;

    if (avgAccumulatedMs == MEASUREMENT_AVG_MS) {
      displayedRawAvg = (int)((adcWeightedSum + MEASUREMENT_AVG_MS / 2U) /
                              MEASUREMENT_AVG_MS);
      displayedRawPeak = peakInAvgBlock;
      displayedBassAvg = bassWeightedSum / (float)MEASUREMENT_AVG_MS;
      measurementAverageReady = true;

      adcWeightedSum = 0;
      bassWeightedSum = 0.0f;
      avgAccumulatedMs = 0;
      peakInAvgBlock = 0;
    }
  }
}


// =======================================================================
// END OF COURSE CONTROL LOGIC. Board support and extra features follow.
// =======================================================================

// S1. Board support: share SAR power with the ESP32 radio. No sample is read here.
#include <esp_private/sar_periph_ctrl.h>
void reserveAdcPower() {
  sar_periph_ctrl_adc_oneshot_power_acquire();
}

// S2. Display library support. C7 owns the sensor values and refresh timing.
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_GC9A01A.h>
Adafruit_GC9A01A tft(TFT_CS, TFT_DC, TFT_RST);

void setupDisplay() {
  SPI.begin(TFT_SCK, -1, TFT_MOSI, TFT_CS);
  tft.begin();
  tft.setRotation(0);
  drawScreen();
}

// RGB565 theme. Dark blue dashboard, legible status accent and RTC clock.
constexpr uint16_t UI_BG     = 0x0842; // navy
constexpr uint16_t UI_TEXT   = 0xF7BE; // pale white
constexpr uint16_t UI_DIM    = 0x8C71; // muted slate
constexpr uint16_t UI_BORDER = 0x2946;
constexpr uint16_t UI_BLUE   = 0x3D7F;
constexpr uint16_t UI_GREEN  = 0x4FCE;
constexpr uint16_t UI_YELLOW = 0xFEA0;
constexpr uint16_t UI_RED    = 0xF986;

uint16_t stateColor() {
  switch (state) {
    case OFF_STATE: return UI_TEXT;
    case IDLE_STATE: return UI_GREEN;
    case ACTIVE_STATE: return UI_YELLOW;
    case ERROR_STATE: return UI_RED;
  }
  return UI_TEXT;
}

void centeredText(const char* text, int16_t y, uint8_t size, uint16_t color) {
  int16_t x0, y0;
  uint16_t w, h;
  tft.setTextSize(size);
  tft.getTextBounds(text, 0, y, &x0, &y0, &w, &h);
  tft.setCursor((240 - (int)w) / 2 - x0, y);
  tft.setTextColor(color);
  tft.print(text);
}

void drawStaticDashboard() {
  tft.fillScreen(UI_BG); // full redraw only on state change / RTC command.
  tft.setTextWrap(false);
  tft.drawCircle(120, 120, 117, UI_BORDER);
  tft.drawCircle(120, 120, 115, UI_BORDER);
  centeredText("CPE301 AUDIO", 24, 1, UI_DIM);
  tft.drawFastHLine(73, 44, 94, UI_BORDER);

  tft.fillRoundRect(48, 53, 144, 32, 13, stateColor());
  centeredText(state == OFF_STATE ? "System OFF" : stateName(state), 61, 2, UI_BG);
  if (monitoring()) {
    centeredText("MICROPHONE / ADC P-P", 110, 1, UI_DIM);
    tft.drawRoundRect(47, 162, 146, 14, 6, UI_BORDER);
  } else if (state == ERROR_STATE) {
    char reason[32];
    snprintf(reason, sizeof(reason), "ERROR: %s", faultText);
    centeredText(reason, 110, 1, UI_RED);
    centeredText("PRESS RESET", 133, 2, UI_TEXT);
    char info[36] = "RING OFF";
    if (errorTripPp > 0) snprintf(info, sizeof(info), "TRIP: %d LIMIT: %d", errorTripPp, ERROR_THRESHOLD);
    centeredText(info, 162, 1, UI_DIM);
  } else {
    centeredText("STANDBY", 123, 2, UI_TEXT);
    centeredText("PRESS ON", 153, 1, UI_DIM);
  }
}

void drawScreen() {
  if (redrawScreen) {
    drawStaticDashboard();
    redrawScreen = false;
  }
  tft.fillRect(30, 91, 180, 12, UI_BG);
  char bt[30];
  snprintf(bt, sizeof(bt), "BT: %s", audioStatus());
  centeredText(bt, 92, 1, audioConnected() ? UI_BLUE : UI_DIM);
  if (monitoring()) {
    tft.fillRect(51, 125, 138, 32, UI_BG);
    char mic[12] = "--";
    if (measurementAverageReady) snprintf(mic, sizeof(mic), "%d", displayedRawAvg);
    centeredText(mic, 129, 3, UI_TEXT);
    tft.fillRect(49, 164, 142, 10, UI_BG);
    int bar = (displayedRawAvg * 140) / ERROR_THRESHOLD;
    if (bar > 140) bar = 140;
    if (bar > 0) tft.fillRoundRect(50, 165, bar < 6 ? 6 : bar, 8, 3, stateColor());
    char summary[42];
    if (minuteNumber > 0)
      snprintf(summary, sizeof(summary), "M%lu:%d  PEAK:%d", (unsigned long)minuteNumber,
               minuteReading, displayedRawPeak);
    else
      snprintf(summary, sizeof(summary), "333ms AVG  PEAK:%d", displayedRawPeak);
    tft.fillRect(35, 178, 170, 11, UI_BG);
    centeredText(summary, 179, 1, UI_DIM);
  }
  // RTC footer
  tft.fillRect(42, 191, 156, 26, UI_BG);
  tft.fillRect(55, 215, 130, 11, UI_BG);
  char timeText[16];
  char dateText[18];
  if (rtcStatus == RTC_VALID) {
    snprintf(timeText, sizeof(timeText), "%02u:%02u:%02u",
             (unsigned)rtcNow.hour, (unsigned)rtcNow.minute,
             (unsigned)rtcNow.second);
    snprintf(dateText, sizeof(dateText), "%04u-%02u-%02u",
             (unsigned)rtcNow.year, (unsigned)rtcNow.month,
             (unsigned)rtcNow.day);
    centeredText(timeText, 191, 2, UI_TEXT);
    centeredText(dateText, 214, 1, UI_DIM);
  } else if (rtcStatus == RTC_UNSET) {
    centeredText("SET CLOCK", 192, 2, UI_YELLOW);
    centeredText("TIME via USB", 215, 1, UI_DIM);
  } else {
    centeredText("RTC OFFLINE", 192, 2, UI_RED);
    centeredText("CHECK SDA/SCL", 215, 1, UI_DIM);
  }
}


// S3. Outside the course requirements: microphone band-pass DSP, 40-200 Hz.
// RBJ cookbook biquads: each stage is a Butterworth 2nd-order filter.
// High-pass removes the MAX4466 DC bias and low frequencies; low-pass
// suppresses most vocal/treble energy. At 2 kHz, Nyquist = 1 kHz.
// These are digital filters on MAX4466 ADC values, not I2S audio samples.
struct Biquad {
  float b0 = 0, b1 = 0, b2 = 0, a1 = 0, a2 = 0;
  float z1 = 0, z2 = 0;

  void configure(float cutoffHz, bool highPass) {
    const float q = 0.70710678f; // 2nd-order Butterworth Q
    const float w0 = 6.28318530718f * cutoffHz / MIC_SAMPLE_RATE_HZ;
    const float cw = cosf(w0);
    const float sw = sinf(w0);
    const float alpha = sw / (2.0f * q);
    const float a0 = 1.0f + alpha;
    const float scale = highPass ? (1.0f + cw) * 0.5f
                                 : (1.0f - cw) * 0.5f;
    b0 = scale / a0;
    b1 = (highPass ? -2.0f : 2.0f) * scale / a0;
    b2 = scale / a0;
    a1 = (-2.0f * cw) / a0;
    a2 = (1.0f - alpha) / a0;
    clear();
  }

  float process(float sample) {
    // Transposed direct-form II, persistent state across sample windows.
    const float result = b0 * sample + z1;
    z1 = b1 * sample - a1 * result + z2;
    z2 = b2 * sample - a2 * result;
    return result;
  }

  void clear() { z1 = 0.0f; z2 = 0.0f; }
};

Biquad bassHighPass;
Biquad bassLowPass;

void setupBassFilter() {
  bassHighPass.configure(BASS_HIGH_PASS_HZ, true);
  bassLowPass.configure(BASS_LOW_PASS_HZ, false);
}


float filterSample(int raw) {
  return bassLowPass.process(bassHighPass.process((float)raw));
}
void clearBassFilter() {
  bassHighPass.clear();
  bassLowPass.clear();
}

// S4. Outside the course requirements: A2DP, remote media controls and blue LED.
// The phone can decline a remote command. A pause request does not disconnect it.
bool syncAudio(State old) {
  if (state == OFF_STATE) {
    if (audioEnabled) audioStop();
    audioEnabled = false;
    audioPausedForError = false;
  } else if (state == ERROR_STATE) {
    if (audioEnabled && audioPlaying()) {
      audioPausedForError = audioPause();
      lastErrorPause = millis();
      logMessage(audioPausedForError ? "AVRCP PAUSE requested" : "AVRCP PAUSE unavailable");
    }
  } else if (!audioEnabled) {
    audioEnabled = audioStart();
    if (!audioEnabled) return false;
  } else if (old == ERROR_STATE && audioPausedForError) {
    if (AUTO_RESUME_AFTER_RESET && audioResume()) logMessage("AVRCP PLAY requested");
    else {
      audioClearPauseRequest();
      logMessage("Press PLAY on source if needed");
    }
    audioPausedForError = false;
  }
  return true;
}

void serviceAudioPause() {
  const uint32_t now = millis();
  if (state == ERROR_STATE && audioEnabled && audioPlaying() &&
      now - lastErrorPause >= ERROR_PAUSE_RETRY_MS) {
    lastErrorPause = now;
    if (audioPause()) audioPausedForError = true;
  }
}

void updateBluetoothStatus() {
  unsigned long now = millis();
  if (audioEnabled) {
    // Blue LED blinks while disconnected and stays on while linked.
    bool blueOn = audioConnected() || ((now % 1000UL) < 500UL);
    setGPIO(LED_BT, blueOn);
  } else {
    setGPIO(LED_BT, false);
  }

  if (now - lastBtLog >= 250) {
    lastBtLog = now;
    const char* status = audioStatus();
    if (strcmp(status, previousBt) != 0) {
      strncpy(previousBt, status, sizeof(previousBt) - 1);
      previousBt[sizeof(previousBt) - 1] = '\0';
      logMessage("BLUETOOTH: %s", status);
    }
  }
}
