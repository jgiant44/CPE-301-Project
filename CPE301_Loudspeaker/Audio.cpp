// CPE 301
// Group 44
// James Giant
// Chantal Ebonia
// EXTRA: Bluetooth Classic, AVRCP and I2S playback (outside the course topics).
// CPE 301 Bluetooth audio module.
// Uses the Phil Schatzmann ESP32-A2DP + ESP_I2S audio path.
// Arduino-ESP32 3.3.12.  Keep the I2S data line on GPIO27.

#include "esp32-hal-alloc-bt-classic-mem.h"
#include <Arduino.h>
#include <ESP_I2S.h>
#include <BluetoothA2DPSink.h>
#include "Audio.h"

static constexpr int AUDIO_BCLK = 26;
static constexpr int AUDIO_LRCK = 25;
static constexpr int AUDIO_DOUT = 27;

static I2SClass i2s;
static BluetoothA2DPSink bluetooth(i2s);
static bool i2sReady = false;
static bool bluetoothRunning = false;
static bool pauseRequested = false;

bool audioStart() {
  if (bluetoothRunning) return true;

  if (!i2sReady) {
    i2s.setPins(AUDIO_BCLK, AUDIO_LRCK, AUDIO_DOUT);
    if (!i2s.begin(I2S_MODE_STD, 44100,
                   I2S_DATA_BIT_WIDTH_16BIT,
                   I2S_SLOT_MODE_STEREO,
                   I2S_STD_SLOT_BOTH)) {
      return false;
    }
    i2sReady = true;
  }

  bluetooth.start("CPE301_Speaker");
  bluetoothRunning = true;
  pauseRequested = false;
  return true;
}

void audioStop() {
  if (!bluetoothRunning) return;
  // OFF explicitly disconnects. ERROR must NOT call this function.
  bluetooth.end(false);
  bluetoothRunning = false;
  pauseRequested = false;
}

// AVRCP remote controls the source player; the A2DP link stays connected.

bool audioPause() {
  if (!bluetoothRunning || !audioConnected() || !bluetooth.is_avrc_connected())
    return false;
  bluetooth.pause();
  pauseRequested = true;
  return true;
}

bool audioResume() {
  if (!bluetoothRunning || !audioConnected() || !bluetooth.is_avrc_connected())
    return false;
  bluetooth.play();
  pauseRequested = false;
  return true;
}

void audioClearPauseRequest() {
  pauseRequested = false;
}

bool audioConnected() {
  return bluetoothRunning &&
         bluetooth.get_connection_state() == ESP_A2D_CONNECTION_STATE_CONNECTED;
}

bool audioPlaying() {
  return bluetoothRunning &&
         bluetooth.get_audio_state() == ESP_A2D_AUDIO_STATE_STARTED;
}

const char* audioStatus() {
  if (!bluetoothRunning) return "OFF";
  if (pauseRequested && audioConnected())
    return audioPlaying() ? "PAUSE SENT" : "PAUSED";
  if (audioPlaying()) return "PLAYING";
  if (audioConnected()) return "CONNECTED";
  return "PAIR PHONE";
}
