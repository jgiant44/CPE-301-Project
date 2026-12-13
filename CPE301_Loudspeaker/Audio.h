// CPE 301
// Group 44
// James Giant
// Chantal Ebonia
// EXTRA: Bluetooth Classic, AVRCP and I2S playback (outside the course controls).
#pragma once

// Bluetooth/I2S functions called by the CPE 301 application.
// All A2DP and I2S library handling stays in Audio.cpp.

bool audioStart();
void audioStop();
bool audioPause();        // AVRCP PAUSE; keep the source connected
bool audioResume();       // AVRCP PLAY; keep the source connected
void audioClearPauseRequest();
bool audioConnected();
bool audioPlaying();
const char* audioStatus();
