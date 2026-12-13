# CPE-301-Project
CPE 301 repository for grading
# CPE 301 Final Project — Bluetooth Loudspeaker

**Group 44**  
James Giant and Chantal Ebonia

- [Watch our speaker demo](https://www.youtube.com/watch?v=GCoGp49ZsKU)

## What we built

We built a Bluetooth loudspeaker with a light show that follows the bass in the music. We reused woofers and tweeters from JBL speakers, built a passive crossover for each channel, and 3D printed the enclosure. The ESP32 receives Bluetooth audio and sends it over I²S to a PCM5102 DAC. An XH-M562 amplifier drives the speakers.

We used a MAX4466 microphone to pick up the sound coming out of the speaker. The ESP32 filters the microphone signal between 40 and 200 Hz and uses the filtered level to control the brightness of eight LEDs. We check the raw microphone signal separately for excessive input.

## How it works

| State | LED | What happens |

| OFF | White | The board still has power. Bluetooth, microphone sampling, and the light show are off. |
| IDLE | Green | The microphone is running and the light show is off. Music can still play. |
| ACTIVE | Yellow | Music is playing and the brightness of the lights follows the bass level. |
| ERROR | Red | The light show shuts off and the ESP32 requests a pause if music is playing. Turn down the volume and press RESET to return to IDLE. |

The separate blue LED flashes while waiting for a Bluetooth connection and stays on once connected. The TFT shows the state and microphone reading. In IDLE and ACTIVE, the Serial Monitor prints the RTC timestamp and state every five seconds. Once a minute, the TFT holds a microphone reading that matches the ADC value in the corresponding `60s REPORT`.

## Where to find the code

Open `CPE301_Loudspeaker.ino` in the Arduino IDE. Keep `Audio.cpp`, `Audio.h`, `RTC.cpp`, and `RTC.h` in the same sketch folder. Sections C1 through C7 cover the course requirements, including the start-button interrupt, state machine, register-level GPIO, ADC, PWM, UART, and one-minute reporting. The display, audio, and other supporting code are labeled separately.

We built the sketch for an ESP32-WROOM using **ESP32 Dev Module** and Arduino-ESP32 **3.3.12**. The audio uses ESP32-A2DP, and the display uses Adafruit GC9A01A, Adafruit GFX Library, and Adafruit BusIO. Set the Serial Monitor to **115200 baud**. After pressing ON, connect to **CPE301_Speaker**.

## What fixed the audio

During testing, music would cut in and out even when the diagnostic counters showed zero dropped packets. We tried changing the buffering, testing different audio code, and swapping ESP32 boards. Moving the I²S data line from GPIO22 to GPIO27 cleared up the playback. We kept the bit clock on GPIO26 and word select on GPIO25. We did not confirm why the original pin assignment caused the issue.
