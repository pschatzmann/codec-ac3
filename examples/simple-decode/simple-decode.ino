// Minimal AC-3 decode example for ESP32 / RP2040.
//
// Feeds raw AC-3 elementary-stream bytes (e.g. read from SD, from a WAV/
// AC3 file, or extracted from a .ac3/.eac3/SPDIF capture) into AC3Decoder
// and prints basic stats for the decoded PCM. Replace readAc3Bytes() with
// your actual data source (SD card, WiFi/HTTP stream, PROGMEM array...).
//
// To play the audio instead of just inspecting it, forward the PCM
// delivered in onPcm() to your I2S output (e.g. the ESP32 I2S driver, the
// RP2040 I2S library, or an AudioTools I2SStream).

#include "AC3Decoder.h"

AC3Decoder decoder;

// Replace this with your real AC-3 byte source.
size_t readAc3Bytes(uint8_t* buf, size_t maxLen) {
  (void)buf;
  (void)maxLen;
  return 0;  // no data in this stub
}

void onPcm(const int16_t* pcm, int frameCount, int channels, int sampleRate,
           void* ref) {
  (void)ref;
  static uint32_t blocks = 0;
  blocks++;
  if (blocks % 100 == 1) {
    Serial.printf("decoded block %u: %d frames, %d channels, %d Hz\n",
                  (unsigned)blocks, frameCount, channels, sampleRate);
    // First interleaved frame, first channel:
    Serial.printf("  sample[0] = %d\n", pcm[0]);
  }
  // TODO: write pcm[0 .. frameCount*channels) to your I2S output here.
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  decoder.setPCMCallback(onPcm);
  // Uncomment to always receive stereo, downmixing 5.1/3.0/etc. as needed:
  // decoder.setOutputChannels(2);
  decoder.begin();
}

void loop() {
  uint8_t buf[512];
  size_t n = readAc3Bytes(buf, sizeof(buf));
  if (n > 0) {
    decoder.write(buf, n);
  } else {
    delay(10);
  }
}
