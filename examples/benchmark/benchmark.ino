// AC-3 decoder performance benchmark for microcontrollers.
//
// Repeatedly decodes an embedded ~0.64-second clip of real AC-3 audio
// (ac3_test_clip.h, a real excerpt - not synthetic silence, so it
// exercises the actual bit-allocation/mantissa-decode cost) and reports
// wall-clock decode time against the audio's own real-time duration, so
// you can tell whether a given board can keep up with real-time
// playback and by how much margin.
//
// Real-time factor = decode wall time / audio duration
//   < 1.0  => faster than real time (decoder keeps up, with headroom)
//   >= 1.0 => decoder is too slow; real-time playback would underrun
//
// Flash a board, open the Serial monitor at 115200 baud, and compare
// the printed real-time factor across boards. Only uses Serial.print()/
// println() (no Serial.printf()), so it builds on any Arduino core.

#include "AC3Decoder.h"
#include "ac3_test_clip.h"

// How many times to loop over the embedded clip. Raise it for more
// stable statistics on a fast board; lower it if a run takes too long
// on a slow one (each repeat is ~0.64s of audio to decode).
#define BENCHMARK_REPEATS 40

// 0 = full discrete output (the source's own channel count).
// 1 = downmix to mono. 2 = downmix to stereo.
// Downmixing is done pre-IMDCT (see README's "Downmixing" section), so
// it cuts real decode work, not just a post-processing step - set this
// to 1 or 2 to measure how much that alone helps a slow (e.g. FPU-less)
// board close the real-time gap seen with discrete 5.1 output.
#define BENCHMARK_OUTPUT_CHANNELS 0

AC3Decoder decoder;

static unsigned long blocksDecoded = 0;
// XORed into from the callback so the whole decode chain can't be
// optimized away as unused/dead code by an aggressive compiler.
static uint16_t checksum = 0;

void onPcm(const int16_t* pcm, int frameCount, int channels, int, void*) {
  blocksDecoded++;
  checksum ^= (uint16_t)pcm[0] ^ (uint16_t)pcm[(frameCount - 1) * channels];
}

void setup() {
  Serial.begin(115200);
  unsigned long serialWaitStart = millis();
  while (!Serial && millis() - serialWaitStart < 3000) {
  }
  delay(300);

  Serial.println();
  Serial.println(F("=== AC-3 decoder performance benchmark ==="));
  Serial.print(F("Clip: "));
  Serial.print(AC3_TEST_CLIP_LEN);
  Serial.print(F(" bytes (~0.64s of real 5.1 content), "));
  Serial.print(BENCHMARK_REPEATS);
  Serial.println(F(" repeats"));

  decoder.setPCMCallback(onPcm);
#if BENCHMARK_OUTPUT_CHANNELS != 0
  decoder.setOutputChannels(BENCHMARK_OUTPUT_CHANNELS);
#endif
  if (!decoder.begin()) {
    Serial.println(F("decoder.begin() failed (out of memory?) - aborting"));
    while (true) delay(1000);
  }

  // Warm-up pass: primes the decoder's persistent state (exponent/delay
  // history) and tells us the stream's sample rate/channel count, without
  // counting toward the timed measurement below.
  decoder.write(ac3_test_clip, AC3_TEST_CLIP_LEN);
  int sampleRate = decoder.sampleRate();
  int channels = decoder.channels();
  blocksDecoded = 0;
  checksum = 0;

  if (sampleRate <= 0 || channels <= 0) {
    Serial.println(F("Failed to decode the embedded clip - aborting"));
    while (true) delay(1000);
  }
  Serial.print(F("Stream: "));
  Serial.print(sampleRate);
  Serial.print(F(" Hz, "));
  Serial.print(channels);
#if BENCHMARK_OUTPUT_CHANNELS != 0
  Serial.println(F(" channel(s) (downmixed)"));
#else
  Serial.println(F(" channel(s) (discrete)"));
#endif
  Serial.println(F("Running..."));

  unsigned long startUs = micros();
  for (int i = 0; i < BENCHMARK_REPEATS; i++) {
    decoder.write(ac3_test_clip, AC3_TEST_CLIP_LEN);
    if ((i + 1) % 10 == 0) {
      Serial.print(F("  "));
      Serial.print(i + 1);
      Serial.print(F("/"));
      Serial.print(BENCHMARK_REPEATS);
      Serial.println(F(" repeats done"));
    }
  }
  unsigned long elapsedUs = micros() - startUs;

  double audioSeconds =
      (double)blocksDecoded * ac3::kAc3BlockSamples / sampleRate;
  double decodeSeconds = elapsedUs / 1e6;
  double realTimeFactor = decodeSeconds / audioSeconds;
  double blockBudgetUs = 1e6 * ac3::kAc3BlockSamples / sampleRate;
  double avgBlockUs = (double)elapsedUs / blocksDecoded;

  Serial.println();

  Serial.print(F("Blocks decoded:    "));
  Serial.println(blocksDecoded);

  Serial.print(F("Audio duration:    "));
  Serial.print(audioSeconds, 3);
  Serial.println(F(" s"));

  Serial.print(F("Decode wall time:  "));
  Serial.print(decodeSeconds, 3);
  Serial.println(F(" s"));

  Serial.print(F("Avg time / block:  "));
  Serial.print(avgBlockUs, 1);
  Serial.print(F(" us  (real-time budget: "));
  Serial.print(blockBudgetUs, 1);
  Serial.println(F(" us)"));

  Serial.print(F("Real-time factor:  "));
  Serial.print(realTimeFactor, 3);
  Serial.println(F("x"));

  Serial.println();
  if (realTimeFactor < 1.0) {
    Serial.print(F("PASS - decodes faster than real time ("));
    Serial.print(1.0 / realTimeFactor, 1);
    Serial.println(F("x headroom)"));
  } else {
    Serial.print(F("FAIL - decoder is "));
    Serial.print(realTimeFactor, 1);
    Serial.println(F("x too slow for real-time playback"));
  }

  Serial.print(F("(checksum 0x"));
  Serial.print(checksum, HEX);
  Serial.println(F(", ignore - just prevents dead-code elimination)"));
}

void loop() {}
