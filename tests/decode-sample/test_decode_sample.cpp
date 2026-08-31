// Integration test: decodes the real-world sample in samples/sample-1.ac3
// with this library and, when the `ffmpeg` tool is available on PATH,
// cross-checks the result (per channel, both full discrete and
// downmixed to stereo/mono) against ffmpeg's own AC-3 decode - a real
// reference-decoder comparison, not just a "doesn't crash" smoke test.
//
// This library decodes channels in AC-3 bitstream order [L, C, R, SL,
// SR] (+ LFE last); ffmpeg's WAV output uses the Microsoft/WAVE 5.1
// channel order [L, R, C, LFE, SL, SR], so channels are remapped before
// comparing.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "AC3.h"
#include "Wav.h"

#ifndef AC3_SAMPLE_PATH
#define AC3_SAMPLE_PATH "samples/sample-1.ac3"
#endif
#ifndef AC3_TMP_DIR
#define AC3_TMP_DIR "."
#endif

static int gFailures = 0;
#define CHECK(cond)                                                  \
  do {                                                               \
    if (!(cond)) {                                                   \
      gFailures++;                                                   \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
    }                                                                \
  } while (0)

static std::vector<uint8_t> readFile(const std::string& path) {
  std::vector<uint8_t> data;
  FILE* f = fopen(path.c_str(), "rb");
  if (!f) return data;
  fseek(f, 0, SEEK_END);
  long sz = ftell(f);
  fseek(f, 0, SEEK_SET);
  data.resize((size_t)sz);
  size_t got = fread(data.data(), 1, (size_t)sz, f);
  fclose(f);
  data.resize(got);
  return data;
}

static bool ffmpegAvailable() {
  return std::system("ffmpeg -version > /dev/null 2>&1") == 0;
}

// Decodes up to 'maxFrames' AC-3 frames from 'data', writing full
// discrete PCM (remapped to WAV channel order) interleaved into 'out'.
// Returns the acmod/lfeon/channel/sample-rate actually found.
struct DecodeInfo {
  int acmod = -1;
  bool lfeon = false;
  int channels = 0;
  int sampleRate = 0;
  int framesDecoded = 0;
};

static DecodeInfo decodeToWavOrder(const std::vector<uint8_t>& data,
                                    int maxFrames,
                                    std::vector<int16_t>& outInterleaved) {
  DecodeInfo info;
  ac3::AC3Decoder dec;
  dec.reset();
  size_t pos = 0;
  int framesDone = 0;
  while (pos + 6 <= data.size() && framesDone < maxFrames) {
    int frameSize = dec.parseHeader(data.data() + pos, (int)(data.size() - pos));
    if (frameSize <= 0) {
      pos++;  // resync byte by byte
      continue;
    }
    if (pos + (size_t)frameSize > data.size()) break;

    int ch = dec.channelCount();
    int nfchans = dec.header().numFbwChannels;
    bool lfeon = dec.header().lfeon;
    if (info.acmod < 0) {
      info.acmod = dec.header().acmod;
      info.lfeon = lfeon;
      info.channels = ch;
      info.sampleRate = dec.header().sampleRate;
    }

    ac3::sample_t storage[ac3::kAc3MaxChannels][ac3::kAc3BlockSamples];
    ac3::sample_t* ptrs[ac3::kAc3MaxChannels];
    for (int c = 0; c < ch; c++) ptrs[c] = storage[c];

    for (int b = 0; b < ac3::kAc3BlocksPerFrame; b++) {
      if (!dec.decodeBlock(ptrs)) break;
      // Remap bitstream order [L,(C),(R),(SL),(SR),(LFE)] to WAV/ffmpeg
      // order [L,R,C,LFE,SL,SR] for whichever of those this acmod has.
      for (int s = 0; s < ac3::kAc3BlockSamples; s++) {
        auto clamp16 = [](ac3::sample_t v) -> int16_t {
          if (v > 1.0f) v = 1.0f;
          if (v < -1.0f) v = -1.0f;
          return (int16_t)(v * 32767.0f);
        };
        // Index helpers into bitstream-order channels for this acmod.
        int iL = 0, iC = -1, iR = -1, iSL = -1, iSR = -1, iLfe = -1;
        switch (info.acmod) {
          case ac3::kModeDualMono: iR = 1; break;
          case ac3::kModeMono: break;
          case ac3::kModeStereo: iR = 1; break;
          case ac3::kMode3F: iC = 1; iR = 2; break;
          case ac3::kMode2F1R: iR = 1; iSL = 2; break;
          case ac3::kMode3F1R: iC = 1; iR = 2; iSL = 3; break;
          case ac3::kMode2F2R: iR = 1; iSL = 2; iSR = 3; break;
          case ac3::kMode3F2R: iC = 1; iR = 2; iSL = 3; iSR = 4; break;
        }
        if (lfeon) iLfe = nfchans;

        int16_t L = clamp16(storage[iL][s]);
        int16_t R = iR >= 0 ? clamp16(storage[iR][s]) : L;
        int16_t C = iC >= 0 ? clamp16(storage[iC][s]) : 0;
        int16_t LFE = iLfe >= 0 ? clamp16(storage[iLfe][s]) : 0;
        int16_t SL = iSL >= 0 ? clamp16(storage[iSL][s]) : 0;
        int16_t SR = iSR >= 0 ? clamp16(storage[iSR][s]) : (iSL >= 0 ? SL : 0);

        outInterleaved.push_back(L);
        outInterleaved.push_back(R);
        outInterleaved.push_back(C);
        outInterleaved.push_back(LFE);
        outInterleaved.push_back(SL);
        outInterleaved.push_back(SR);
      }
    }
    framesDone++;
    pos += (size_t)frameSize;
  }
  info.framesDecoded = framesDone;
  return info;
}

// Pearson correlation between two equal-length int16 sequences.
static double correlation(const int16_t* a, const int16_t* b, size_t n) {
  if (n == 0) return 0;
  double sa = 0, sb = 0;
  for (size_t i = 0; i < n; i++) { sa += a[i]; sb += b[i]; }
  double ma = sa / n, mb = sb / n;
  double num = 0, da = 0, db = 0;
  for (size_t i = 0; i < n; i++) {
    double xa = a[i] - ma, xb = b[i] - mb;
    num += xa * xb;
    da += xa * xa;
    db += xb * xb;
  }
  if (da < 1e-9 || db < 1e-9) return (da < 1e-9 && db < 1e-9) ? 1.0 : 0.0;
  return num / std::sqrt(da * db);
}

int main() {
  std::vector<uint8_t> data = readFile(AC3_SAMPLE_PATH);
  CHECK(!data.empty());
  if (data.empty()) {
    printf("Could not read sample file at %s - skipping test\n", AC3_SAMPLE_PATH);
    return gFailures ? 1 : 0;
  }
  printf("Loaded %s: %zu bytes\n", AC3_SAMPLE_PATH, data.size());

  // Decode ~5 seconds worth of frames (48000/1536 ~= 31.25 frames/sec).
  const int kMaxFrames = 160;
  std::vector<int16_t> mine;
  DecodeInfo info = decodeToWavOrder(data, kMaxFrames, mine);

  printf("Decoded acmod=%d lfeon=%d channels=%d sampleRate=%d frames=%d\n",
         info.acmod, info.lfeon, info.channels, info.sampleRate,
         info.framesDecoded);

  CHECK(info.framesDecoded > 0);
  CHECK(info.sampleRate == 48000);
  CHECK(info.channels == 6);       // 3F2R + LFE, per this sample's header
  CHECK(info.acmod == ac3::kMode3F2R);
  CHECK(info.lfeon == true);

  // Non-silence / numerical sanity over the whole decode.
  bool anyNonZero = false;
  for (int16_t v : mine) if (v != 0) { anyNonZero = true; break; }
  CHECK(anyNonZero);

  if (!ffmpegAvailable()) {
    printf(
        "ffmpeg not found on PATH - skipping reference-decoder "
        "comparison (structural checks above still ran)\n");
  } else {
    std::string refPath = std::string(AC3_TMP_DIR) + "/ac3_test_ref.wav";
    double seconds = (double)kMaxFrames * ac3::kAc3MaxFrameSamples /
                      ac3::kAc3BlocksPerFrame / info.sampleRate * 6;
    // (kAc3MaxFrameSamples already = blocksPerFrame*blockSamples, so:)
    seconds = (double)kMaxFrames * ac3::kAc3MaxFrameSamples / info.sampleRate;

    char cmd[1024];
    snprintf(cmd, sizeof(cmd),
             "ffmpeg -y -v error -i \"%s\" -t %.3f -ar %d -acodec pcm_s16le "
             "\"%s\"",
             AC3_SAMPLE_PATH, seconds, info.sampleRate, refPath.c_str());
    int rc = std::system(cmd);
    CHECK(rc == 0);

    WavFile ref;
    bool readOk = wavRead(refPath, ref);
    CHECK(readOk);

    if (readOk) {
      printf("Reference (ffmpeg) WAV: %d channels, %d Hz, %zu frames\n",
             ref.channels, ref.sampleRate, ref.frameCount());
      CHECK(ref.channels == 6);
      CHECK(ref.sampleRate == info.sampleRate);

      size_t mineFrames = mine.size() / 6;
      size_t n = std::min(mineFrames, ref.frameCount());
      // Skip the first block (256 frames): the IMDCT overlap-add filter
      // needs one block of history before its output is meaningful, and
      // different decoders may prime that history slightly differently.
      size_t skip = std::min<size_t>(256, n > 256 ? n - 256 : 0);
      CHECK(n > skip + 1000);  // enough data left to correlate meaningfully

      static const char* kChannelNames[6] = {"L", "R", "C", "LFE", "SL", "SR"};
      for (int ch = 0; ch < 6; ch++) {
        std::vector<int16_t> a(n - skip), b(n - skip);
        for (size_t i = skip; i < n; i++) {
          a[i - skip] = mine[i * 6 + ch];
          b[i - skip] = ref.interleaved[i * 6 + ch];
        }
        double corr = correlation(a.data(), b.data(), a.size());
        printf("  channel %-3s correlation vs ffmpeg reference: %+.4f\n",
               kChannelNames[ch], corr);
        CHECK(corr > 0.9);
      }
    }

    // Downmix comparison: run the AC3Decoder facade with
    // setOutputChannels(2) / setOutputChannels(1) and compare against
    // ffmpeg's own "-ac 2" / "-ac 1" downmix of the same material - this
    // validates ac3::AC3Downmix's mixing equations, not just the core
    // decode.
    for (int targetCh = 2; targetCh >= 1; targetCh--) {
      std::vector<int16_t> mixedMine;
      AC3Decoder facade;
      facade.setOutputChannels(targetCh);
      facade.setPCMCallback(
          [](const int16_t* pcm, int frameCount, int channels, int,
             void* ref) {
            auto* out = (std::vector<int16_t>*)ref;
            out->insert(out->end(), pcm, pcm + frameCount * channels);
          },
          &mixedMine);
      facade.begin();
      size_t bytesToFeed =
          std::min<size_t>(data.size(), (size_t)(kMaxFrames * 4096));
      facade.write(data.data(), bytesToFeed);

      std::string mixRefPath = std::string(AC3_TMP_DIR) +
                                "/ac3_test_ref_" + std::to_string(targetCh) +
                                "ch.wav";
      char mixCmd[1024];
      snprintf(mixCmd, sizeof(mixCmd),
               "ffmpeg -y -v error -i \"%s\" -t %.3f -ar %d -ac %d "
               "-acodec pcm_s16le \"%s\"",
               AC3_SAMPLE_PATH, seconds, info.sampleRate, targetCh,
               mixRefPath.c_str());
      CHECK(std::system(mixCmd) == 0);

      WavFile mixRef;
      bool mixReadOk = wavRead(mixRefPath, mixRef);
      CHECK(mixReadOk);
      if (mixReadOk) {
        CHECK(mixRef.channels == targetCh);
        size_t mineFrames = mixedMine.size() / targetCh;
        size_t n = std::min(mineFrames, mixRef.frameCount());
        size_t skip = std::min<size_t>(256, n > 256 ? n - 256 : 0);
        CHECK(n > skip + 1000);
        for (int ch = 0; ch < targetCh; ch++) {
          std::vector<int16_t> a(n - skip), b(n - skip);
          for (size_t i = skip; i < n; i++) {
            a[i - skip] = mixedMine[i * targetCh + ch];
            b[i - skip] = mixRef.interleaved[i * targetCh + ch];
          }
          double corr = correlation(a.data(), b.data(), a.size());
          printf(
              "  %dch downmix, channel %d correlation vs ffmpeg -ac %d: "
              "%+.4f\n",
              targetCh, ch, targetCh, corr);
          CHECK(corr > 0.9);
        }
      }
    }
  }

  if (gFailures == 0) {
    printf("ALL DECODE-SAMPLE TESTS PASSED\n");
    return 0;
  }
  printf("%d DECODE-SAMPLE TEST CHECK(S) FAILED\n", gFailures);
  return 1;
}
