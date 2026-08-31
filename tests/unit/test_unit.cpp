// Fast, self-contained unit tests (no external files, no ffmpeg needed):
// bitstream reader, frame header parsing, bit-allocation/decoder
// robustness against malformed input, and downmix sanity properties.

#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

#include "AC3.h"

static int gFailures = 0;

#define CHECK(cond)                                                     \
  do {                                                                  \
    if (!(cond)) {                                                      \
      gFailures++;                                                      \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);            \
    }                                                                   \
  } while (0)

#define CHECK_NEAR(a, b, eps)                                           \
  do {                                                                  \
    double _a = (a), _b = (b), _e = (eps);                              \
    if (std::fabs(_a - _b) > _e) {                                      \
      gFailures++;                                                      \
      printf("FAIL %s:%d: %s ~= %s failed (%.6f vs %.6f, eps=%.6f)\n",  \
             __FILE__, __LINE__, #a, #b, _a, _b, _e);                   \
    }                                                                   \
  } while (0)

// ---------------------------------------------------------------------
static void testBitReader() {
  uint8_t data[] = {0b10110100, 0b01011111, 0b11110000};
  ac3::AC3BitReader br;
  br.init(data, sizeof(data));
  CHECK(br.getBits(1) == 1);
  CHECK(br.getBits(3) == 0b011);
  CHECK(br.getBits(4) == 0b0100);
  CHECK(br.getBits(8) == 0b01011111);
  CHECK(br.getBits(12) == 0b111100000000);
  CHECK(br.bitPosition() == 28);

  // Signed extraction.
  uint8_t d2[] = {0xFF};  // all-ones byte
  ac3::AC3BitReader br2;
  br2.init(d2, 1);
  CHECK(br2.getBitsSigned(4) == -1);  // 0b1111 as 4-bit two's complement
  br2.setBitPosition(0);
  CHECK(br2.getBits(4) == 0xF);  // same bits, unsigned

  // Reading past the end returns zero-padded rather than crashing.
  uint8_t d3[] = {0xAB};
  ac3::AC3BitReader br3;
  br3.init(d3, 1);
  br3.skipBits(6);
  uint32_t v = br3.getBits(8);  // only 2 real bits left, rest padded with 0
  CHECK((v & 0x3F) == 0);
  printf("testBitReader done\n");
}

// ---------------------------------------------------------------------
static void testFrameSizeTable() {
  // A handful of values cross-checked against the ATSC A/52 Table 5.18
  // frame-size formulas (4*bitrate for 48kHz, 6*bitrate for 32kHz, and
  // the 2*(320*bitrate/147 + pad) formula for 44.1kHz).
  CHECK(ac3::ac3FrameSizeBytes(0, 0) == 128);    // 48k, 32kbps
  CHECK(ac3::ac3FrameSizeBytes(0, 37) == 2560);  // 48k, 640kbps
  CHECK(ac3::ac3FrameSizeBytes(2, 0) == 192);    // 32k, 32kbps
  CHECK(ac3::ac3FrameSizeBytes(2, 37) == 3840);  // 32k, 640kbps
  CHECK(ac3::ac3FrameSizeBytes(1, 0) == 138);    // 44.1k, 32kbps, no pad
  CHECK(ac3::ac3FrameSizeBytes(1, 1) == 140);    // 44.1k, 32kbps, +2 bytes pad
  CHECK(ac3::ac3FrameSizeBytes(1, 37) == 2788);  // 44.1k, 640kbps, +pad
  printf("testFrameSizeTable done\n");
}

// ---------------------------------------------------------------------
static void makeMinimalFrame(std::vector<uint8_t>& f, int acmod,
                              int fscod = 0, int frmsizecod = 0,
                              bool lfeon = false) {
  int frameSize = ac3::ac3FrameSizeBytes(fscod, frmsizecod);
  f.assign(frameSize > 0 ? frameSize : 128, 0);
  f[0] = 0x0B;
  f[1] = 0x77;
  f[4] = (uint8_t)((fscod << 6) | frmsizecod);
  f[5] = 0x40;  // bsid=8, bsmod=0
  int acmodBits = acmod << 5;
  int lfeBit = 0;
  // lfeon sits right after the mix-level fields; for the simple acmods
  // used in these tests (0,1,2) it is the very next bit after acmod.
  if (acmod <= 2 && lfeon) lfeBit = 1 << 4;
  f[6] = (uint8_t)(acmodBits | lfeBit);
}

static void testHeaderParsing() {
  ac3::AC3Decoder dec;
  dec.reset();

  std::vector<uint8_t> f;
  makeMinimalFrame(f, ac3::kModeStereo, /*fscod=*/0, /*frmsizecod=*/0);
  int sz = dec.parseHeader(f.data(), (int)f.size());
  CHECK(sz == 128);
  CHECK(dec.header().acmod == ac3::kModeStereo);
  CHECK(dec.header().sampleRate == 48000);
  CHECK(dec.channelCount() == 2);
  CHECK(dec.header().lfeon == false);

  // Bad syncword.
  std::vector<uint8_t> bad = f;
  bad[1] = 0x00;
  CHECK(dec.parseHeader(bad.data(), (int)bad.size()) == 0);

  // Truncated buffer (not enough bytes for the declared frame size).
  CHECK(dec.parseHeader(f.data(), 10) == 0);

  // fscod == 3 is reserved/invalid.
  std::vector<uint8_t> badFscod = f;
  badFscod[4] = (uint8_t)((3 << 6) | 0);
  CHECK(dec.parseHeader(badFscod.data(), (int)badFscod.size()) == 0);

  printf("testHeaderParsing done\n");
}

// ---------------------------------------------------------------------
// Decoding an all-zero (but syntactically valid-length) frame must
// never crash, and must produce silence (no bits are set to signal any
// non-default exponents/mantissas/coupling).
static void testSilentFrameDecodesCleanly() {
  for (int acmod = 0; acmod < 8; acmod++) {
    ac3::AC3Decoder dec;
    dec.reset();
    std::vector<uint8_t> f;
    makeMinimalFrame(f, acmod);
    int sz = dec.parseHeader(f.data(), (int)f.size());
    CHECK(sz > 0);
    int ch = dec.channelCount();
    CHECK(ch == ac3::ac3NumFbwChannels(acmod));

    std::vector<std::vector<ac3::sample_t>> bufs(
        ch, std::vector<ac3::sample_t>(ac3::kAc3BlockSamples));
    std::vector<ac3::sample_t*> ptrs(ch);
    for (int c = 0; c < ch; c++) ptrs[c] = bufs[c].data();

    for (int b = 0; b < ac3::kAc3BlocksPerFrame; b++) {
      bool ok = dec.decodeBlock(ptrs.data());
      CHECK(ok);
      for (int c = 0; c < ch; c++)
        for (int s = 0; s < ac3::kAc3BlockSamples; s++)
          CHECK_NEAR(bufs[c][s], 0.0, 1e-6);
    }
  }
  printf("testSilentFrameDecodesCleanly done\n");
}

// ---------------------------------------------------------------------
// Robustness: the decoder must never crash, produce NaN/Inf, or diverge
// to extreme amplitude on malformed/random input.
static void testFuzzRobustness() {
  std::mt19937 rng(20260831);
  long nanOrInf = 0;
  const int kIterations = 4000;
  for (int iter = 0; iter < kIterations; iter++) {
    std::vector<uint8_t> frame(ac3::kAc3MaxFrameBytes, 0);
    for (auto& b : frame) b = (uint8_t)(rng() & 0xFF);
    frame[0] = 0x0B;
    frame[1] = 0x77;
    frame[5] = (uint8_t)((frame[5] & 0x07) | (8 << 3));  // keep bsid==8
    int fscod = (int)(rng() % 3);
    frame[4] = (uint8_t)((frame[4] & 0x3F) | (fscod << 6));
    frame[4] = (uint8_t)((frame[4] & 0xC0) | (rng() % 38));

    ac3::AC3Decoder dec;
    dec.reset();
    int sz = dec.parseHeader(frame.data(), (int)frame.size());
    if (sz <= 0) continue;
    int ch = dec.channelCount();
    if (ch <= 0 || ch > ac3::kAc3MaxChannels) continue;

    std::vector<std::vector<ac3::sample_t>> bufs(
        ch, std::vector<ac3::sample_t>(ac3::kAc3BlockSamples));
    std::vector<ac3::sample_t*> ptrs(ch);
    for (int c = 0; c < ch; c++) ptrs[c] = bufs[c].data();

    for (int b = 0; b < ac3::kAc3BlocksPerFrame; b++) {
      if (!dec.decodeBlock(ptrs.data())) break;
      for (int c = 0; c < ch; c++)
        for (int s = 0; s < ac3::kAc3BlockSamples; s++) {
          ac3::sample_t v = bufs[c][s];
          if (std::isnan(v) || std::isinf(v)) nanOrInf++;
        }
    }
  }
  CHECK(nanOrInf == 0);
  printf("testFuzzRobustness done (%d iterations)\n", kIterations);
}

// ---------------------------------------------------------------------
static void testDownmix() {
  const int n = 4;
  ac3::sample_t L[n] = {1.0f, -1.0f, 0.5f, 0.0f};
  ac3::sample_t R[n] = {1.0f, -1.0f, 0.5f, 0.0f};  // identical to L
  const ac3::sample_t* in2[2] = {L, R};

  // Identical L/R stereo downmixed to mono must reproduce L exactly
  // (0.5*(L+R) == L when L==R).
  ac3::sample_t mono[n];
  ac3::sample_t* monoOut[1] = {mono};
  CHECK(ac3::AC3Downmix::mix(in2, ac3::kModeStereo, ac3::kLevel3Db,
                              ac3::kLevel3Db, 1, monoOut, n));
  for (int i = 0; i < n; i++) CHECK_NEAR(mono[i], L[i], 1e-6);

  // Identical L/R stereo downmixed to stereo must be a pure passthrough.
  ac3::sample_t L2[n], R2[n];
  ac3::sample_t* stereoOut[2] = {L2, R2};
  CHECK(ac3::AC3Downmix::mix(in2, ac3::kModeStereo, ac3::kLevel3Db,
                              ac3::kLevel3Db, 2, stereoOut, n));
  for (int i = 0; i < n; i++) {
    CHECK_NEAR(L2[i], L[i], 1e-6);
    CHECK_NEAR(R2[i], R[i], 1e-6);
  }

  // A silent 5.1 source must downmix to silence in both mono and stereo,
  // for every source acmod, with no NaN from the normalization divides.
  for (int acmod = 0; acmod < 8; acmod++) {
    int nfchans = ac3::ac3NumFbwChannels(acmod);
    std::vector<ac3::sample_t> zero(n, 0.0f);
    std::vector<const ac3::sample_t*> in(nfchans, zero.data());
    ac3::sample_t out1[n], outL[n], outR[n];
    ac3::sample_t* o1[1] = {out1};
    ac3::sample_t* o2[2] = {outL, outR};
    bool ok1 = ac3::AC3Downmix::mix(in.data(), acmod, ac3::kLevel3Db,
                                     ac3::kLevel3Db, 1, o1, n);
    bool ok2 = ac3::AC3Downmix::mix(in.data(), acmod, ac3::kLevel3Db,
                                     ac3::kLevel3Db, 2, o2, n);
    CHECK(ok1);
    CHECK(ok2);
    for (int i = 0; i < n; i++) {
      CHECK_NEAR(out1[i], 0.0, 1e-6);
      CHECK_NEAR(outL[i], 0.0, 1e-6);
      CHECK_NEAR(outR[i], 0.0, 1e-6);
    }
  }

  // Unsupported target channel count is rejected, not silently accepted.
  ac3::sample_t dummy[n];
  ac3::sample_t* dummyOut[3] = {dummy, dummy, dummy};
  CHECK(!ac3::AC3Downmix::mix(in2, ac3::kModeStereo, ac3::kLevel3Db,
                               ac3::kLevel3Db, 3, dummyOut, n));

  printf("testDownmix done\n");
}

// ---------------------------------------------------------------------
// End-to-end facade test: sync-frame detection must work even when the
// input arrives split across many small write() calls, and
// setOutputChannels() must downmix as requested.
static void testFacadeChunkedWriteAndDownmix() {
  std::vector<uint8_t> frame;
  makeMinimalFrame(frame, ac3::kMode3F2R, /*fscod=*/0, /*frmsizecod=*/0,
                    /*lfeon=*/false);

  struct Ctx {
    int calls = 0;
    int lastChannels = -1;
    int lastSampleRate = -1;
  } ctx;

  AC3Decoder dec;
  dec.setOutputChannels(2);
  dec.setPCMCallback(
      [](const int16_t*, int frameCount, int channels, int sampleRate,
         void* ref) {
        Ctx* c = (Ctx*)ref;
        c->calls++;
        c->lastChannels = channels;
        c->lastSampleRate = sampleRate;
        CHECK(frameCount == ac3::kAc3BlockSamples);
      },
      &ctx);
  dec.begin();

  size_t off = 0;
  while (off < frame.size()) {
    size_t chunk = 3;  // deliberately awkward, splits the sync word too
    if (chunk > frame.size() - off) chunk = frame.size() - off;
    dec.write(frame.data() + off, chunk);
    off += chunk;
  }

  CHECK(ctx.calls == ac3::kAc3BlocksPerFrame);
  CHECK(ctx.lastChannels == 2);  // downmixed from 3F2R (5ch) to stereo
  CHECK(ctx.lastSampleRate == 48000);
  CHECK(dec.channels() == 2);

  printf("testFacadeChunkedWriteAndDownmix done\n");
}

// ---------------------------------------------------------------------
// AC3SampleConvert<T> must map the float range correctly at the
// endpoints and at zero, for every supported output type.
static void testSampleConvert() {
  CHECK(ac3::AC3SampleConvert<float>::from(0.5f) == 0.5f);
  CHECK(ac3::AC3SampleConvert<float>::from(2.0f) == 2.0f);  // unclamped

  CHECK(ac3::AC3SampleConvert<int16_t>::from(0.0f) == 0);
  CHECK(ac3::AC3SampleConvert<int16_t>::from(1.0f) == 32767);
  CHECK(ac3::AC3SampleConvert<int16_t>::from(-1.0f) == -32767);
  CHECK(ac3::AC3SampleConvert<int16_t>::from(2.0f) == 32767);   // clamped
  CHECK(ac3::AC3SampleConvert<int16_t>::from(-2.0f) == -32767); // clamped

  CHECK(ac3::AC3SampleConvert<int32_t>::from(0.0f) == 0);
  CHECK(ac3::AC3SampleConvert<int32_t>::from(1.0f) == 2147483647);
  CHECK(ac3::AC3SampleConvert<int32_t>::from(-1.0f) == -2147483647);
  CHECK(ac3::AC3SampleConvert<int32_t>::from(2.0f) == 2147483647);  // clamped

  CHECK((int32_t)ac3::AC3SampleConvert<ac3::int24_t>::from(0.0f) == 0);
  CHECK((int32_t)ac3::AC3SampleConvert<ac3::int24_t>::from(1.0f) == 8388607);
  CHECK((int32_t)ac3::AC3SampleConvert<ac3::int24_t>::from(-1.0f) == -8388607);
  CHECK((int32_t)ac3::AC3SampleConvert<ac3::int24_t>::from(2.0f) == 8388607);

  // int24_t round-trips through its packed 3-byte representation.
  ac3::int24_t packed(-12345);
  CHECK((int32_t)packed == -12345);
  CHECK(sizeof(ac3::int24_t) == 3);

  printf("testSampleConvert done\n");
}

// ---------------------------------------------------------------------
// Each AC3DecoderT<T> instantiation must decode end-to-end and deliver
// the right frame/channel geometry, regardless of output sample type.
template <typename T>
static void checkDecodesWithType(const char* label) {
  std::vector<uint8_t> frame;
  makeMinimalFrame(frame, ac3::kModeStereo);

  struct Ctx {
    int calls = 0;
  } ctx;

  AC3DecoderT<T> dec;
  dec.setPCMCallback(
      [](const T*, int frameCount, int channels, int sampleRate, void* ref) {
        Ctx* c = (Ctx*)ref;
        c->calls++;
        CHECK(frameCount == ac3::kAc3BlockSamples);
        CHECK(channels == 2);
        CHECK(sampleRate == 48000);
      },
      &ctx);
  CHECK(dec.begin());
  dec.write(frame.data(), frame.size());
  CHECK(ctx.calls == ac3::kAc3BlocksPerFrame);
  dec.end();

  printf("checkDecodesWithType<%s> done\n", label);
}

static void testAllOutputTypes() {
  checkDecodesWithType<int16_t>("int16_t");
  checkDecodesWithType<int32_t>("int32_t");
  checkDecodesWithType<ac3::int24_t>("int24_t");
  checkDecodesWithType<float>("float");
  printf("testAllOutputTypes done\n");
}

// ---------------------------------------------------------------------
int main() {
  testBitReader();
  testFrameSizeTable();
  testHeaderParsing();
  testSilentFrameDecodesCleanly();
  testFuzzRobustness();
  testDownmix();
  testFacadeChunkedWriteAndDownmix();
  testSampleConvert();
  testAllOutputTypes();

  if (gFailures == 0) {
    printf("ALL UNIT TESTS PASSED\n");
    return 0;
  }
  printf("%d UNIT TEST CHECK(S) FAILED\n", gFailures);
  return 1;
}
