#pragma once
// Minimal PCM WAV read/write helpers used only by the test suite (not
// part of the library itself).

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

struct WavFile {
  int sampleRate = 0;
  int channels = 0;
  std::vector<int16_t> interleaved;  // channels * frameCount
  size_t frameCount() const {
    return channels ? interleaved.size() / channels : 0;
  }
};

inline void wavWriteHeaderAndOpen(FILE* f, int sampleRate, int channels) {
  auto w32 = [&](uint32_t v) { fwrite(&v, 4, 1, f); };
  auto w16 = [&](uint16_t v) { fwrite(&v, 2, 1, f); };
  fwrite("RIFF", 1, 4, f);
  w32(0);  // placeholder, patched by wavFinalize
  fwrite("WAVE", 1, 4, f);
  fwrite("fmt ", 1, 4, f);
  w32(16);
  w16(1);  // PCM
  w16((uint16_t)channels);
  w32((uint32_t)sampleRate);
  w32((uint32_t)(sampleRate * channels * 2));
  w16((uint16_t)(channels * 2));
  w16(16);
  fwrite("data", 1, 4, f);
  w32(0);  // placeholder, patched by wavFinalize
}

inline void wavFinalize(FILE* f) {
  long dataEnd = ftell(f);
  uint32_t dataSize = (uint32_t)(dataEnd - 44);
  uint32_t riffSize = dataSize + 36;
  fseek(f, 4, SEEK_SET);
  fwrite(&riffSize, 4, 1, f);
  fseek(f, 40, SEEK_SET);
  fwrite(&dataSize, 4, 1, f);
  fseek(f, 0, SEEK_END);
}

// Reads a canonical 16-bit PCM WAV (skips any extra chunks before 'data').
inline bool wavRead(const std::string& path, WavFile& out) {
  FILE* f = fopen(path.c_str(), "rb");
  if (!f) return false;
  char riff[4], wave[4];
  fread(riff, 1, 4, f);
  uint32_t riffSize;
  fread(&riffSize, 4, 1, f);
  fread(wave, 1, 4, f);
  if (memcmp(riff, "RIFF", 4) != 0 || memcmp(wave, "WAVE", 4) != 0) {
    fclose(f);
    return false;
  }
  int channels = 0, sampleRate = 0, bitsPerSample = 0;
  bool haveFmt = false;
  for (;;) {
    char id[4];
    uint32_t size;
    if (fread(id, 1, 4, f) != 4) break;
    if (fread(&size, 4, 1, f) != 1) break;
    if (memcmp(id, "fmt ", 4) == 0) {
      uint16_t fmt, ch, bits;
      uint32_t rate, byteRate;
      uint16_t blockAlign;
      fread(&fmt, 2, 1, f);
      fread(&ch, 2, 1, f);
      fread(&rate, 4, 1, f);
      fread(&byteRate, 4, 1, f);
      fread(&blockAlign, 2, 1, f);
      fread(&bits, 2, 1, f);
      channels = ch;
      sampleRate = (int)rate;
      bitsPerSample = bits;
      haveFmt = true;
      if (size > 16) fseek(f, size - 16, SEEK_CUR);
    } else if (memcmp(id, "data", 4) == 0) {
      if (!haveFmt || bitsPerSample != 16) {
        fclose(f);
        return false;
      }
      out.channels = channels;
      out.sampleRate = sampleRate;
      out.interleaved.resize(size / 2);
      fread(out.interleaved.data(), 1, size, f);
      fclose(f);
      return true;
    } else {
      fseek(f, size + (size & 1), SEEK_CUR);
    }
  }
  fclose(f);
  return false;
}
