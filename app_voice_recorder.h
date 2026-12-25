#ifndef APP_VOICE_RECORDER_H
#define APP_VOICE_RECORDER_H

#include <esp_heap_caps.h>
#include <FS.h>
#include <LittleFS.h>

// ============================================================================
// VOICE RECORDER MODULE (app_voice_recorder.h)
//   - Audio format: 16 kHz, 16-bit source, Mono, Microsoft IMA ADPCM (0x0011)
//   - Standard RIFF/WAVE IMA ADPCM container: 60-byte header, 256-byte blocks,
//     505 PCM samples per block (~8,111 B/s, ~17 min 14 s in 8 MB Flash quota)
//   - Flash storage: LittleFS "/vrec/" directory strictly capped at 8 MB
//     (8,388,608 bytes = VREC_FLASH_QUOTA_BYTES)
//   - Buffering: 64 KB ADPCM ring buffer + PCM staging buffers allocated in
//     PSRAM (MALLOC_CAP_SPIRAM) to avoid overflowing internal DRAM
//   - Hardware: SPM1423HM4H-B PDM mic (GPIO44 CLK, GPIO47 DATA, I2S_NUM_0)
//     and MAX98357A I2S speaker amp (GPIO48 BCK, GPIO15 WS, GPIO46 DOUT, I2S_NUM_1)
// ============================================================================

#define VREC_SAMPLE_RATE           16000UL
#define VREC_BITS_PER_SAMPLE       16U
#define VREC_CHANNELS              1U
#define VREC_ADPCM_FORMAT_TAG      0x0011U
#define VREC_ADPCM_BLOCK_ALIGN     256UL
#define VREC_ADPCM_SAMPLES_BLK     505UL
#define VREC_ADPCM_AVG_BPS         8111UL
#define VREC_WAV_HEADER_BYTES      60UL

// Strictly cap Flash storage used for voice recordings at 8 MB (8,388,608 bytes)
#define VREC_FLASH_QUOTA_BYTES     (8UL * 1024UL * 1024UL)
#define VREC_FS_SAFETY_MARGIN      16384UL
#define VREC_DIR_PATH              "/vrec"
#define VREC_MAX_FILES             48U
#define VREC_VISIBLE_LIST_ROWS     4U

// PSRAM ring buffer (64 KB = ~8 seconds of 16 kHz IMA ADPCM) + fallback
#define VREC_PSRAM_RING_BYTES      65536UL
#define VREC_FALLBACK_RING_BYTES   8192UL
#define VREC_FLUSH_CHUNK_BYTES     4096UL
#define VREC_WAVE_BARS             36U

enum VoiceRecView : uint8_t {
  VREC_VIEW_MAIN        = 0,
  VREC_VIEW_LIST        = 1,
  VREC_VIEW_CONFIRM_DEL = 2
};

struct VoiceRecFileEntry {
  char name[28];        // e.g. "REC_20261221_001102.wav"
  uint32_t sizeBytes;
  uint32_t durationMs;
};

// Standard IMA ADPCM 89-entry quantizer step table & 16-entry index delta table
static const uint16_t VREC_IMA_STEP_TABLE[89] = {
  7, 8, 9, 10, 11, 12, 13, 14, 16, 17,
  19, 21, 23, 25, 28, 31, 34, 37, 41, 45,
  50, 55, 60, 66, 73, 80, 88, 97, 107, 118,
  130, 143, 157, 173, 190, 209, 230, 253, 279, 307,
  337, 371, 408, 449, 494, 544, 598, 658, 724, 796,
  876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066,
  2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358,
  5894, 6484, 7132, 7845, 8630, 9493, 10442, 11487, 12635, 13899,
  15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767
};

static const int8_t VREC_IMA_INDEX_TABLE[16] = {
  -1, -1, -1, -1, 2, 4, 6, 8,
  -1, -1, -1, -1, 2, 4, 6, 8
};

// Public volatile flags checked by power management & speaker amp gating
volatile bool voiceRecorderRecording = false;
volatile bool voiceRecorderPlaying   = false;

// Internal state
static bool vrecFsMounted                  = false;
static VoiceRecView vrecView               = VREC_VIEW_MAIN;
static VoiceRecFileEntry vrecFiles[VREC_MAX_FILES];
static uint8_t vrecFileCount               = 0;
static int16_t vrecSelectedIdx             = -1;
static uint8_t vrecListScroll              = 0;
static int16_t vrecPendingDeleteIdx        = -1;
static uint32_t vrecUsedBytes              = 0;
static uint32_t vrecEffectiveQuotaBytes    = VREC_FLASH_QUOTA_BYTES;
static char vrecStatusMsg[36]              = "Ready (16kHz IMA ADPCM)";

// PSRAM buffers (allocated on enter, released on exit)
static uint8_t* vrecRingBuf                = NULL;
static uint32_t vrecRingCap                = 0;
static int16_t* vrecPcmBuf                 = NULL;  // 505 mono samples
static int16_t* vrecStereoBuf              = NULL;  // 505 * 2 stereo samples
static uint8_t* vrecFlushScratch           = NULL;  // 4 KB contiguous Flash write/read staging
static bool vrecUsingPsram                 = false;

// Lock-free SPSC ring indices (bytes, always aligned to 256-byte ADPCM blocks)
static volatile uint32_t vrecRingHead      = 0;
static volatile uint32_t vrecRingTail      = 0;
static volatile bool vrecTaskStopReq       = false;
static volatile bool vrecPlayFileEof       = false;
static volatile bool vrecRingOverflow      = false;
static volatile uint32_t vrecActiveBlocks  = 0;
static volatile uint32_t vrecPlayTotalBlks = 0;
static volatile uint8_t vrecCurrentLevel   = 0;     // 0..100 VU level

static TaskHandle_t vrecTaskHandle         = NULL;
#if ESP_IDF_VERSION_MAJOR >= 5
static i2s_chan_handle_t vrecRxChan        = NULL;
static i2s_chan_handle_t vrecTxChan        = NULL;
#endif

static File vrecActiveFile;
static char vrecActivePath[40]             = "";
static uint32_t vrecWrittenDataBytes       = 0;
static uint32_t vrecLastUiDrawMs           = 0;
static uint8_t vrecWaveHistory[VREC_WAVE_BARS];
static uint8_t vrecWaveHead                = 0;

// ----------------------------------------------------------------------------
// LITTLE-ENDIAN HELPERS & STANDARD 60-BYTE WAV IMA ADPCM HEADER
// ----------------------------------------------------------------------------

static void vrecWriteU16LE(uint8_t* p, uint16_t v) {
  p[0] = (uint8_t)(v & 0xFFU);
  p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static void vrecWriteU32LE(uint8_t* p, uint32_t v) {
  p[0] = (uint8_t)(v & 0xFFU);
  p[1] = (uint8_t)((v >> 8) & 0xFFU);
  p[2] = (uint8_t)((v >> 16) & 0xFFU);
  p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static uint16_t vrecReadU16LE(const uint8_t* p) {
  return (uint16_t)(((uint16_t)p[1] << 8) | (uint16_t)p[0]);
}

static uint32_t vrecReadU32LE(const uint8_t* p) {
  return ((uint32_t)p[0]) |
         ((uint32_t)p[1] << 8) |
         ((uint32_t)p[2] << 16) |
         ((uint32_t)p[3] << 24);
}

static void vrecBuildWavHeader(uint8_t hdr[VREC_WAV_HEADER_BYTES], uint32_t dataBytes, uint32_t totalSamples) {
  memset(hdr, 0, VREC_WAV_HEADER_BYTES);
  // RIFF chunk (12 bytes)
  hdr[0] = 'R'; hdr[1] = 'I'; hdr[2] = 'F'; hdr[3] = 'F';
  vrecWriteU32LE(hdr + 4, (uint32_t)(VREC_WAV_HEADER_BYTES - 8UL + dataBytes));
  hdr[8] = 'W'; hdr[9] = 'A'; hdr[10] = 'V'; hdr[11] = 'E';

  // fmt chunk (28 bytes: 8-byte header + 20-byte IMA ADPCM WAVEFORMATEX)
  hdr[12] = 'f'; hdr[13] = 'm'; hdr[14] = 't'; hdr[15] = ' ';
  vrecWriteU32LE(hdr + 16, 20UL);
  vrecWriteU16LE(hdr + 20, (uint16_t)VREC_ADPCM_FORMAT_TAG);
  vrecWriteU16LE(hdr + 22, (uint16_t)VREC_CHANNELS);
  vrecWriteU32LE(hdr + 24, VREC_SAMPLE_RATE);
  vrecWriteU32LE(hdr + 28, VREC_ADPCM_AVG_BPS);
  vrecWriteU16LE(hdr + 32, (uint16_t)VREC_ADPCM_BLOCK_ALIGN);
  vrecWriteU16LE(hdr + 34, 4U); // 4-bit IMA ADPCM samples
  vrecWriteU16LE(hdr + 36, 2U); // cbSize = 2
  vrecWriteU16LE(hdr + 38, (uint16_t)VREC_ADPCM_SAMPLES_BLK);

  // fact chunk (12 bytes: required by Microsoft WAV spec for non-PCM codecs)
  hdr[40] = 'f'; hdr[41] = 'a'; hdr[42] = 'c'; hdr[43] = 't';
  vrecWriteU32LE(hdr + 44, 4UL);
  vrecWriteU32LE(hdr + 48, totalSamples);

  // data chunk (8 bytes)
  hdr[52] = 'd'; hdr[53] = 'a'; hdr[54] = 't'; hdr[55] = 'a';
  vrecWriteU32LE(hdr + 56, dataBytes);
}

// ----------------------------------------------------------------------------
// BIT-ACCURATE MICROSOFT WAV IMA ADPCM CODEC (256-BYTE BLOCKS, 505 SAMPLES/BLK)
// ----------------------------------------------------------------------------

static void vrecEncodeAdpcmBlock(const int16_t* pcm505, uint8_t* block256, int16_t &stepIdx) {
  int32_t predictor = (int32_t)pcm505[0];
  if (stepIdx < 0) stepIdx = 0;
  if (stepIdx > 88) stepIdx = 88;

  // 4-byte block header: int16_t initial sample + uint8_t stepIndex + reserved 0
  vrecWriteU16LE(block256, (uint16_t)(int16_t)predictor);
  block256[2] = (uint8_t)stepIdx;
  block256[3] = 0U;

  uint16_t outPos = 4U;
  for (uint16_t i = 1U; i < (uint16_t)VREC_ADPCM_SAMPLES_BLK; i += 2U) {
    uint8_t packed = 0U;
    for (uint8_t nib = 0U; nib < 2U; nib++) {
      int32_t sample = (int32_t)pcm505[i + nib];
      int32_t diff = sample - predictor;
      uint8_t code = 0U;
      if (diff < 0) {
        code = 8U;
        diff = -diff;
      }

      int32_t step = (int32_t)VREC_IMA_STEP_TABLE[stepIdx];
      int32_t vpdiff = step >> 3;

      if (diff >= step) {
        code |= 4U;
        diff -= step;
        vpdiff += step;
      }
      step >>= 1;
      if (diff >= step) {
        code |= 2U;
        diff -= step;
        vpdiff += step;
      }
      step >>= 1;
      if (diff >= step) {
        code |= 1U;
        vpdiff += step;
      }

      if ((code & 8U) != 0U) {
        predictor -= vpdiff;
      } else {
        predictor += vpdiff;
      }
      if (predictor > 32767)  predictor = 32767;
      if (predictor < -32768) predictor = -32768;

      stepIdx = (int16_t)(stepIdx + VREC_IMA_INDEX_TABLE[code]);
      if (stepIdx < 0)  stepIdx = 0;
      if (stepIdx > 88) stepIdx = 88;

      if (nib == 0U) {
        packed = (uint8_t)(code & 0x0FU);
      } else {
        packed |= (uint8_t)((code & 0x0FU) << 4);
      }
    }
    block256[outPos++] = packed;
  }
}

static void vrecDecodeAdpcmBlock(const uint8_t* block256, int16_t* pcm505) {
  int32_t predictor = (int32_t)(int16_t)vrecReadU16LE(block256);
  int16_t stepIdx   = (int16_t)block256[2];
  if (stepIdx < 0)  stepIdx = 0;
  if (stepIdx > 88) stepIdx = 88;

  pcm505[0] = (int16_t)predictor;
  uint16_t sampleIdx = 1U;

  for (uint16_t b = 4U; b < (uint16_t)VREC_ADPCM_BLOCK_ALIGN; b++) {
    uint8_t packed = block256[b];
    for (uint8_t nib = 0U; nib < 2U; nib++) {
      uint8_t code = (nib == 0U) ? (uint8_t)(packed & 0x0FU) : (uint8_t)((packed >> 4) & 0x0FU);
      int32_t step = (int32_t)VREC_IMA_STEP_TABLE[stepIdx];
      int32_t vpdiff = step >> 3;
      if ((code & 4U) != 0U) vpdiff += step;
      if ((code & 2U) != 0U) vpdiff += (step >> 1);
      if ((code & 1U) != 0U) vpdiff += (step >> 2);

      if ((code & 8U) != 0U) {
        predictor -= vpdiff;
      } else {
        predictor += vpdiff;
      }
      if (predictor > 32767)  predictor = 32767;
      if (predictor < -32768) predictor = -32768;

      stepIdx = (int16_t)(stepIdx + VREC_IMA_INDEX_TABLE[code]);
      if (stepIdx < 0)  stepIdx = 0;
      if (stepIdx > 88) stepIdx = 88;

      if (sampleIdx < (uint16_t)VREC_ADPCM_SAMPLES_BLK) {
        pcm505[sampleIdx++] = (int16_t)predictor;
      }
    }
  }
}

// ----------------------------------------------------------------------------
// PSRAM BUFFER ALLOCATION & RING HELPERS
// ----------------------------------------------------------------------------

static void vrecFreeBuffers() {
  if (vrecRingBuf != NULL) {
    heap_caps_free(vrecRingBuf);
    vrecRingBuf = NULL;
  }
  if (vrecPcmBuf != NULL) {
    heap_caps_free(vrecPcmBuf);
    vrecPcmBuf = NULL;
  }
  if (vrecStereoBuf != NULL) {
    heap_caps_free(vrecStereoBuf);
    vrecStereoBuf = NULL;
  }
  if (vrecFlushScratch != NULL) {
    heap_caps_free(vrecFlushScratch);
    vrecFlushScratch = NULL;
  }
  vrecRingCap    = 0;
  vrecUsingPsram = false;
}

static bool vrecEnsureBuffers() {
  if (vrecRingBuf != NULL && vrecPcmBuf != NULL &&
      vrecStereoBuf != NULL && vrecFlushScratch != NULL) {
    return true;
  }
  vrecFreeBuffers();

  // Prefer PSRAM so internal DRAM is never exhausted
  vrecRingBuf = (uint8_t*)heap_caps_malloc(VREC_PSRAM_RING_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (vrecRingBuf != NULL) {
    vrecRingCap    = VREC_PSRAM_RING_BYTES;
    vrecUsingPsram = true;
  } else {
    vrecRingBuf = (uint8_t*)heap_caps_malloc(VREC_FALLBACK_RING_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (vrecRingBuf == NULL) return false;
    vrecRingCap    = VREC_FALLBACK_RING_BYTES;
    vrecUsingPsram = false;
  }

  uint32_t caps = vrecUsingPsram ? (MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
                                 : (MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  vrecPcmBuf       = (int16_t*)heap_caps_malloc(VREC_ADPCM_SAMPLES_BLK * sizeof(int16_t), caps);
  vrecStereoBuf    = (int16_t*)heap_caps_malloc(VREC_ADPCM_SAMPLES_BLK * 2UL * sizeof(int16_t), caps);
  vrecFlushScratch = (uint8_t*)heap_caps_malloc(VREC_FLUSH_CHUNK_BYTES, caps);

  if (vrecPcmBuf == NULL || vrecStereoBuf == NULL || vrecFlushScratch == NULL) {
    vrecFreeBuffers();
    return false;
  }
  return true;
}

static inline uint32_t vrecRingAvailable() {
  uint32_t head = vrecRingHead;
  uint32_t tail = vrecRingTail;
  if (vrecRingCap == 0) return 0;
  return (head >= tail) ? (head - tail) : (vrecRingCap - tail + head);
}

static inline uint32_t vrecRingFreeSpace() {
  if (vrecRingCap <= VREC_ADPCM_BLOCK_ALIGN) return 0;
  return (vrecRingCap - VREC_ADPCM_BLOCK_ALIGN) - vrecRingAvailable();
}

static bool vrecRingPushBlock(const uint8_t* blk256) {
  if (vrecRingBuf == NULL || vrecRingFreeSpace() < VREC_ADPCM_BLOCK_ALIGN) {
    vrecRingOverflow = true;
    return false;
  }
  uint32_t head = vrecRingHead;
  memcpy(vrecRingBuf + head, blk256, VREC_ADPCM_BLOCK_ALIGN);
  head += VREC_ADPCM_BLOCK_ALIGN;
  if (head >= vrecRingCap) head = 0;
  vrecRingHead = head;
  return true;
}

static bool vrecRingPopBlock(uint8_t* blk256) {
  if (vrecRingBuf == NULL || vrecRingAvailable() < VREC_ADPCM_BLOCK_ALIGN) {
    return false;
  }
  uint32_t tail = vrecRingTail;
  memcpy(blk256, vrecRingBuf + tail, VREC_ADPCM_BLOCK_ALIGN);
  tail += VREC_ADPCM_BLOCK_ALIGN;
  if (tail >= vrecRingCap) tail = 0;
  vrecRingTail = tail;
  return true;
}

// ----------------------------------------------------------------------------
// LITTLEFS STORAGE MANAGEMENT (STRICT 8 MB FLASH QUOTA FOR AUDIO RECORDINGS)
// ----------------------------------------------------------------------------

static uint32_t vrecDurationMsFromFileSize(uint32_t fileSizeBytes) {
  if (fileSizeBytes <= VREC_WAV_HEADER_BYTES) return 0UL;
  uint32_t dataBytes = fileSizeBytes - VREC_WAV_HEADER_BYTES;
  uint32_t blocks    = dataBytes / VREC_ADPCM_BLOCK_ALIGN;
  uint64_t samples   = (uint64_t)blocks * (uint64_t)VREC_ADPCM_SAMPLES_BLK;
  return (uint32_t)((samples * 1000ULL) / (uint64_t)VREC_SAMPLE_RATE);
}

static bool vrecEnsureFsMounted() {
  if (!flashFsEnsureMounted()) {
    vrecFsMounted = false;
    snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "%s",
             (flashFsErrorMsg[0] != '\0') ? flashFsErrorMsg : "Flash FS mount failed");
    return false;
  }
  vrecFsMounted = true;
  fs::FS &fs = flashFs();
  if (!fs.exists(VREC_DIR_PATH)) {
    fs.mkdir(VREC_DIR_PATH);
  }
  uint32_t fsTotal = (uint32_t)flashFsTotalBytes();
  if (fsTotal > VREC_FS_SAFETY_MARGIN) {
    uint32_t usableFs = fsTotal - VREC_FS_SAFETY_MARGIN;
    vrecEffectiveQuotaBytes = (usableFs < VREC_FLASH_QUOTA_BYTES) ? usableFs : VREC_FLASH_QUOTA_BYTES;
  } else {
    vrecEffectiveQuotaBytes = VREC_FLASH_QUOTA_BYTES;
  }
  return true;
}

static void vrecScanRecordings() {
  vrecFileCount = 0;
  vrecUsedBytes = 0;

  if (!vrecEnsureFsMounted()) return;

  File dir = flashFs().open(VREC_DIR_PATH);
  if (!dir || !dir.isDirectory()) {
    if (dir) dir.close();
    return;
  }

  File entry = dir.openNextFile();
  while (entry) {
    if (!entry.isDirectory()) {
      const char* rawName = entry.name();
      const char* baseName = rawName;
      const char* slash = strrchr(rawName, '/');
      if (slash != NULL) baseName = slash + 1;
      size_t nLen = strlen(baseName);
      bool isWav = (nLen >= 5 &&
                    (strcmp(baseName + nLen - 4, ".wav") == 0 ||
                     strcmp(baseName + nLen - 4, ".WAV") == 0));
      uint32_t sz = (uint32_t)entry.size();
      if (isWav) {
        vrecUsedBytes += sz;
        if (vrecFileCount < VREC_MAX_FILES) {
          VoiceRecFileEntry &dst = vrecFiles[vrecFileCount];
          strncpy(dst.name, baseName, sizeof(dst.name) - 1);
          dst.name[sizeof(dst.name) - 1] = '\0';
          dst.sizeBytes  = sz;
          dst.durationMs = vrecDurationMsFromFileSize(sz);
          vrecFileCount++;
        }
      }
    }
    entry.close();
    entry = dir.openNextFile();
  }
  dir.close();

  // Sort newest-first (descending lexicographical order on REC_YYYYMMDD_HHMMSS.wav)
  for (uint8_t i = 0; i < vrecFileCount; i++) {
    for (uint8_t j = (uint8_t)(i + 1U); j < vrecFileCount; j++) {
      if (strcmp(vrecFiles[j].name, vrecFiles[i].name) > 0) {
        VoiceRecFileEntry tmp = vrecFiles[i];
        vrecFiles[i] = vrecFiles[j];
        vrecFiles[j] = tmp;
      }
    }
  }

  if (vrecFileCount == 0) {
    vrecSelectedIdx = -1;
    vrecListScroll  = 0;
  } else {
    if (vrecSelectedIdx < 0 || vrecSelectedIdx >= (int16_t)vrecFileCount) {
      vrecSelectedIdx = 0;
    }
    uint8_t maxScroll = (vrecFileCount > VREC_VISIBLE_LIST_ROWS)
                          ? (uint8_t)(vrecFileCount - VREC_VISIBLE_LIST_ROWS)
                          : 0U;
    if (vrecListScroll > maxScroll) vrecListScroll = maxScroll;
  }
}

static uint32_t vrecRemainingQuotaBytes() {
  uint32_t byQuota = (vrecUsedBytes < vrecEffectiveQuotaBytes)
                       ? (vrecEffectiveQuotaBytes - vrecUsedBytes)
                       : 0UL;
  if (!vrecFsMounted) return byQuota;
  uint32_t fsTotal = (uint32_t)flashFsTotalBytes();
  uint32_t fsUsed  = (uint32_t)flashFsUsedBytes();
  uint32_t fsFree  = (fsTotal > (fsUsed + VREC_FS_SAFETY_MARGIN))
                       ? (fsTotal - fsUsed - VREC_FS_SAFETY_MARGIN)
                       : 0UL;
  return (fsFree < byQuota) ? fsFree : byQuota;
}

// ----------------------------------------------------------------------------
// HARDWARE I2S PDM MIC CAPTURE TASK (CORE 0 -> PSRAM RING BUFFER)
// ----------------------------------------------------------------------------

static void vrecCaptureTask(void* arg) {
  (void)arg;
  uint8_t adpcmBlk[VREC_ADPCM_BLOCK_ALIGN];
  int16_t adpcmStepIdx = 0;
  int32_t prevRaw = 0;
  int32_t prevHp  = 0;

  while (!vrecTaskStopReq) {
    uint16_t collected = 0U;
    while (collected < (uint16_t)VREC_ADPCM_SAMPLES_BLK && !vrecTaskStopReq) {
      uint16_t remain = (uint16_t)(VREC_ADPCM_SAMPLES_BLK - collected);
      size_t bytesToRead = (size_t)remain * sizeof(int16_t);
      size_t bytesRead = 0;
      esp_err_t err = ESP_FAIL;
#if ESP_IDF_VERSION_MAJOR >= 5
      if (vrecRxChan != NULL) {
        err = i2s_channel_read(vrecRxChan, vrecPcmBuf + collected, bytesToRead, &bytesRead, 40);
      }
#else
      err = i2s_read(I2S_NUM_0, vrecPcmBuf + collected, bytesToRead, &bytesRead, pdMS_TO_TICKS(40));
#endif
      if (err == ESP_OK && bytesRead >= sizeof(int16_t)) {
        collected = (uint16_t)(collected + (uint16_t)(bytesRead / sizeof(int16_t)));
      }
    }

    if (collected == 0U) break;
    if (collected < (uint16_t)VREC_ADPCM_SAMPLES_BLK) {
      memset(vrecPcmBuf + collected, 0,
             (size_t)(VREC_ADPCM_SAMPLES_BLK - collected) * sizeof(int16_t));
    }

    // DC-blocking high-pass filter + 2x mic gain + real-time VU peak meter
    int32_t peakAbs = 0;
    for (uint16_t i = 0U; i < (uint16_t)VREC_ADPCM_SAMPLES_BLK; i++) {
      int32_t x = (int32_t)vrecPcmBuf[i];
      int32_t hp = (x - prevRaw) + ((prevHp * 254L) >> 8);
      prevRaw = x;
      prevHp  = hp;
      int32_t amplified = hp << 1;
      if (amplified > 32767L)  amplified = 32767L;
      if (amplified < -32767L) amplified = -32767L;
      vrecPcmBuf[i] = (int16_t)amplified;
      int32_t a = (amplified < 0) ? -amplified : amplified;
      if (a > peakAbs) peakAbs = a;
    }

    uint32_t vu = (uint32_t)((peakAbs * 100L) / 22000L);
    if (vu > 100UL) vu = 100UL;
    vrecCurrentLevel = (uint8_t)vu;

    vrecEncodeAdpcmBlock(vrecPcmBuf, adpcmBlk, adpcmStepIdx);
    if (vrecRingPushBlock(adpcmBlk)) {
      vrecActiveBlocks++;
    }
  }

  vrecTaskHandle = NULL;
  vTaskDelete(NULL);
}

// ----------------------------------------------------------------------------
// HARDWARE I2S SPEAKER PLAYBACK TASK (PSRAM RING BUFFER -> MAX98357A CORE 0)
// ----------------------------------------------------------------------------

static void vrecPlayTask(void* arg) {
  (void)arg;
  uint8_t adpcmBlk[VREC_ADPCM_BLOCK_ALIGN];

  while (!vrecTaskStopReq) {
    if (!vrecRingPopBlock(adpcmBlk)) {
      if (vrecPlayFileEof) {
        break;
      }
      vTaskDelay(pdMS_TO_TICKS(4));
      continue;
    }

    vrecDecodeAdpcmBlock(adpcmBlk, vrecPcmBuf);
    vrecActiveBlocks++;

    int32_t peakAbs = 0;
    for (uint16_t i = 0U; i < (uint16_t)VREC_ADPCM_SAMPLES_BLK; i++) {
      // Safe ~75% gain on MAX98357A speaker to prevent clipping
      int32_t s = ((int32_t)vrecPcmBuf[i] * 3L) >> 2;
      if (s > 32767L)  s = 32767L;
      if (s < -32767L) s = -32767L;
      int16_t out = (int16_t)s;
      vrecStereoBuf[i * 2U]      = out;
      vrecStereoBuf[i * 2U + 1U] = out;
      int32_t a = (s < 0) ? -s : s;
      if (a > peakAbs) peakAbs = a;
    }

    uint32_t vu = (uint32_t)((peakAbs * 100L) / 20000L);
    if (vu > 100UL) vu = 100UL;
    vrecCurrentLevel = (uint8_t)vu;

    size_t written = 0;
    size_t txBytes = (size_t)VREC_ADPCM_SAMPLES_BLK * 2U * sizeof(int16_t);
#if ESP_IDF_VERSION_MAJOR >= 5
    if (vrecTxChan != NULL) {
      i2s_channel_write(vrecTxChan, vrecStereoBuf, txBytes, &written, 80);
    }
#else
    i2s_write(I2S_NUM_1, vrecStereoBuf, txBytes, &written, pdMS_TO_TICKS(80));
#endif
  }

  // Short zero frame before shutdown to suppress speaker click
  if (vrecStereoBuf != NULL) {
    memset(vrecStereoBuf, 0, 256U * 2U * sizeof(int16_t));
    size_t written = 0;
#if ESP_IDF_VERSION_MAJOR >= 5
    if (vrecTxChan != NULL) {
      i2s_channel_write(vrecTxChan, vrecStereoBuf, 256U * 2U * sizeof(int16_t), &written, 40);
    }
#else
    i2s_write(I2S_NUM_1, vrecStereoBuf, 256U * 2U * sizeof(int16_t), &written, pdMS_TO_TICKS(40));
#endif
  }

  vrecCurrentLevel = 0;
  vrecTaskHandle   = NULL;
  vTaskDelete(NULL);
}

// ----------------------------------------------------------------------------
// RECORDING & PLAYBACK CONTROL API
// ----------------------------------------------------------------------------

static void vrecFlushRingToFile(bool flushAll) {
  if (!vrecActiveFile || vrecRingBuf == NULL || vrecFlushScratch == NULL) return;

  while (true) {
    uint32_t avail = vrecRingAvailable();
    if (!flushAll && avail < VREC_FLUSH_CHUNK_BYTES) break;
    if (avail < VREC_ADPCM_BLOCK_ALIGN) break;

    uint32_t chunk = (avail > VREC_FLUSH_CHUNK_BYTES) ? VREC_FLUSH_CHUNK_BYTES : avail;
    chunk = (chunk / VREC_ADPCM_BLOCK_ALIGN) * VREC_ADPCM_BLOCK_ALIGN;
    if (chunk == 0UL) break;

    // Enforce strict 8 MB Flash quota (cap at both vrecEffectiveQuotaBytes and actual FS free space)
    uint32_t usedWithCurr = vrecUsedBytes + VREC_WAV_HEADER_BYTES + vrecWrittenDataBytes;
    uint32_t roomQuota = (vrecEffectiveQuotaBytes > usedWithCurr)
                           ? (vrecEffectiveQuotaBytes - usedWithCurr)
                           : 0UL;
    uint32_t fsTotal = (uint32_t)flashFsTotalBytes();
    uint32_t fsUsed  = (uint32_t)flashFsUsedBytes();
    uint32_t roomFs  = (fsTotal > (fsUsed + VREC_FS_SAFETY_MARGIN))
                         ? (fsTotal - fsUsed - VREC_FS_SAFETY_MARGIN)
                         : 0UL;
    uint32_t room    = (roomFs < roomQuota) ? roomFs : roomQuota;
    if (chunk > room) {
      chunk = (room / VREC_ADPCM_BLOCK_ALIGN) * VREC_ADPCM_BLOCK_ALIGN;
    }

    if (chunk == 0UL) {
      snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "Flash 8 MB quota reached");
      vrecTaskStopReq = true;
      break;
    }

    uint32_t copied = 0UL;
    while (copied < chunk) {
      if (!vrecRingPopBlock(vrecFlushScratch + copied)) break;
      copied += VREC_ADPCM_BLOCK_ALIGN;
    }
    if (copied == 0UL) break;

    size_t wrote = vrecActiveFile.write(vrecFlushScratch, copied);
    vrecWrittenDataBytes += (uint32_t)wrote;
    if (wrote < copied) {
      snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "Flash write full");
      vrecTaskStopReq = true;
      break;
    }
  }
}

static void vrecRefillPlayRingFromFile() {
  if (!vrecActiveFile || vrecPlayFileEof || vrecRingBuf == NULL || vrecFlushScratch == NULL) return;

  while (vrecRingFreeSpace() >= VREC_FLUSH_CHUNK_BYTES) {
    int32_t rd = (int32_t)vrecActiveFile.read(vrecFlushScratch, VREC_FLUSH_CHUNK_BYTES);
    if (rd <= 0) {
      vrecPlayFileEof = true;
      break;
    }
    uint32_t usable = ((uint32_t)rd / VREC_ADPCM_BLOCK_ALIGN) * VREC_ADPCM_BLOCK_ALIGN;
    for (uint32_t off = 0UL; off < usable; off += VREC_ADPCM_BLOCK_ALIGN) {
      vrecRingPushBlock(vrecFlushScratch + off);
    }
    if ((uint32_t)rd < VREC_FLUSH_CHUNK_BYTES) {
      vrecPlayFileEof = true;
      break;
    }
  }
}

void stopVoiceRecording() {
  if (!voiceRecorderRecording) return;

  vrecTaskStopReq = true;
  uint32_t waitStart = millis();
  while (vrecTaskHandle != NULL && (millis() - waitStart) < 400UL) {
    delay(5);
  }
  voiceRecorderRecording = false;
  vrecCurrentLevel       = 0;

#if ESP_IDF_VERSION_MAJOR >= 5
  if (vrecRxChan != NULL) {
    i2s_channel_disable(vrecRxChan);
    i2s_del_channel(vrecRxChan);
    vrecRxChan = NULL;
  }
#else
  i2s_driver_uninstall(I2S_NUM_0);
#endif

  // Drain any remaining PSRAM-buffered ADPCM blocks to Flash
  vrecFlushRingToFile(true);

  if (vrecActiveFile) {
    uint32_t totalBlocks  = vrecWrittenDataBytes / VREC_ADPCM_BLOCK_ALIGN;
    uint32_t totalSamples = totalBlocks * VREC_ADPCM_SAMPLES_BLK;
    uint8_t wavHdr[VREC_WAV_HEADER_BYTES];
    vrecBuildWavHeader(wavHdr, vrecWrittenDataBytes, totalSamples);
    vrecActiveFile.seek(0);
    vrecActiveFile.write(wavHdr, VREC_WAV_HEADER_BYTES);
    vrecActiveFile.flush();
    vrecActiveFile.close();

    if (totalBlocks == 0UL && vrecActivePath[0] != '\0') {
      flashFs().remove(vrecActivePath);
      snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "Recording too short");
    } else {
      uint32_t kb = (vrecWrittenDataBytes + VREC_WAV_HEADER_BYTES + 512UL) / 1024UL;
      snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "Saved (%" PRIu32 " KB ADPCM)", kb);
    }
  }

  vrecScanRecordings();
  if (vrecFileCount > 0) {
    vrecSelectedIdx = 0; // Select newly saved recording (newest first)
  }
}

void stopVoicePlayback() {
  if (!voiceRecorderPlaying) return;

  vrecTaskStopReq = true;
  uint32_t waitStart = millis();
  while (vrecTaskHandle != NULL && (millis() - waitStart) < 400UL) {
    delay(5);
  }
  voiceRecorderPlaying = false;
  vrecCurrentLevel     = 0;

#if ESP_IDF_VERSION_MAJOR >= 5
  if (vrecTxChan != NULL) {
    i2s_channel_disable(vrecTxChan);
    i2s_del_channel(vrecTxChan);
    vrecTxChan = NULL;
  }
#else
  i2s_driver_uninstall(I2S_NUM_1);
#endif

  if (vrecActiveFile) {
    vrecActiveFile.close();
  }
  updateSpeakerAmpPower();
}

void stopVoiceRecorderAll() {
  stopVoiceRecording();
  stopVoicePlayback();
}

bool startVoiceRecording() {
  if (voiceRecorderRecording) return true;
  stopVoicePlayback();
  stopSoundGenerator();
  stopSoundSpectrometer();
  stopAlertRingtone();
  stopCwToneAudio();
  stopGameSfx();
  stopDtmfTablePlayback();
  stopDtmfDecoder();
  stopMorseDecoder();

  if (!vrecEnsureFsMounted()) return false;
  vrecScanRecordings();

  if (vrecFileCount >= VREC_MAX_FILES) {
    snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "Max %u files reached", (uint16_t)VREC_MAX_FILES);
    return false;
  }
  if (vrecRemainingQuotaBytes() < (VREC_WAV_HEADER_BYTES + VREC_FLUSH_CHUNK_BYTES)) {
    snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "Flash 8 MB quota full");
    return false;
  }
  if (!vrecEnsureBuffers()) {
    snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "PSRAM/RAM alloc failed");
    return false;
  }

  // Generate unique RTC timestamp filename: /vrec/REC_YYYYMMDD_HHMMSS.wav
  snprintf(vrecActivePath, sizeof(vrecActivePath),
           "%s/REC_%04u%02u%02u_%02u%02u%02u.wav",
           VREC_DIR_PATH,
           (uint16_t)rtcTime.year, (uint16_t)rtcTime.month, (uint16_t)rtcTime.day,
           (uint16_t)rtcTime.hour, (uint16_t)rtcTime.minute, (uint16_t)rtcTime.second);
  if (flashFs().exists(vrecActivePath)) {
    snprintf(vrecActivePath, sizeof(vrecActivePath),
             "%s/REC_%04u%02u%02u_%02u%02u%02u_%02u.wav",
             VREC_DIR_PATH,
             (uint16_t)rtcTime.year, (uint16_t)rtcTime.month, (uint16_t)rtcTime.day,
             (uint16_t)rtcTime.hour, (uint16_t)rtcTime.minute, (uint16_t)rtcTime.second,
             (uint16_t)((millis() / 100UL) % 100UL));
  }

  vrecActiveFile = flashFs().open(vrecActivePath, FILE_WRITE);
  if (!vrecActiveFile) {
    snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "Cannot create WAV file");
    return false;
  }

  // Reserve 60-byte IMA ADPCM WAV header at start of file
  uint8_t blankHdr[VREC_WAV_HEADER_BYTES];
  vrecBuildWavHeader(blankHdr, 0UL, 0UL);
  vrecActiveFile.write(blankHdr, VREC_WAV_HEADER_BYTES);

  // Initialize SPM1423HM4H-B PDM microphone on I2S_NUM_0 at 16 kHz, 16-bit, Mono
#if ESP_IDF_VERSION_MAJOR >= 5
  i2s_chan_config_t chanCfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  chanCfg.dma_desc_num  = 6;
  chanCfg.dma_frame_num = 512;
  if (i2s_new_channel(&chanCfg, NULL, &vrecRxChan) != ESP_OK) {
    vrecRxChan = NULL;
    vrecActiveFile.close();
    flashFs().remove(vrecActivePath);
    snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "PDM I2S init failed");
    return false;
  }

  i2s_pdm_rx_config_t pdmCfg;
  memset(&pdmCfg, 0, sizeof(pdmCfg));
  pdmCfg.clk_cfg  = I2S_PDM_RX_CLK_DEFAULT_CONFIG(VREC_SAMPLE_RATE);
  pdmCfg.slot_cfg = I2S_PDM_RX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
  pdmCfg.gpio_cfg.clk = (gpio_num_t)MIC_PDM_CLK_PIN;
  pdmCfg.gpio_cfg.din = (gpio_num_t)MIC_PDM_DATA_PIN;
  pdmCfg.gpio_cfg.invert_flags.clk_inv = false;

  if (i2s_channel_init_pdm_rx_mode(vrecRxChan, &pdmCfg) != ESP_OK ||
      i2s_channel_enable(vrecRxChan) != ESP_OK) {
    i2s_del_channel(vrecRxChan);
    vrecRxChan = NULL;
    vrecActiveFile.close();
    flashFs().remove(vrecActivePath);
    snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "PDM RX enable failed");
    return false;
  }
#else
  i2s_config_t i2sCfg;
  memset(&i2sCfg, 0, sizeof(i2sCfg));
  i2sCfg.mode                 = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_PDM);
  i2sCfg.sample_rate          = VREC_SAMPLE_RATE;
  i2sCfg.bits_per_sample      = I2S_BITS_PER_SAMPLE_16BIT;
  i2sCfg.channel_format       = I2S_CHANNEL_FMT_ONLY_LEFT;
  i2sCfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  i2sCfg.intr_alloc_flags     = ESP_INTR_FLAG_LEVEL1;
  i2sCfg.dma_buf_count        = 6;
  i2sCfg.dma_buf_len          = 512;
  i2sCfg.use_apll             = false;

  i2s_pin_config_t pinCfg;
  memset(&pinCfg, 0, sizeof(pinCfg));
  pinCfg.mck_io_pin   = I2S_PIN_NO_CHANGE;
  pinCfg.bck_io_pin   = I2S_PIN_NO_CHANGE;
  pinCfg.ws_io_pin    = MIC_PDM_CLK_PIN;
  pinCfg.data_out_num = I2S_PIN_NO_CHANGE;
  pinCfg.data_in_num  = MIC_PDM_DATA_PIN;

  if (i2s_driver_install(I2S_NUM_0, &i2sCfg, 0, NULL) != ESP_OK) {
    vrecActiveFile.close();
    flashFs().remove(vrecActivePath);
    snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "PDM I2S init failed");
    return false;
  }
  i2s_set_pin(I2S_NUM_0, &pinCfg);
  i2s_zero_dma_buffer(I2S_NUM_0);
#endif

  vrecRingHead         = 0UL;
  vrecRingTail         = 0UL;
  vrecRingOverflow     = false;
  vrecTaskStopReq      = false;
  vrecActiveBlocks     = 0UL;
  vrecWrittenDataBytes = 0UL;
  vrecCurrentLevel     = 0U;
  memset(vrecWaveHistory, 0, sizeof(vrecWaveHistory));
  vrecWaveHead         = 0U;
  voiceRecorderRecording = true;

  if (xTaskCreatePinnedToCore(vrecCaptureTask, "vrec_cap", 4096, NULL, 2, &vrecTaskHandle, 0) != pdPASS) {
    vrecTaskHandle         = NULL;
    voiceRecorderRecording = false;
#if ESP_IDF_VERSION_MAJOR >= 5
    if (vrecRxChan != NULL) {
      i2s_channel_disable(vrecRxChan);
      i2s_del_channel(vrecRxChan);
      vrecRxChan = NULL;
    }
#else
    i2s_driver_uninstall(I2S_NUM_0);
#endif
    vrecActiveFile.close();
    flashFs().remove(vrecActivePath);
    snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "Capture task failed");
    return false;
  }

  snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "Recording 16kHz ADPCM...");
  vrecLastUiDrawMs = 0UL;
  return true;
}

bool startVoicePlayback(int16_t fileIdx) {
  stopVoiceRecording();
  stopVoicePlayback();
  stopSoundGenerator();
  stopSoundSpectrometer();
  stopAlertRingtone();
  stopCwToneAudio();
  stopGameSfx();
  stopDtmfTablePlayback();
  stopDtmfDecoder();
  stopMorseDecoder();

  if (fileIdx < 0 || fileIdx >= (int16_t)vrecFileCount) {
    snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "No recording selected");
    return false;
  }
  if (!vrecEnsureFsMounted() || !vrecEnsureBuffers()) {
    snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "Buffer / FS unavailable");
    return false;
  }

  vrecSelectedIdx = fileIdx;
  snprintf(vrecActivePath, sizeof(vrecActivePath), "%s/%s", VREC_DIR_PATH, vrecFiles[fileIdx].name);
  vrecActiveFile = flashFs().open(vrecActivePath, FILE_READ);
  if (!vrecActiveFile) {
    snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "Open WAV failed");
    return false;
  }

  uint8_t hdr[VREC_WAV_HEADER_BYTES];
  if (vrecActiveFile.read(hdr, VREC_WAV_HEADER_BYTES) != VREC_WAV_HEADER_BYTES ||
      memcmp(hdr, "RIFF", 4) != 0 ||
      memcmp(hdr + 8, "WAVE", 4) != 0 ||
      vrecReadU16LE(hdr + 20) != (uint16_t)VREC_ADPCM_FORMAT_TAG) {
    vrecActiveFile.close();
    snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "Invalid IMA ADPCM WAV");
    return false;
  }

  uint32_t dataBytes = vrecReadU32LE(hdr + 56);
  uint32_t totalBlks = dataBytes / VREC_ADPCM_BLOCK_ALIGN;
  if (totalBlks == 0UL) {
    vrecActiveFile.close();
    snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "Empty recording");
    return false;
  }

  // Power ON MAX98357A speaker amp rail (AXP2101 DLDO1)
  setSpeakerAmpPower(true);
  delay(5);

#if ESP_IDF_VERSION_MAJOR >= 5
  i2s_chan_config_t chanCfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
  chanCfg.dma_desc_num  = 6;
  chanCfg.dma_frame_num = 512;
  if (i2s_new_channel(&chanCfg, &vrecTxChan, NULL) != ESP_OK) {
    vrecTxChan = NULL;
    vrecActiveFile.close();
    updateSpeakerAmpPower();
    snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "I2S TX init failed");
    return false;
  }

  i2s_std_config_t stdCfg;
  memset(&stdCfg, 0, sizeof(stdCfg));
  stdCfg.clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(VREC_SAMPLE_RATE);
  stdCfg.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
  stdCfg.gpio_cfg.mclk = I2S_GPIO_UNUSED;
  stdCfg.gpio_cfg.bclk = (gpio_num_t)SPK_I2S_BCK_PIN;
  stdCfg.gpio_cfg.ws   = (gpio_num_t)SPK_I2S_WS_PIN;
  stdCfg.gpio_cfg.dout = (gpio_num_t)SPK_I2S_DOUT_PIN;
  stdCfg.gpio_cfg.din  = I2S_GPIO_UNUSED;
  stdCfg.gpio_cfg.invert_flags.mclk_inv = false;
  stdCfg.gpio_cfg.invert_flags.bclk_inv = false;
  stdCfg.gpio_cfg.invert_flags.ws_inv   = false;

  if (i2s_channel_init_std_mode(vrecTxChan, &stdCfg) != ESP_OK ||
      i2s_channel_enable(vrecTxChan) != ESP_OK) {
    i2s_del_channel(vrecTxChan);
    vrecTxChan = NULL;
    vrecActiveFile.close();
    updateSpeakerAmpPower();
    snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "I2S TX enable failed");
    return false;
  }
#else
  i2s_config_t i2sCfg;
  memset(&i2sCfg, 0, sizeof(i2sCfg));
  i2sCfg.mode                 = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
  i2sCfg.sample_rate          = VREC_SAMPLE_RATE;
  i2sCfg.bits_per_sample      = I2S_BITS_PER_SAMPLE_16BIT;
  i2sCfg.channel_format       = I2S_CHANNEL_FMT_RIGHT_LEFT;
  i2sCfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  i2sCfg.intr_alloc_flags     = ESP_INTR_FLAG_LEVEL1;
  i2sCfg.dma_buf_count        = 6;
  i2sCfg.dma_buf_len          = 512;
  i2sCfg.use_apll             = false;
  i2sCfg.tx_desc_auto_clear   = true;

  i2s_pin_config_t pinCfg;
  memset(&pinCfg, 0, sizeof(pinCfg));
  pinCfg.mck_io_pin   = I2S_PIN_NO_CHANGE;
  pinCfg.bck_io_pin   = SPK_I2S_BCK_PIN;
  pinCfg.ws_io_pin    = SPK_I2S_WS_PIN;
  pinCfg.data_out_num = SPK_I2S_DOUT_PIN;
  pinCfg.data_in_num  = I2S_PIN_NO_CHANGE;

  if (i2s_driver_install(I2S_NUM_1, &i2sCfg, 0, NULL) != ESP_OK) {
    vrecActiveFile.close();
    updateSpeakerAmpPower();
    snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "I2S TX init failed");
    return false;
  }
  i2s_set_pin(I2S_NUM_1, &pinCfg);
  i2s_zero_dma_buffer(I2S_NUM_1);
#endif

  vrecRingHead      = 0UL;
  vrecRingTail      = 0UL;
  vrecPlayFileEof   = false;
  vrecTaskStopReq   = false;
  vrecActiveBlocks  = 0UL;
  vrecPlayTotalBlks = totalBlks;
  vrecCurrentLevel  = 0U;
  memset(vrecWaveHistory, 0, sizeof(vrecWaveHistory));
  vrecWaveHead      = 0U;

  // Pre-fill PSRAM ring buffer before launching speaker playback task
  vrecRefillPlayRingFromFile();

  voiceRecorderPlaying = true;
  if (xTaskCreatePinnedToCore(vrecPlayTask, "vrec_play", 4096, NULL, 2, &vrecTaskHandle, 0) != pdPASS) {
    vrecTaskHandle       = NULL;
    voiceRecorderPlaying = false;
#if ESP_IDF_VERSION_MAJOR >= 5
    if (vrecTxChan != NULL) {
      i2s_channel_disable(vrecTxChan);
      i2s_del_channel(vrecTxChan);
      vrecTxChan = NULL;
    }
#else
    i2s_driver_uninstall(I2S_NUM_1);
#endif
    vrecActiveFile.close();
    updateSpeakerAmpPower();
    snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "Play task failed");
    return false;
  }

  snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "Playing: %s", vrecFiles[fileIdx].name);
  vrecLastUiDrawMs = 0UL;
  return true;
}

static bool vrecDeleteRecording(int16_t fileIdx) {
  if (fileIdx < 0 || fileIdx >= (int16_t)vrecFileCount) return false;
  stopVoiceRecorderAll();

  char fullPath[40];
  snprintf(fullPath, sizeof(fullPath), "%s/%s", VREC_DIR_PATH, vrecFiles[fileIdx].name);
  bool ok = flashFs().remove(fullPath);
  vrecScanRecordings();
  snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), ok ? "Recording deleted" : "Delete failed");
  return ok;
}

void enterVoiceRecorderScreen() {
  vrecView             = VREC_VIEW_MAIN;
  vrecPendingDeleteIdx = -1;
  vrecEnsureBuffers();
  vrecScanRecordings();
  if (vrecFsMounted) {
    snprintf(vrecStatusMsg, sizeof(vrecStatusMsg),
             vrecUsingPsram ? "Ready (PSRAM 64KB + 8MB)" : "Ready (RAM 8KB + 8MB)");
  }
  currentScreen = SCREEN_VOICE_RECORDER;
}

void exitVoiceRecorderScreen() {
  stopVoiceRecorderAll();
  vrecFreeBuffers();
  vrecView             = VREC_VIEW_MAIN;
  vrecPendingDeleteIdx = -1;
  currentScreen        = SCREEN_MAIN_MENU;
}

// Non-blocking Core-1 pump called from loop() while SCREEN_VOICE_RECORDER is active
void updateVoiceRecorder() {
  if (voiceRecorderRecording) {
    vrecFlushRingToFile(false);
    if (vrecTaskStopReq || vrecTaskHandle == NULL) {
      stopVoiceRecording();
      if (blState != BL_STATE_OFF) renderCurrentScreen();
      return;
    }
  } else if (voiceRecorderPlaying) {
    vrecRefillPlayRingFromFile();
    if (vrecTaskHandle == NULL) {
      stopVoicePlayback();
      snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "Playback finished");
      if (blState != BL_STATE_OFF) renderCurrentScreen();
      return;
    }
  } else {
    return;
  }

  uint32_t now = millis();
  if (now - vrecLastUiDrawMs >= 80UL) {
    vrecLastUiDrawMs = now;
    vrecWaveHistory[vrecWaveHead] = vrecCurrentLevel;
    vrecWaveHead = (uint8_t)((vrecWaveHead + 1U) % VREC_WAVE_BARS);
    if (blState != BL_STATE_OFF) {
      renderCurrentScreen();
    }
  }
}

// ----------------------------------------------------------------------------
// VOICE RECORDER 240x240 UI RENDERING
// ----------------------------------------------------------------------------

static void vrecFormatMmSs(uint32_t ms, char* out, size_t outSize) {
  uint32_t totalSec = ms / 1000UL;
  uint32_t mins     = totalSec / 60UL;
  uint32_t secs     = totalSec % 60UL;
  snprintf(out, outSize, "%02" PRIu32 ":%02" PRIu32, mins, secs);
}

static void vrecFormatSizeShort(uint32_t bytes, char* out, size_t outSize) {
  if (bytes >= 1048576UL) {
    uint32_t tenths = (bytes * 10UL) / 1048576UL;
    snprintf(out, outSize, "%" PRIu32 ".%" PRIu32 "M", tenths / 10UL, tenths % 10UL);
  } else {
    uint32_t kb = (bytes + 512UL) / 1024UL;
    snprintf(out, outSize, "%" PRIu32 "K", kb);
  }
}

static void drawVoiceRecorderMainView() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right LIST badge (x=186..236, y=3..25)
  char listBadge[12];
  snprintf(listBadge, sizeof(listBadge), "LIST:%u", (uint16_t)vrecFileCount);
  canvas.fillRoundRect(186, 3, 50, 22, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(186, 3, 50, 22, 5, COLOR_ACCENT);
  canvas.setTextDatum(MC_DATUM);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString(listBadge, 211, 14);

  // Codec & PSRAM strip (y=29..45)
  canvas.setTextDatum(ML_DATUM);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString("16kHz 16b MONO ADPCM", 8, 37);

  uint16_t memCol = vrecUsingPsram ? 0x07FF : 0xFFE0;
  canvas.fillRoundRect(182, 30, 50, 14, 3, COLOR_HEX_FILL);
  canvas.drawRoundRect(182, 30, 50, 14, 3, memCol);
  canvas.setTextDatum(MC_DATUM);
  canvas.setTextColor(memCol, COLOR_HEX_FILL);
  canvas.drawString(vrecUsingPsram ? "PSRAM" : "DRAM", 207, 37);

  // Waveform + live timer card (x=8..232, y=49..125)
  uint16_t cardBord = voiceRecorderRecording ? COLOR_RED
                    : (voiceRecorderPlaying ? COLOR_GREEN : COLOR_HEX_BORDER);
  canvas.fillRoundRect(8, 49, 224, 76, 8, COLOR_HEX_FILL);
  canvas.drawRoundRect(8, 49, 224, 76, 8, cardBord);

  // Compute displayed duration & active state label
  uint32_t dispMs = 0UL;
  if (voiceRecorderRecording) {
    dispMs = (uint32_t)(((uint64_t)vrecActiveBlocks * (uint64_t)VREC_ADPCM_SAMPLES_BLK * 1000ULL) / (uint64_t)VREC_SAMPLE_RATE);
  } else if (voiceRecorderPlaying) {
    dispMs = (uint32_t)(((uint64_t)vrecActiveBlocks * (uint64_t)VREC_ADPCM_SAMPLES_BLK * 1000ULL) / (uint64_t)VREC_SAMPLE_RATE);
  } else if (vrecSelectedIdx >= 0 && vrecSelectedIdx < (int16_t)vrecFileCount) {
    dispMs = vrecFiles[vrecSelectedIdx].durationMs;
  }

  // State indicator pill inside card top-left
  if (voiceRecorderRecording) {
    canvas.fillCircle(20, 61, 4, COLOR_RED);
    canvas.setTextDatum(ML_DATUM);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_RED, COLOR_HEX_FILL);
    canvas.drawString("REC", 28, 61);
  } else if (voiceRecorderPlaying) {
    canvas.fillTriangle(16, 56, 16, 66, 24, 61, COLOR_GREEN);
    canvas.setTextDatum(ML_DATUM);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_GREEN, COLOR_HEX_FILL);
    canvas.drawString("PLAY", 28, 61);
  } else {
    canvas.setTextDatum(ML_DATUM);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
    canvas.drawString("IDLE", 16, 61);
  }

  // Large MM:SS timer inside card top-right
  char timeBuf[16];
  vrecFormatMmSs(dispMs, timeBuf, sizeof(timeBuf));
  canvas.setTextDatum(MR_DATUM);
  canvas.setFont(&fonts::Font4);
  canvas.setTextColor(voiceRecorderRecording ? COLOR_RED
                      : (voiceRecorderPlaying ? COLOR_GREEN : COLOR_TEXT), COLOR_HEX_FILL);
  canvas.drawString(timeBuf, 224, 64);

  // Rolling 36-bar acoustic waveform (y=80..118)
  int16_t waveBaseY = 99;
  canvas.drawFastHLine(16, waveBaseY, 208, 0x2965);
  uint16_t barCol = voiceRecorderRecording ? COLOR_RED
                  : (voiceRecorderPlaying ? COLOR_GREEN : COLOR_ACCENT);
  for (uint8_t i = 0; i < VREC_WAVE_BARS; i++) {
    uint8_t idx = (uint8_t)((vrecWaveHead + i) % VREC_WAVE_BARS);
    uint8_t lvl = (voiceRecorderRecording || voiceRecorderPlaying) ? vrecWaveHistory[idx] : 0U;
    int16_t halfH = (int16_t)((lvl * 18U) / 100U);
    if (halfH < 1) halfH = 1;
    int16_t bx = (int16_t)(16 + i * 6);
    canvas.fillRect(bx, (int16_t)(waveBaseY - halfH), 4, (int16_t)(halfH * 2), barCol);
  }

  // Flash 8 MB Quota Bar (y=130..145)
  uint32_t liveUsed = vrecUsedBytes + (voiceRecorderRecording ? (vrecWrittenDataBytes + VREC_WAV_HEADER_BYTES) : 0UL);
  if (liveUsed > vrecEffectiveQuotaBytes) liveUsed = vrecEffectiveQuotaBytes;
  uint32_t pctUsed = (vrecEffectiveQuotaBytes > 0UL)
                       ? (uint32_t)(((uint64_t)liveUsed * 100ULL) / (uint64_t)vrecEffectiveQuotaBytes)
                       : 0UL;
  int16_t fillW = (int16_t)((pctUsed * 134UL) / 100UL);
  canvas.fillRoundRect(8, 132, 138, 10, 3, 0x10A2);
  canvas.drawRoundRect(8, 132, 138, 10, 3, COLOR_HEX_BORDER);
  if (fillW > 0) {
    uint16_t qCol = (pctUsed >= 90UL) ? COLOR_RED : ((pctUsed >= 70UL) ? 0xFFE0 : COLOR_ACCENT);
    canvas.fillRoundRect(10, 134, fillW, 6, 2, qCol);
  }
  char usedStr[10], quotaStr[10], qLabel[24];
  vrecFormatSizeShort(liveUsed, usedStr, sizeof(usedStr));
  vrecFormatSizeShort(vrecEffectiveQuotaBytes, quotaStr, sizeof(quotaStr));
  snprintf(qLabel, sizeof(qLabel), "%s/%s", usedStr, quotaStr);
  canvas.setTextDatum(MR_DATUM);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString(qLabel, 232, 137);

  // Transport controls row (y=150..198): [REC/STOP] [PLAY/STOP] [LIST]
  // 1. REC / STOP button (x=8..82)
  uint16_t recFill = voiceRecorderRecording ? 0x5800 : COLOR_HEX_FILL;
  uint16_t recBord = COLOR_RED;
  canvas.fillRoundRect(8, 150, 74, 46, 8, recFill);
  canvas.drawRoundRect(8, 150, 74, 46, 8, recBord);
  if (voiceRecorderRecording) {
    canvas.fillRect(38, 158, 14, 14, COLOR_RED);
  } else {
    canvas.fillCircle(45, 165, 8, COLOR_RED);
  }
  canvas.setTextDatum(MC_DATUM);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_TEXT, recFill);
  canvas.drawString(voiceRecorderRecording ? "STOP" : "REC", 45, 185);

  // 2. PLAY / STOP button (x=88..162)
  bool canPlay = (!voiceRecorderRecording && vrecSelectedIdx >= 0 && vrecSelectedIdx < (int16_t)vrecFileCount);
  uint16_t playFill = voiceRecorderPlaying ? 0x0320 : COLOR_HEX_FILL;
  uint16_t playBord = canPlay ? COLOR_GREEN : COLOR_HEX_BORDER;
  uint16_t playIcon = canPlay ? COLOR_GREEN : COLOR_SUBTEXT;
  canvas.fillRoundRect(88, 150, 74, 46, 8, playFill);
  canvas.drawRoundRect(88, 150, 74, 46, 8, playBord);
  if (voiceRecorderPlaying) {
    canvas.fillRect(118, 158, 14, 14, COLOR_GREEN);
  } else {
    canvas.fillTriangle(119, 157, 119, 173, 133, 165, playIcon);
  }
  canvas.setTextDatum(MC_DATUM);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(canPlay ? COLOR_TEXT : COLOR_SUBTEXT, playFill);
  canvas.drawString(voiceRecorderPlaying ? "STOP" : "PLAY", 125, 185);

  // 3. LIST button (x=168..232)
  canvas.fillRoundRect(168, 150, 64, 46, 8, COLOR_HEX_FILL);
  canvas.drawRoundRect(168, 150, 64, 46, 8, COLOR_ACCENT);
  canvas.fillRect(184, 159, 32, 3, COLOR_ACCENT);
  canvas.fillRect(184, 165, 32, 3, COLOR_ACCENT);
  canvas.fillRect(184, 171, 24, 3, COLOR_ACCENT);
  canvas.setTextDatum(MC_DATUM);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString("LIST", 200, 185);

  // Bottom selected-track + quick delete bar (y=203..234)
  canvas.fillRoundRect(8, 203, 224, 31, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(8, 203, 224, 31, 6, COLOR_HEX_BORDER);
  if (vrecSelectedIdx >= 0 && vrecSelectedIdx < (int16_t)vrecFileCount) {
    const VoiceRecFileEntry &sel = vrecFiles[vrecSelectedIdx];
    char durBuf[10], szBuf[10], subBuf[28];
    vrecFormatMmSs(sel.durationMs, durBuf, sizeof(durBuf));
    vrecFormatSizeShort(sel.sizeBytes, szBuf, sizeof(szBuf));
    snprintf(subBuf, sizeof(subBuf), "%s | %s", durBuf, szBuf);

    canvas.setClipRect(12, 204, 174, 29);
    canvas.setTextDatum(ML_DATUM);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
    canvas.drawString(sel.name, 14, 212);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
    canvas.drawString(subBuf, 14, 225);
    canvas.clearClipRect();

    // Quick DEL button (x=190..228, y=207..230)
    bool delEnabled = (!voiceRecorderRecording && !voiceRecorderPlaying);
    canvas.fillRoundRect(190, 207, 38, 23, 5, delEnabled ? 0x4800 : 0x18E3);
    canvas.drawRoundRect(190, 207, 38, 23, 5, delEnabled ? COLOR_RED : COLOR_HEX_BORDER);
    canvas.setTextDatum(MC_DATUM);
    canvas.setTextColor(delEnabled ? COLOR_RED : COLOR_SUBTEXT, delEnabled ? 0x4800 : 0x18E3);
    canvas.drawString("DEL", 209, 218);
  } else {
    canvas.setTextDatum(MC_DATUM);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
    canvas.drawString(vrecStatusMsg, 120, 218);
  }
}

static void drawVoiceRecorderListView() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftArrowIcon(); // Back to main recorder view

  // Top-right Flash quota badge
  char usedStr[10], hdrBadge[16];
  vrecFormatSizeShort(vrecUsedBytes, usedStr, sizeof(usedStr));
  snprintf(hdrBadge, sizeof(hdrBadge), "%s/8M", usedStr);
  canvas.fillRoundRect(182, 3, 54, 22, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(182, 3, 54, 22, 5, COLOR_ACCENT);
  canvas.setTextDatum(MC_DATUM);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString(hdrBadge, 209, 14);

  // Title line (y=29..45)
  char titleBuf[28];
  snprintf(titleBuf, sizeof(titleBuf), "Recordings (%u)", (uint16_t)vrecFileCount);
  canvas.setTextDatum(ML_DATUM);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_TEXT, COLOR_BG);
  canvas.drawString(titleBuf, 8, 37);

  if (vrecFileCount == 0) {
    canvas.fillRoundRect(12, 74, 216, 72, 8, COLOR_HEX_FILL);
    canvas.drawRoundRect(12, 74, 216, 72, 8, COLOR_HEX_BORDER);
    canvas.setTextDatum(MC_DATUM);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
    canvas.drawString("No recordings yet", 120, 102);
    canvas.setFont(&fonts::Font0);
    canvas.drawString("Tap back and press REC", 120, 124);
  } else {
    uint8_t maxScroll = (vrecFileCount > VREC_VISIBLE_LIST_ROWS)
                          ? (uint8_t)(vrecFileCount - VREC_VISIBLE_LIST_ROWS)
                          : 0U;
    if (vrecListScroll > maxScroll) vrecListScroll = maxScroll;

    for (uint8_t row = 0; row < VREC_VISIBLE_LIST_ROWS; row++) {
      uint8_t idx = (uint8_t)(vrecListScroll + row);
      if (idx >= vrecFileCount) break;

      int16_t ry = (int16_t)(50 + row * 37);
      bool isSel  = ((int16_t)idx == vrecSelectedIdx);
      bool isPlay = (voiceRecorderPlaying && isSel);
      uint16_t rowFill = isPlay ? 0x0260 : (isSel ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL);
      uint16_t rowBord = isPlay ? COLOR_GREEN : (isSel ? COLOR_ACCENT : COLOR_HEX_BORDER);

      // Left info box (x=8..132)
      canvas.fillRoundRect(8, ry, 126, 33, 6, rowFill);
      canvas.drawRoundRect(8, ry, 126, 33, 6, rowBord);

      const VoiceRecFileEntry &fe = vrecFiles[idx];
      char durBuf[10], szBuf[10], metaBuf[24];
      vrecFormatMmSs(fe.durationMs, durBuf, sizeof(durBuf));
      vrecFormatSizeShort(fe.sizeBytes, szBuf, sizeof(szBuf));
      snprintf(metaBuf, sizeof(metaBuf), "%s | %s", durBuf, szBuf);

      // Shorten "REC_20261221_001102.wav" -> "20261221_001102" for compact list readability
      const char* dispName = (strncmp(fe.name, "REC_", 4) == 0) ? (fe.name + 4) : fe.name;
      char shortName[20];
      strncpy(shortName, dispName, sizeof(shortName) - 1);
      shortName[sizeof(shortName) - 1] = '\0';
      char* dot = strrchr(shortName, '.');
      if (dot != NULL) *dot = '\0';

      canvas.setClipRect(11, ry + 1, 120, 31);
      canvas.setTextDatum(ML_DATUM);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(isPlay ? COLOR_GREEN : COLOR_TEXT, rowFill);
      canvas.drawString(shortName, 13, ry + 10);
      canvas.setTextColor(COLOR_SUBTEXT, rowFill);
      canvas.drawString(metaBuf, 13, ry + 23);
      canvas.clearClipRect();

      // Inline Play/Stop button (x=137..164)
      uint16_t pFill = isPlay ? 0x0320 : COLOR_HEX_FILL;
      canvas.fillRoundRect(137, ry, 28, 33, 6, pFill);
      canvas.drawRoundRect(137, ry, 28, 33, 6, COLOR_GREEN);
      if (isPlay) {
        canvas.fillRect(146, ry + 11, 10, 10, COLOR_GREEN);
      } else {
        canvas.fillTriangle(146, ry + 10, 146, ry + 23, 157, ry + 16, COLOR_GREEN);
      }

      // Inline Delete button (x=168..194)
      canvas.fillRoundRect(168, ry, 27, 33, 6, 0x3800);
      canvas.drawRoundRect(168, ry, 27, 33, 6, COLOR_RED);
      canvas.drawLine(176, ry + 11, 186, ry + 21, COLOR_RED);
      canvas.drawLine(186, ry + 11, 176, ry + 21, COLOR_RED);
    }

    // Right scroll UP / DOWN buttons (x=200..233)
    bool canUp   = (vrecListScroll > 0U);
    bool canDown = (vrecListScroll < maxScroll);

    canvas.fillRoundRect(200, 50, 33, 56, 6, COLOR_HEX_FILL);
    canvas.drawRoundRect(200, 50, 33, 56, 6, canUp ? COLOR_ACCENT : COLOR_HEX_BORDER);
    canvas.fillTriangle(216, 69, 208, 86, 224, 86, canUp ? COLOR_ACCENT : COLOR_SUBTEXT);

    char pgBuf[10];
    snprintf(pgBuf, sizeof(pgBuf), "%u/%u",
             (uint16_t)(vrecListScroll + 1U),
             (uint16_t)(maxScroll + 1U));
    canvas.setTextDatum(MC_DATUM);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString(pgBuf, 216, 121);

    canvas.fillRoundRect(200, 136, 33, 56, 6, COLOR_HEX_FILL);
    canvas.drawRoundRect(200, 136, 33, 56, 6, canDown ? COLOR_ACCENT : COLOR_HEX_BORDER);
    canvas.fillTriangle(216, 173, 208, 156, 224, 156, canDown ? COLOR_ACCENT : COLOR_SUBTEXT);
  }

  // Footer status / playback progress bar (y=202..234)
  canvas.fillRoundRect(8, 202, 224, 32, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(8, 202, 224, 32, 6, voiceRecorderPlaying ? COLOR_GREEN : COLOR_HEX_BORDER);
  if (voiceRecorderPlaying && vrecPlayTotalBlks > 0UL) {
    uint32_t pct = (uint32_t)(((uint64_t)vrecActiveBlocks * 100ULL) / (uint64_t)vrecPlayTotalBlks);
    if (pct > 100UL) pct = 100UL;
    int16_t pw = (int16_t)((pct * 206UL) / 100UL);
    canvas.fillRoundRect(16, 220, 208, 8, 3, 0x10A2);
    if (pw > 0) canvas.fillRoundRect(17, 221, pw, 6, 2, COLOR_GREEN);
    canvas.setTextDatum(MC_DATUM);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_GREEN, COLOR_HEX_FILL);
    canvas.drawString("Playing (tap green to stop)", 120, 211);
  } else {
    canvas.setTextDatum(MC_DATUM);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
    canvas.drawString(vrecStatusMsg, 120, 218);
  }
}

static void drawVoiceRecorderConfirmDeleteOverlay() {
  drawVoiceRecorderListView();

  // Centered modal confirmation dialog (x=18..222, y=62..188)
  canvas.fillRoundRect(18, 62, 204, 126, 10, 0x0841);
  canvas.drawRoundRect(18, 62, 204, 126, 10, COLOR_RED);
  canvas.drawRoundRect(19, 63, 202, 124, 9, COLOR_RED);

  canvas.setTextDatum(MC_DATUM);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_RED, 0x0841);
  canvas.drawString("Delete recording?", 120, 82);

  if (vrecPendingDeleteIdx >= 0 && vrecPendingDeleteIdx < (int16_t)vrecFileCount) {
    const VoiceRecFileEntry &fe = vrecFiles[vrecPendingDeleteIdx];
    char durBuf[10], szBuf[10], infoBuf[28];
    vrecFormatMmSs(fe.durationMs, durBuf, sizeof(durBuf));
    vrecFormatSizeShort(fe.sizeBytes, szBuf, sizeof(szBuf));
    snprintf(infoBuf, sizeof(infoBuf), "%s | %s", durBuf, szBuf);

    canvas.setClipRect(24, 95, 192, 40);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_TEXT, 0x0841);
    canvas.drawString(fe.name, 120, 106);
    canvas.setTextColor(COLOR_SUBTEXT, 0x0841);
    canvas.drawString(infoBuf, 120, 122);
    canvas.clearClipRect();
  }

  // CANCEL button (x=28..112, y=144..176)
  canvas.fillRoundRect(28, 144, 84, 32, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(28, 144, 84, 32, 6, COLOR_ACCENT);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString("Cancel", 70, 160);

  // DELETE button (x=128..212, y=144..176)
  canvas.fillRoundRect(128, 144, 84, 32, 6, 0x5800);
  canvas.drawRoundRect(128, 144, 84, 32, 6, COLOR_RED);
  canvas.setTextColor(COLOR_TEXT, 0x5800);
  canvas.drawString("Delete", 170, 160);
}

void drawVoiceRecorderScreen() {
  if (vrecView == VREC_VIEW_CONFIRM_DEL) {
    drawVoiceRecorderConfirmDeleteOverlay();
  } else if (vrecView == VREC_VIEW_LIST) {
    drawVoiceRecorderListView();
  } else {
    drawVoiceRecorderMainView();
  }
}

// ----------------------------------------------------------------------------
// TOUCH INPUT HANDLER (SCREEN_VOICE_RECORDER)
// ----------------------------------------------------------------------------

void handleVoiceRecorderScreenTap(int16_t x, int16_t y) {
  // Delete confirmation modal takes priority
  if (vrecView == VREC_VIEW_CONFIRM_DEL) {
    if (y >= 140 && y <= 182 && x >= 24 && x <= 116) {
      vrecPendingDeleteIdx = -1;
      vrecView = VREC_VIEW_LIST;
      renderCurrentScreen();
      return;
    }
    if (y >= 140 && y <= 182 && x >= 124 && x <= 216) {
      int16_t idx = vrecPendingDeleteIdx;
      vrecPendingDeleteIdx = -1;
      vrecDeleteRecording(idx);
      vrecView = (vrecFileCount > 0) ? VREC_VIEW_LIST : VREC_VIEW_MAIN;
      renderCurrentScreen();
      return;
    }
    return;
  }

  // Recordings List View
  if (vrecView == VREC_VIEW_LIST) {
    // Top-left back arrow -> return to Main Recorder View
    if (x <= 44 && y <= 34) {
      vrecView = VREC_VIEW_MAIN;
      renderCurrentScreen();
      return;
    }

    // Scroll UP / DOWN buttons
    uint8_t maxScroll = (vrecFileCount > VREC_VISIBLE_LIST_ROWS)
                          ? (uint8_t)(vrecFileCount - VREC_VISIBLE_LIST_ROWS)
                          : 0U;
    if (x >= 198 && y >= 48 && y <= 110) {
      if (vrecListScroll > 0U) {
        vrecListScroll--;
        renderCurrentScreen();
      }
      return;
    }
    if (x >= 198 && y >= 132 && y <= 196) {
      if (vrecListScroll < maxScroll) {
        vrecListScroll++;
        renderCurrentScreen();
      }
      return;
    }

    // List rows (4 visible rows, y=50..198, pitch 37)
    if (y >= 50 && y < 198 && x >= 8 && x <= 196) {
      uint8_t row = (uint8_t)((y - 50) / 37);
      uint8_t idx = (uint8_t)(vrecListScroll + row);
      if (idx < vrecFileCount) {
        if (x >= 166) {
          // Delete icon
          stopVoiceRecorderAll();
          vrecPendingDeleteIdx = (int16_t)idx;
          vrecView = VREC_VIEW_CONFIRM_DEL;
          renderCurrentScreen();
          return;
        }
        if (x >= 135) {
          // Play / Stop icon
          if (voiceRecorderPlaying && vrecSelectedIdx == (int16_t)idx) {
            stopVoicePlayback();
            snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "Stopped");
          } else {
            startVoicePlayback((int16_t)idx);
          }
          renderCurrentScreen();
          return;
        }
        // Tap on row info -> select recording and return to Main view
        vrecSelectedIdx = (int16_t)idx;
        vrecView = VREC_VIEW_MAIN;
        renderCurrentScreen();
        return;
      }
    }
    return;
  }

  // Main Recorder View
  // Top-left Close X -> stop active audio, free PSRAM buffers, return to Main Menu Page 8
  if (x <= 44 && y <= 34) {
    exitVoiceRecorderScreen();
    renderCurrentScreen();
    return;
  }

  // Top-right LIST badge -> open Recordings List
  if (x >= 182 && y <= 30) {
    if (!voiceRecorderRecording) {
      vrecScanRecordings();
      vrecView = VREC_VIEW_LIST;
      renderCurrentScreen();
    }
    return;
  }

  // Transport buttons (y=148..198)
  if (y >= 148 && y <= 198) {
    // 1. REC / STOP (x=8..84)
    if (x >= 8 && x <= 84) {
      if (voiceRecorderRecording) {
        stopVoiceRecording();
      } else {
        startVoiceRecording();
      }
      renderCurrentScreen();
      return;
    }
    // 2. PLAY / STOP (x=86..164)
    if (x >= 86 && x <= 164) {
      if (voiceRecorderPlaying) {
        stopVoicePlayback();
        snprintf(vrecStatusMsg, sizeof(vrecStatusMsg), "Playback stopped");
      } else if (!voiceRecorderRecording && vrecSelectedIdx >= 0 && vrecSelectedIdx < (int16_t)vrecFileCount) {
        startVoicePlayback(vrecSelectedIdx);
      }
      renderCurrentScreen();
      return;
    }
    // 3. LIST (x=166..234)
    if (x >= 166 && x <= 234) {
      if (!voiceRecorderRecording) {
        vrecScanRecordings();
        vrecView = VREC_VIEW_LIST;
        renderCurrentScreen();
      }
      return;
    }
  }

  // Bottom bar quick DEL button (x=188..232, y=202..236)
  if (y >= 202 && y <= 236 && x >= 188 && x <= 232) {
    if (!voiceRecorderRecording && !voiceRecorderPlaying &&
        vrecSelectedIdx >= 0 && vrecSelectedIdx < (int16_t)vrecFileCount) {
      vrecPendingDeleteIdx = vrecSelectedIdx;
      vrecView = VREC_VIEW_CONFIRM_DEL;
      renderCurrentScreen();
      return;
    }
  }
}

#endif // APP_VOICE_RECORDER_H
