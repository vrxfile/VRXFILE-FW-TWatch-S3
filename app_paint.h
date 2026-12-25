#ifndef APP_PAINT_H
#define APP_PAINT_H

#include <esp_heap_caps.h>
#include <inttypes.h>

// ============================================================================
// PAINT MODULE (120x86 4-BIT CANVAS, LOSSLESS FLASH GALLERY <= 2 MB, PSRAM)
//   - Working canvas (5,160 B), lossless codec scratch (12,288 B), and
//     4-slot gallery thumbnail cache (20,640 B) are allocated in PSRAM
//     (MALLOC_CAP_SPIRAM) to avoid overflowing internal DRAM.
//   - Drawings are stored in LittleFS (/paint/*.vrxp) using bit-exact
//     lossless RLE4 + packed literal compression with CRC-16 verification
//     and automatic RAW4 fallback (never expands past 5,176 B).
//   - Strict Flash storage quota: <= 2 MB (2,097,152 bytes).
//   - Full Save, Edit (overwrite existing or create new), Gallery browse
//     with live PSRAM thumbnails, and Delete with confirmation modal.
// ============================================================================

#define PAINT_FLASH_DIR            "/paint"
#define PAINT_FLASH_QUOTA_BYTES    (2UL * 1024UL * 1024UL) // 2,097,152 bytes max
#define PAINT_FS_SAFETY_MARGIN     16384UL
#define PAINT_MAX_FILES            64U
#define PAINT_VISIBLE_GALLERY_ROWS 4U

#define PAINT_HEADER_BYTES         16U
#define PAINT_FILE_VER             2U
#define PAINT_CODEC_RAW4           0U
#define PAINT_CODEC_RLE4_LOSSLESS  1U
#define PAINT_CODEC_BUF_BYTES      12288UL

enum PaintViewMode {
  PAINT_VIEW_CANVAS      = 0,
  PAINT_VIEW_GALLERY     = 1,
  PAINT_VIEW_CONFIRM_DEL = 2
};

struct PaintFileEntry {
  char name[32];         // e.g. "IMG_20261221_010512.vrxp"
  uint32_t sizeBytes;    // Compressed file size in Flash
  uint8_t codec;         // PAINT_CODEC_RLE4_LOSSLESS or PAINT_CODEC_RAW4
  uint8_t bgIdx;         // Saved background index (0..5)
};

// PSRAM-backed buffers (freed on exit from Paint)
static uint8_t* paintCodecBuf       = nullptr; // 12,288 B encode/decode scratch in PSRAM
static uint8_t* paintThumbCache     = nullptr; // 4 x 5,160 B visible gallery thumbnails in PSRAM
static int16_t paintThumbSlotIdx[PAINT_VISIBLE_GALLERY_ROWS] = {-1, -1, -1, -1};
static uint8_t paintThumbSlotBg[PAINT_VISIBLE_GALLERY_ROWS]  = {0, 0, 0, 0};
static bool paintUsingPsram         = false;
static bool paintFsReady            = false;

// Gallery & editor state
static PaintViewMode paintView      = PAINT_VIEW_CANVAS;
static PaintFileEntry paintFiles[PAINT_MAX_FILES];
static uint8_t paintFileCount       = 0U;
static int16_t paintActiveFileIdx   = -1;      // >=0 when editing an existing Flash drawing
static uint8_t paintGalleryScroll   = 0U;
static int16_t paintPendingDelIdx   = -1;
static uint32_t paintUsedBytes      = 0UL;
static uint32_t paintEffectiveQuota = PAINT_FLASH_QUOTA_BYTES;
static char paintBannerText[28]     = "SAVED TO FLASH";
static bool paintBannerIsError      = false;
static char paintStatusMsg[36]      = "PSRAM ready | 2MB Flash";

// ----------------------------------------------------------------------------
// PSRAM MEMORY MANAGEMENT (ZERO STATIC DRAM BLOAT)
// ----------------------------------------------------------------------------

static bool paintEnsurePsramBuffers() {
  if (paintCanvas != nullptr && paintCodecBuf != nullptr && paintThumbCache != nullptr) {
    return true;
  }

  bool psramOk = true;
  if (paintCanvas == nullptr) {
    paintCanvas = (uint8_t*)heap_caps_malloc(PAINT_BUF_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (paintCanvas == nullptr) {
      psramOk = false;
      paintCanvas = (uint8_t*)malloc(PAINT_BUF_BYTES);
    }
    if (paintCanvas != nullptr) {
      memset(paintCanvas, 0, PAINT_BUF_BYTES);
    }
  }

  if (paintCodecBuf == nullptr) {
    paintCodecBuf = (uint8_t*)heap_caps_malloc(PAINT_CODEC_BUF_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (paintCodecBuf == nullptr) {
      psramOk = false;
      paintCodecBuf = (uint8_t*)malloc(PAINT_CODEC_BUF_BYTES);
    }
  }

  if (paintThumbCache == nullptr) {
    size_t thumbBytes = (size_t)PAINT_VISIBLE_GALLERY_ROWS * (size_t)PAINT_BUF_BYTES;
    paintThumbCache = (uint8_t*)heap_caps_malloc(thumbBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (paintThumbCache == nullptr) {
      psramOk = false;
      paintThumbCache = (uint8_t*)malloc(thumbBytes);
    }
    for (uint8_t i = 0; i < PAINT_VISIBLE_GALLERY_ROWS; i++) {
      paintThumbSlotIdx[i] = -1;
      paintThumbSlotBg[i]  = 0U;
    }
  }

  paintUsingPsram = psramOk;
  return (paintCanvas != nullptr && paintCodecBuf != nullptr);
}

void paintFreePsramBuffers() {
  if (paintCanvas != nullptr) {
    free(paintCanvas);
    paintCanvas = nullptr;
  }
  if (paintCodecBuf != nullptr) {
    free(paintCodecBuf);
    paintCodecBuf = nullptr;
  }
  if (paintThumbCache != nullptr) {
    free(paintThumbCache);
    paintThumbCache = nullptr;
  }
  for (uint8_t i = 0; i < PAINT_VISIBLE_GALLERY_ROWS; i++) {
    paintThumbSlotIdx[i] = -1;
  }
  paintUsingPsram = false;
}

static void paintInvalidateThumbCache() {
  for (uint8_t i = 0; i < PAINT_VISIBLE_GALLERY_ROWS; i++) {
    paintThumbSlotIdx[i] = -1;
  }
}

// ----------------------------------------------------------------------------
// 4-BIT PIXEL ACCESSORS (IN PSRAM CANVAS)
// ----------------------------------------------------------------------------

inline uint8_t paintGetPixelFromBuf(const uint8_t* buf, int16_t lx, int16_t ly) {
  if (buf == nullptr || lx < 0 || lx >= PAINT_BUF_W || ly < 0 || ly >= PAINT_BUF_H) return 0U;
  uint32_t idx = (uint32_t)ly * PAINT_BUF_W + (uint32_t)lx;
  uint8_t b = buf[idx >> 1];
  return (idx & 1u) ? (uint8_t)((b >> 4) & 0x0F) : (uint8_t)(b & 0x0F);
}

inline void paintSetPixelInBuf(uint8_t* buf, int16_t lx, int16_t ly, uint8_t colorId) {
  if (buf == nullptr || lx < 0 || lx >= PAINT_BUF_W || ly < 0 || ly >= PAINT_BUF_H) return;
  uint32_t idx = (uint32_t)ly * PAINT_BUF_W + (uint32_t)lx;
  uint8_t &b = buf[idx >> 1];
  if (idx & 1u) {
    b = (uint8_t)((b & 0x0F) | ((colorId & 0x0F) << 4));
  } else {
    b = (uint8_t)((b & 0xF0) | (colorId & 0x0F));
  }
}

inline uint8_t paintGetPixel(int16_t lx, int16_t ly) {
  return paintGetPixelFromBuf(paintCanvas, lx, ly);
}

inline void paintSetPixel(int16_t lx, int16_t ly, uint8_t colorId) {
  paintSetPixelInBuf(paintCanvas, lx, ly, colorId);
}

void paintClearCanvas() {
  if (!paintEnsurePsramBuffers()) return;
  memset(paintCanvas, 0, PAINT_BUF_BYTES);
  paintStrokeStep = 0UL;
  paintSaveBannerMs = 0UL;
}

// ----------------------------------------------------------------------------
// BIT-EXACT LOSSLESS RLE4 + PACKED LITERAL CODEC WITH CRC-16 VERIFICATION
//   Header (16 bytes LE):
//     [0..3]  "VRXP"
//     [4]     version = 2
//     [5]     codec   = 1 (RLE4 lossless) or 0 (RAW4 lossless fallback)
//     [6..7]  width   = 120
//     [8..9]  height  = 86
//     [10]    bgIdx   (0..5)
//     [11]    tools   (fgIdx:4 | sizeIdx:2 | brushIdx:2)
//     [12..13] payloadBytes
//     [14..15] crc16 (CRC-16/CCITT-FALSE over uncompressed 5,160 B buffer)
//   RLE4 stream over 10,320 nibbles:
//     - Run packet:     [0x80 | (color & 0x0F)] [runLen - 1]  (1..256 pixels)
//     - Literal packet: [count - 1 (0..127)] [ceil(count/2) packed nibble bytes]
// ----------------------------------------------------------------------------

static uint16_t paintCrc16(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFFU;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t b = 0; b < 8U; b++) {
      if (crc & 0x8000U) {
        crc = (uint16_t)((crc << 1) ^ 0x1021U);
      } else {
        crc = (uint16_t)(crc << 1);
      }
    }
  }
  return crc;
}

static inline uint8_t paintGetNibbleAt(const uint8_t* packed, uint32_t pixIdx) {
  uint8_t b = packed[pixIdx >> 1];
  return (pixIdx & 1UL) ? (uint8_t)((b >> 4) & 0x0FU) : (uint8_t)(b & 0x0FU);
}

static inline void paintSetNibbleAt(uint8_t* packed, uint32_t pixIdx, uint8_t val) {
  uint8_t &b = packed[pixIdx >> 1];
  if (pixIdx & 1UL) {
    b = (uint8_t)((b & 0x0FU) | ((val & 0x0FU) << 4));
  } else {
    b = (uint8_t)((b & 0xF0U) | (val & 0x0FU));
  }
}

static uint32_t paintCompressRle4(const uint8_t* packedSrc, uint8_t* outPayload, uint32_t maxOut) {
  uint32_t pos = 0UL;
  uint32_t outPos = 0UL;
  uint8_t litBuf[128];

  while (pos < (uint32_t)PAINT_BUF_PIXELS) {
    uint8_t cur = paintGetNibbleAt(packedSrc, pos);
    uint32_t run = 1UL;
    while (pos + run < (uint32_t)PAINT_BUF_PIXELS &&
           run < 256UL &&
           paintGetNibbleAt(packedSrc, pos + run) == cur) {
      run++;
    }

    // Runs >= 4 pixels always save space (2 bytes vs >= 2..3 bytes in literal packet)
    if (run >= 4UL) {
      if (outPos + 2UL > maxOut) return 0UL;
      outPayload[outPos++] = (uint8_t)(0x80U | (cur & 0x0FU));
      outPayload[outPos++] = (uint8_t)(run - 1UL);
      pos += run;
    } else {
      // Collect literal pixels until a run >= 4 starts or 128 pixels collected
      uint8_t litLen = 0U;
      while (pos < (uint32_t)PAINT_BUF_PIXELS && litLen < 128U) {
        uint8_t v = paintGetNibbleAt(packedSrc, pos);
        uint32_t ahead = 1UL;
        while (pos + ahead < (uint32_t)PAINT_BUF_PIXELS &&
               ahead < 4UL &&
               paintGetNibbleAt(packedSrc, pos + ahead) == v) {
          ahead++;
        }
        if (ahead >= 4UL && litLen > 0U) break;
        litBuf[litLen++] = v;
        pos++;
      }
      uint32_t packedBytes = (uint32_t)((litLen + 1U) >> 1);
      if (outPos + 1UL + packedBytes > maxOut) return 0UL;
      outPayload[outPos++] = (uint8_t)(litLen - 1U);
      for (uint8_t i = 0; i < litLen; i += 2U) {
        uint8_t lo = litBuf[i] & 0x0FU;
        uint8_t hi = (i + 1U < litLen) ? (uint8_t)(litBuf[i + 1U] & 0x0FU) : 0U;
        outPayload[outPos++] = (uint8_t)(lo | (hi << 4));
      }
    }
  }
  return outPos;
}

static bool paintDecompressRle4(const uint8_t* payload, uint32_t payloadLen, uint8_t* packedDst) {
  memset(packedDst, 0, PAINT_BUF_BYTES);
  uint32_t inPos = 0UL;
  uint32_t pixPos = 0UL;

  while (inPos < payloadLen && pixPos < (uint32_t)PAINT_BUF_PIXELS) {
    uint8_t tag = payload[inPos++];
    if ((tag & 0x80U) != 0U) {
      if (inPos >= payloadLen) return false;
      uint8_t col = (uint8_t)(tag & 0x0FU);
      uint32_t run = (uint32_t)payload[inPos++] + 1UL;
      if (pixPos + run > (uint32_t)PAINT_BUF_PIXELS) return false;
      for (uint32_t k = 0; k < run; k++) {
        paintSetNibbleAt(packedDst, pixPos++, col);
      }
    } else {
      uint32_t litLen = (uint32_t)(tag & 0x7FU) + 1UL;
      uint32_t packedBytes = (litLen + 1UL) >> 1;
      if (inPos + packedBytes > payloadLen) return false;
      if (pixPos + litLen > (uint32_t)PAINT_BUF_PIXELS) return false;
      for (uint32_t i = 0; i < litLen; i += 2UL) {
        uint8_t b = payload[inPos++];
        paintSetNibbleAt(packedDst, pixPos++, (uint8_t)(b & 0x0FU));
        if (i + 1UL < litLen) {
          paintSetNibbleAt(packedDst, pixPos++, (uint8_t)((b >> 4) & 0x0FU));
        }
      }
    }
  }
  return (pixPos == (uint32_t)PAINT_BUF_PIXELS && inPos == payloadLen);
}

static uint32_t paintEncodeFileToPsram(const uint8_t* packedCanvas, uint8_t fgIdx, uint8_t bgIdx,
                                       uint8_t szIdx, uint8_t brIdx, uint8_t* outCodec) {
  if (!paintEnsurePsramBuffers() || packedCanvas == nullptr) return 0UL;

  uint8_t* payloadDst = paintCodecBuf + PAINT_HEADER_BYTES;
  uint32_t rleLen = paintCompressRle4(packedCanvas, payloadDst, PAINT_BUF_BYTES);
  uint8_t codec = PAINT_CODEC_RLE4_LOSSLESS;
  uint32_t payloadLen = rleLen;

  // Automatic lossless RAW4 fallback if RLE4 does not shrink the image
  if (rleLen == 0UL || rleLen >= (uint32_t)PAINT_BUF_BYTES) {
    codec = PAINT_CODEC_RAW4;
    payloadLen = (uint32_t)PAINT_BUF_BYTES;
    memcpy(payloadDst, packedCanvas, PAINT_BUF_BYTES);
  }

  uint16_t crc = paintCrc16(packedCanvas, PAINT_BUF_BYTES);
  uint8_t tools = (uint8_t)((fgIdx & 0x0FU) | ((szIdx & 0x03U) << 4) | ((brIdx & 0x03U) << 6));

  paintCodecBuf[0]  = 'V';
  paintCodecBuf[1]  = 'R';
  paintCodecBuf[2]  = 'X';
  paintCodecBuf[3]  = 'P';
  paintCodecBuf[4]  = PAINT_FILE_VER;
  paintCodecBuf[5]  = codec;
  paintCodecBuf[6]  = (uint8_t)(PAINT_BUF_W & 0xFFU);
  paintCodecBuf[7]  = (uint8_t)((PAINT_BUF_W >> 8) & 0xFFU);
  paintCodecBuf[8]  = (uint8_t)(PAINT_BUF_H & 0xFFU);
  paintCodecBuf[9]  = (uint8_t)((PAINT_BUF_H >> 8) & 0xFFU);
  paintCodecBuf[10] = bgIdx % PAINT_BG_COUNT;
  paintCodecBuf[11] = tools;
  paintCodecBuf[12] = (uint8_t)(payloadLen & 0xFFU);
  paintCodecBuf[13] = (uint8_t)((payloadLen >> 8) & 0xFFU);
  paintCodecBuf[14] = (uint8_t)(crc & 0xFFU);
  paintCodecBuf[15] = (uint8_t)((crc >> 8) & 0xFFU);

  if (outCodec != nullptr) *outCodec = codec;
  return (uint32_t)PAINT_HEADER_BYTES + payloadLen;
}

static bool paintDecodeFileFromBuf(const uint8_t* fileBytes, uint32_t fileLen, uint8_t* dstPackedCanvas,
                                   uint8_t* outFg, uint8_t* outBg, uint8_t* outSz, uint8_t* outBr,
                                   uint8_t* outCodec) {
  if (fileBytes == nullptr || dstPackedCanvas == nullptr || fileLen < PAINT_HEADER_BYTES) return false;
  if (fileBytes[0] != 'V' || fileBytes[1] != 'R' || fileBytes[2] != 'X' || fileBytes[3] != 'P') return false;
  if (fileBytes[4] != PAINT_FILE_VER) return false;

  uint8_t codec = fileBytes[5];
  uint16_t w = (uint16_t)fileBytes[6] | ((uint16_t)fileBytes[7] << 8);
  uint16_t h = (uint16_t)fileBytes[8] | ((uint16_t)fileBytes[9] << 8);
  if (w != PAINT_BUF_W || h != PAINT_BUF_H) return false;

  uint8_t bgIdx = fileBytes[10] % PAINT_BG_COUNT;
  uint8_t tools = fileBytes[11];
  uint8_t fgIdx = (uint8_t)(tools & 0x0FU) % PAINT_COLOR_COUNT;
  uint8_t szIdx = (uint8_t)((tools >> 4) & 0x03U) % PAINT_SIZE_COUNT;
  uint8_t brIdx = (uint8_t)((tools >> 6) & 0x03U) % PAINT_BRUSH_COUNT;
  uint16_t payloadLen = (uint16_t)fileBytes[12] | ((uint16_t)fileBytes[13] << 8);
  uint16_t expectCrc  = (uint16_t)fileBytes[14] | ((uint16_t)fileBytes[15] << 8);

  if ((uint32_t)PAINT_HEADER_BYTES + (uint32_t)payloadLen > fileLen) return false;
  const uint8_t* payload = fileBytes + PAINT_HEADER_BYTES;

  bool ok = false;
  if (codec == PAINT_CODEC_RLE4_LOSSLESS) {
    ok = paintDecompressRle4(payload, payloadLen, dstPackedCanvas);
  } else if (codec == PAINT_CODEC_RAW4 && payloadLen == PAINT_BUF_BYTES) {
    memcpy(dstPackedCanvas, payload, PAINT_BUF_BYTES);
    ok = true;
  }
  if (!ok) return false;

  uint16_t actualCrc = paintCrc16(dstPackedCanvas, PAINT_BUF_BYTES);
  if (actualCrc != expectCrc) return false;

  if (outFg != nullptr) *outFg = fgIdx;
  if (outBg != nullptr) *outBg = bgIdx;
  if (outSz != nullptr) *outSz = szIdx;
  if (outBr != nullptr) *outBr = brIdx;
  if (outCodec != nullptr) *outCodec = codec;
  return true;
}

// ----------------------------------------------------------------------------
// LITTLEFS FLASH GALLERY (STRICT <= 2 MB QUOTA)
// ----------------------------------------------------------------------------

static bool paintMountFs() {
  if (!flashFsEnsureMounted()) {
    paintFsReady = false;
    snprintf(paintStatusMsg, sizeof(paintStatusMsg), "%s",
             (flashFsErrorMsg[0] != '\0') ? flashFsErrorMsg : "Flash FS mount failed");
    return false;
  }
  fs::FS &fs = flashFs();
  if (!fs.exists(PAINT_FLASH_DIR)) {
    fs.mkdir(PAINT_FLASH_DIR);
  }
  paintFsReady = true;
  return true;
}

static void paintUpdateEffectiveQuota() {
  if (!paintMountFs()) {
    paintEffectiveQuota = PAINT_FLASH_QUOTA_BYTES;
    return;
  }
  size_t totalFs = flashFsTotalBytes();
  size_t usedFs  = flashFsUsedBytes();
  uint32_t fsFree = (totalFs > usedFs) ? (uint32_t)(totalFs - usedFs) : 0UL;
  uint32_t availForPaint = paintUsedBytes + ((fsFree > PAINT_FS_SAFETY_MARGIN) ? (fsFree - PAINT_FS_SAFETY_MARGIN) : 0UL);
  paintEffectiveQuota = (availForPaint < PAINT_FLASH_QUOTA_BYTES) ? availForPaint : PAINT_FLASH_QUOTA_BYTES;
}

static void paintScanGallery() {
  paintFileCount = 0U;
  paintUsedBytes = 0UL;
  paintInvalidateThumbCache();

  if (!paintMountFs()) return;
  File dir = flashFs().open(PAINT_FLASH_DIR);
  if (!dir || !dir.isDirectory()) {
    if (dir) dir.close();
    return;
  }

  File entry = dir.openNextFile();
  while (entry && paintFileCount < PAINT_MAX_FILES) {
    if (!entry.isDirectory()) {
      const char* rawName = entry.name();
      const char* base = strrchr(rawName, '/');
      const char* fname = (base != NULL) ? (base + 1) : rawName;
      size_t nlen = strlen(fname);
      if (nlen > 5U && strcmp(fname + nlen - 5U, ".vrxp") == 0) {
        uint32_t sz = (uint32_t)entry.size();
        uint8_t hdr[PAINT_HEADER_BYTES];
        uint8_t codec = PAINT_CODEC_RLE4_LOSSLESS;
        uint8_t bgIdx = 0U;
        if (sz >= PAINT_HEADER_BYTES && entry.read(hdr, PAINT_HEADER_BYTES) == PAINT_HEADER_BYTES) {
          if (hdr[0] == 'V' && hdr[1] == 'R' && hdr[2] == 'X' && hdr[3] == 'P') {
            codec = hdr[5];
            bgIdx = hdr[10] % PAINT_BG_COUNT;
          }
        }
        PaintFileEntry &fe = paintFiles[paintFileCount++];
        strncpy(fe.name, fname, sizeof(fe.name) - 1);
        fe.name[sizeof(fe.name) - 1] = '\0';
        fe.sizeBytes = sz;
        fe.codec = codec;
        fe.bgIdx = bgIdx;
        paintUsedBytes += sz;
      }
    }
    entry.close();
    entry = dir.openNextFile();
  }
  dir.close();

  // Sort newest-first by filename (IMG_YYYYMMDD_HHMMSS.vrxp)
  for (uint8_t i = 0; i < paintFileCount; i++) {
    for (uint8_t j = (uint8_t)(i + 1U); j < paintFileCount; j++) {
      if (strcmp(paintFiles[j].name, paintFiles[i].name) > 0) {
        PaintFileEntry tmp = paintFiles[i];
        paintFiles[i] = paintFiles[j];
        paintFiles[j] = tmp;
      }
    }
  }

  paintUpdateEffectiveQuota();
  if (paintActiveFileIdx >= (int16_t)paintFileCount) {
    paintActiveFileIdx = (paintFileCount > 0U) ? 0 : -1;
  }
  uint8_t maxScroll = (paintFileCount > PAINT_VISIBLE_GALLERY_ROWS)
                        ? (uint8_t)(paintFileCount - PAINT_VISIBLE_GALLERY_ROWS)
                        : 0U;
  if (paintGalleryScroll > maxScroll) paintGalleryScroll = maxScroll;
}

static bool paintReadFileIntoBuf(const char* fname, uint8_t* dstCanvas,
                                 uint8_t* outFg, uint8_t* outBg, uint8_t* outSz, uint8_t* outBr) {
  if (!paintEnsurePsramBuffers() || !paintMountFs() || fname == nullptr) return false;
  char fullPath[48];
  snprintf(fullPath, sizeof(fullPath), "%s/%s", PAINT_FLASH_DIR, fname);
  File f = flashFs().open(fullPath, FILE_READ);
  if (!f) return false;
  uint32_t sz = (uint32_t)f.size();
  if (sz < PAINT_HEADER_BYTES || sz > PAINT_CODEC_BUF_BYTES) {
    f.close();
    return false;
  }
  size_t got = f.read(paintCodecBuf, sz);
  f.close();
  if (got != sz) return false;
  return paintDecodeFileFromBuf(paintCodecBuf, sz, dstCanvas, outFg, outBg, outSz, outBr, nullptr);
}

static void paintEnsureVisibleThumbsLoaded() {
  if (!paintEnsurePsramBuffers() || paintThumbCache == nullptr) return;
  for (uint8_t row = 0; row < PAINT_VISIBLE_GALLERY_ROWS; row++) {
    uint8_t idx = (uint8_t)(paintGalleryScroll + row);
    if (idx >= paintFileCount) {
      paintThumbSlotIdx[row] = -1;
      continue;
    }
    if (paintThumbSlotIdx[row] == (int16_t)idx) continue;

    uint8_t* slotBuf = paintThumbCache + ((size_t)row * (size_t)PAINT_BUF_BYTES);
    uint8_t bg = paintFiles[idx].bgIdx;
    if (paintReadFileIntoBuf(paintFiles[idx].name, slotBuf, nullptr, &bg, nullptr, nullptr)) {
      paintThumbSlotIdx[row] = (int16_t)idx;
      paintThumbSlotBg[row]  = bg;
    } else {
      memset(slotBuf, 0, PAINT_BUF_BYTES);
      paintThumbSlotIdx[row] = (int16_t)idx;
      paintThumbSlotBg[row]  = paintFiles[idx].bgIdx;
    }
  }
}

static void paintBuildNewFilename(char* out, size_t outSize) {
  if (rtcTime.year >= 2020U && rtcTime.month >= 1U && rtcTime.month <= 12U && rtcTime.day >= 1U && rtcTime.day <= 31U) {
    snprintf(out, outSize, "IMG_%04u%02u%02u_%02u%02u%02u.vrxp",
             (uint16_t)rtcTime.year, (uint16_t)rtcTime.month, (uint16_t)rtcTime.day,
             (uint16_t)rtcTime.hour, (uint16_t)rtcTime.minute, (uint16_t)rtcTime.second);
    // Avoid collision within the same second
    char probePath[48];
    snprintf(probePath, sizeof(probePath), "%s/%s", PAINT_FLASH_DIR, out);
    if (!flashFs().exists(probePath)) return;
  }
  for (uint16_t n = 1; n < 9999U; n++) {
    snprintf(out, outSize, "IMG_%04u.vrxp", n);
    char probePath[48];
    snprintf(probePath, sizeof(probePath), "%s/%s", PAINT_FLASH_DIR, out);
    if (!flashFs().exists(probePath)) return;
  }
  snprintf(out, outSize, "IMG_LAST.vrxp");
}

static void paintFormatSizeShort(uint32_t bytes, char* out, size_t outSize) {
  if (bytes >= 1048576UL) {
    uint32_t tenths = (bytes * 10UL) / 1048576UL;
    snprintf(out, outSize, "%" PRIu32 ".%" PRIu32 "M", tenths / 10UL, tenths % 10UL);
  } else if (bytes >= 1024UL) {
    uint32_t tenths = (bytes * 10UL) / 1024UL;
    snprintf(out, outSize, "%" PRIu32 ".%" PRIu32 "K", tenths / 10UL, tenths % 10UL);
  } else {
    snprintf(out, outSize, "%" PRIu32 "B", bytes);
  }
}

void savePaintToFlash() {
  if (!paintEnsurePsramBuffers()) {
    snprintf(paintBannerText, sizeof(paintBannerText), "PSRAM ALLOC ERR");
    paintBannerIsError = true;
    return;
  }

  uint8_t codecUsed = PAINT_CODEC_RLE4_LOSSLESS;
  uint32_t fileLen = paintEncodeFileToPsram(
    paintCanvas,
    paintColorIdx % PAINT_COLOR_COUNT,
    paintBgIdx % PAINT_BG_COUNT,
    paintSizeIdx % PAINT_SIZE_COUNT,
    paintBrushIdx % PAINT_BRUSH_COUNT,
    &codecUsed
  );
  if (fileLen < PAINT_HEADER_BYTES) {
    snprintf(paintBannerText, sizeof(paintBannerText), "ENCODE ERROR");
    paintBannerIsError = true;
    return;
  }

  bool isUpdating = (paintActiveFileIdx >= 0 && paintActiveFileIdx < (int16_t)paintFileCount);
  if (!isUpdating && paintFileCount >= PAINT_MAX_FILES) {
    snprintf(paintBannerText, sizeof(paintBannerText), "MAX %u FILES", (uint16_t)PAINT_MAX_FILES);
    paintBannerIsError = true;
    return;
  }

  if (paintMountFs()) {
    paintUpdateEffectiveQuota();
    uint32_t oldSize = isUpdating ? paintFiles[paintActiveFileIdx].sizeBytes : 0UL;
    uint32_t projectedUsed = (paintUsedBytes >= oldSize) ? (paintUsedBytes - oldSize + fileLen) : fileLen;

    if (projectedUsed > paintEffectiveQuota || projectedUsed > PAINT_FLASH_QUOTA_BYTES) {
      snprintf(paintBannerText, sizeof(paintBannerText), "2MB QUOTA FULL");
      paintBannerIsError = true;
      snprintf(paintStatusMsg, sizeof(paintStatusMsg), "Quota 2.0M full");
      return;
    }

    char targetName[32];
    if (isUpdating) {
      strncpy(targetName, paintFiles[paintActiveFileIdx].name, sizeof(targetName) - 1);
      targetName[sizeof(targetName) - 1] = '\0';
    } else {
      paintBuildNewFilename(targetName, sizeof(targetName));
    }

    char fullPath[48];
    snprintf(fullPath, sizeof(fullPath), "%s/%s", PAINT_FLASH_DIR, targetName);
    File f = flashFs().open(fullPath, FILE_WRITE);
    if (f) {
      size_t wr = f.write(paintCodecBuf, fileLen);
      f.close();
      if (wr == fileLen) {
        paintScanGallery();
        // Locate saved/updated file index
        paintActiveFileIdx = -1;
        for (uint8_t i = 0; i < paintFileCount; i++) {
          if (strcmp(paintFiles[i].name, targetName) == 0) {
            paintActiveFileIdx = (int16_t)i;
            break;
          }
        }
        char szStr[10];
        paintFormatSizeShort(fileLen, szStr, sizeof(szStr));
        snprintf(paintBannerText, sizeof(paintBannerText), "%s %s %s",
                 isUpdating ? "UPD" : "SAVED",
                 szStr,
                 (codecUsed == PAINT_CODEC_RLE4_LOSSLESS) ? "RLE" : "RAW");
        paintBannerIsError = false;
        snprintf(paintStatusMsg, sizeof(paintStatusMsg), "%s (%s lossless)",
                 isUpdating ? "Updated" : "Saved", szStr);
      } else {
        snprintf(paintBannerText, sizeof(paintBannerText), "FLASH WRITE ERR");
        paintBannerIsError = true;
      }
    } else {
      snprintf(paintBannerText, sizeof(paintBannerText), "FS OPEN ERROR");
      paintBannerIsError = true;
    }
  } else {
    snprintf(paintBannerText, sizeof(paintBannerText), "%s",
             (flashFsErrorMsg[0] != '\0') ? flashFsErrorMsg : "FLASH FS MOUNT ERR");
    paintBannerIsError = true;
    snprintf(paintStatusMsg, sizeof(paintStatusMsg), "%s",
             (flashFsErrorMsg[0] != '\0') ? flashFsErrorMsg : "Flash FS mount failed");
  }

  // Keep lightweight NVS tool preference sync ("paint_img") for legacy compatibility
  if (paintPrefs.begin("paint_img", false)) {
    paintPrefs.putUChar("ver", 2);
    paintPrefs.putUChar("fg", paintColorIdx % PAINT_COLOR_COUNT);
    paintPrefs.putUChar("bg", paintBgIdx % PAINT_BG_COUNT);
    paintPrefs.putUChar("sz", paintSizeIdx % PAINT_SIZE_COUNT);
    paintPrefs.putUChar("br", paintBrushIdx % PAINT_BRUSH_COUNT);
    paintPrefs.end();
  }
}

static bool paintOpenDrawingForEdit(int16_t idx) {
  if (idx < 0 || idx >= (int16_t)paintFileCount) return false;
  if (!paintEnsurePsramBuffers()) return false;

  uint8_t fg = paintColorIdx;
  uint8_t bg = paintBgIdx;
  uint8_t sz = paintSizeIdx;
  uint8_t br = paintBrushIdx;
  if (!paintReadFileIntoBuf(paintFiles[idx].name, paintCanvas, &fg, &bg, &sz, &br)) {
    snprintf(paintStatusMsg, sizeof(paintStatusMsg), "Decode CRC error");
    return false;
  }
  paintColorIdx = fg;
  paintBgIdx    = bg;
  paintSizeIdx  = sz;
  paintBrushIdx = br;
  paintActiveFileIdx = idx;
  paintStrokeStep = 0UL;
  paintSaveBannerMs = 0UL;
  paintView = PAINT_VIEW_CANVAS;
  snprintf(paintStatusMsg, sizeof(paintStatusMsg), "Editing %s", paintFiles[idx].name);
  return true;
}

static void paintStartNewDrawing() {
  paintClearCanvas();
  paintActiveFileIdx = -1;
  paintView = PAINT_VIEW_CANVAS;
  snprintf(paintStatusMsg, sizeof(paintStatusMsg), "New canvas (PSRAM)");
}

static void paintDeleteDrawing(int16_t idx) {
  if (idx < 0 || idx >= (int16_t)paintFileCount) return;
  if (!paintMountFs()) return;

  char delName[32];
  strncpy(delName, paintFiles[idx].name, sizeof(delName) - 1);
  delName[sizeof(delName) - 1] = '\0';

  bool deletingActive = (paintActiveFileIdx == idx);
  char activeName[32] = "";
  if (!deletingActive && paintActiveFileIdx >= 0 && paintActiveFileIdx < (int16_t)paintFileCount) {
    strncpy(activeName, paintFiles[paintActiveFileIdx].name, sizeof(activeName) - 1);
    activeName[sizeof(activeName) - 1] = '\0';
  }

  char fullPath[48];
  snprintf(fullPath, sizeof(fullPath), "%s/%s", PAINT_FLASH_DIR, delName);
  flashFs().remove(fullPath);

  paintScanGallery();
  if (deletingActive) {
    paintActiveFileIdx = -1;
    paintClearCanvas();
  } else if (activeName[0] != '\0') {
    paintActiveFileIdx = -1;
    for (uint8_t i = 0; i < paintFileCount; i++) {
      if (strcmp(paintFiles[i].name, activeName) == 0) {
        paintActiveFileIdx = (int16_t)i;
        break;
      }
    }
  }
  snprintf(paintStatusMsg, sizeof(paintStatusMsg), "Drawing deleted");
}

void loadPaintFromFlash() {
  paintView = PAINT_VIEW_CANVAS;
  paintPendingDelIdx = -1;
  paintClearCanvas();
  paintScanGallery();

  // If Flash gallery has saved lossless drawings, open the newest one for viewing/editing
  if (paintFileCount > 0U) {
    paintOpenDrawingForEdit(0);
    return;
  }

  // Legacy migration fallback from NVS Preferences ("paint_img" v1)
  if (paintPrefs.begin("paint_img", true)) {
    uint8_t ver = paintPrefs.getUChar("ver", 0);
    if (ver >= 1U) {
      paintColorIdx = paintPrefs.getUChar("fg", 5) % PAINT_COLOR_COUNT;
      paintBgIdx    = paintPrefs.getUChar("bg", 0) % PAINT_BG_COUNT;
      paintSizeIdx  = paintPrefs.getUChar("sz", 1) % PAINT_SIZE_COUNT;
      paintBrushIdx = paintPrefs.getUChar("br", 0) % PAINT_BRUSH_COUNT;
      if (ver == 1U && paintCanvas != nullptr) {
        size_t n0 = paintPrefs.getBytesLength("p0");
        size_t n1 = paintPrefs.getBytesLength("p1");
        if (n0 == PAINT_CHUNK_BYTES && n1 == (PAINT_BUF_BYTES - PAINT_CHUNK_BYTES)) {
          paintPrefs.getBytes("p0", paintCanvas, PAINT_CHUNK_BYTES);
          paintPrefs.getBytes("p1", paintCanvas + PAINT_CHUNK_BYTES, PAINT_BUF_BYTES - PAINT_CHUNK_BYTES);
        }
      }
    }
    paintPrefs.end();
  }
  paintActiveFileIdx = -1;
  if (paintFsReady) {
    snprintf(paintStatusMsg, sizeof(paintStatusMsg), "%s | 2.0M Flash",
             paintUsingPsram ? "PSRAM 38KB" : "DRAM");
  }
}

// ----------------------------------------------------------------------------
// BRUSH ENGINE (ROUND / SQUARE / SPRAY / DASHED)
// ----------------------------------------------------------------------------

static uint32_t paintSprayHash(int32_t x, int32_t y, uint32_t step) {
  uint32_t h = (uint32_t)(x * 374761393L + y * 668265263L) + step * 1442695041UL;
  h = (h ^ (h >> 13)) * 1274126177UL;
  return h ^ (h >> 16);
}

void paintStampBrush(int16_t lx, int16_t ly, uint8_t colorId, uint8_t size, uint8_t brushIdx, uint32_t step) {
  // Brush 3 = Dashed: skip alternating 4-step segments
  if (brushIdx == 3U && ((step / 4UL) & 1UL) == 1UL) return;

  int16_t radius = (size > 0U) ? (int16_t)(size - 1U) : 0;

  if (brushIdx == 2U) {
    // Brush 2 = Spray airbrush scatter
    int16_t sprayR = (size + 2U < 2U) ? 2 : (int16_t)(size + 2U);
    uint8_t dots   = (size * 3U < 4U) ? 4U : (uint8_t)(size * 3U);
    for (uint8_t i = 0; i < dots; i++) {
      uint32_t h1 = paintSprayHash(lx + i, ly, step + (uint32_t)i * 7UL);
      uint32_t h2 = paintSprayHash(lx, ly + i, step + (uint32_t)i * 13UL + 3UL);
      int16_t ox = (int16_t)(h1 % (uint32_t)(sprayR * 2 + 1)) - sprayR;
      int16_t oy = (int16_t)(h2 % (uint32_t)(sprayR * 2 + 1)) - sprayR;
      if (ox * ox + oy * oy <= sprayR * sprayR) {
        paintSetPixel(lx + ox, ly + oy, colorId);
      }
    }
    return;
  }

  for (int16_t dy = -radius; dy <= radius; dy++) {
    for (int16_t dx = -radius; dx <= radius; dx++) {
      if (brushIdx == 0U || brushIdx == 3U) {
        if (dx * dx + dy * dy <= radius * radius + radius) {
          paintSetPixel(lx + dx, ly + dy, colorId);
        }
      } else {
        paintSetPixel(lx + dx, ly + dy, colorId);
      }
    }
  }
}

void paintDrawSegment(int16_t sx0, int16_t sy0, int16_t sx1, int16_t sy1) {
  if (!paintEnsurePsramBuffers()) return;
  if (sy0 < PAINT_CANVAS_Y || sy0 >= PAINT_CANVAS_Y + PAINT_CANVAS_H) return;
  if (sy1 < PAINT_CANVAS_Y || sy1 >= PAINT_CANVAS_Y + PAINT_CANVAS_H) return;

  int16_t x0 = constrain(sx0 / 2, 0, PAINT_BUF_W - 1);
  int16_t y0 = constrain((sy0 - PAINT_CANVAS_Y) / 2, 0, PAINT_BUF_H - 1);
  int16_t x1 = constrain(sx1 / 2, 0, PAINT_BUF_W - 1);
  int16_t y1 = constrain((sy1 - PAINT_CANVAS_Y) / 2, 0, PAINT_BUF_H - 1);

  uint8_t colorId = (uint8_t)((paintColorIdx % PAINT_COLOR_COUNT) + 1U);
  uint8_t sz      = PAINT_SIZES[paintSizeIdx % PAINT_SIZE_COUNT];
  uint8_t br      = paintBrushIdx % PAINT_BRUSH_COUNT;

  int16_t dx = abs(x1 - x0);
  int16_t dy = abs(y1 - y0);
  int16_t sx = (x0 < x1) ? 1 : -1;
  int16_t sy = (y0 < y1) ? 1 : -1;
  int16_t err = dx - dy;

  for (int16_t guard = 0; guard < 512; guard++) {
    paintStampBrush(x0, y0, colorId, sz, br, paintStrokeStep);
    paintStrokeStep++;
    if (x0 == x1 && y0 == y1) break;
    int16_t e2 = 2 * err;
    if (e2 > -dy) {
      err -= dy;
      x0 += sx;
    }
    if (e2 < dx) {
      err += dx;
      y0 += sy;
    }
  }
}

// ----------------------------------------------------------------------------
// 240x240 UI RENDERING (CANVAS EDITOR + FLASH GALLERY + DELETE MODAL)
// ----------------------------------------------------------------------------

static void drawPaintCanvasView() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right Flash Gallery button (x=194..236, y=3..25)
  char galBadge[12];
  snprintf(galBadge, sizeof(galBadge), "IMG:%u", (uint16_t)paintFileCount);
  canvas.fillRoundRect(194, 3, 42, 22, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(194, 3, 42, 22, 5, COLOR_ACCENT);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString(galBadge, 215, 14);

  // Drawing canvas region (x=0..239, y=28..199 -> 120x86 logical pixels scaled 2x2)
  uint16_t bgCol = PAINT_BG_COLORS[paintBgIdx % PAINT_BG_COUNT];
  canvas.fillRect(0, PAINT_CANVAS_Y, 240, PAINT_CANVAS_H, bgCol);

  if (paintCanvas != nullptr) {
    for (int16_t ly = 0; ly < PAINT_BUF_H; ly++) {
      int16_t sy = PAINT_CANVAS_Y + ly * 2;
      for (int16_t lx = 0; lx < PAINT_BUF_W; lx++) {
        uint8_t pix = paintGetPixel(lx, ly);
        if (pix > 0U && pix <= PAINT_COLOR_COUNT) {
          canvas.fillRect(lx * 2, sy, 2, 2, PAINT_COLORS[pix - 1U]);
        }
      }
    }
  }

  // Subtle divider above bottom toolbar
  canvas.drawFastHLine(0, 199, 240, COLOR_HEX_BORDER);
  canvas.fillRect(0, 200, 240, 40, COLOR_TOPBAR);

  // Bottom 6 buttons (y=202..238, w=37 each): COL, BG, SZ, BR, CLR, SAVE
  const int16_t btnY = 202;
  const int16_t btnH = 36;
  const int16_t btnW = 37;
  uint16_t fgCol = PAINT_COLORS[paintColorIdx % PAINT_COLOR_COUNT];
  uint8_t szVal  = PAINT_SIZES[paintSizeIdx % PAINT_SIZE_COUNT];
  uint8_t brIdx  = paintBrushIdx % PAINT_BRUSH_COUNT;

  // 0: Line Color (x=3..40)
  canvas.fillRoundRect(3, btnY, btnW, btnH, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(3, btnY, btnW, btnH, 5, COLOR_ACCENT);
  canvas.fillRoundRect(8, btnY + 5, 27, 13, 3, fgCol);
  canvas.drawRoundRect(8, btnY + 5, 27, 13, 3, COLOR_HEX_BORDER);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString("COL", 21, btnY + 28);

  // 1: Background Color (x=42..79)
  canvas.fillRoundRect(42, btnY, btnW, btnH, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(42, btnY, btnW, btnH, 5, COLOR_HEX_BORDER);
  canvas.fillRoundRect(47, btnY + 5, 27, 13, 3, bgCol);
  canvas.drawRoundRect(47, btnY + 5, 27, 13, 3, COLOR_ACCENT);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString("BG", 60, btnY + 28);

  // 2: Thickness Size (x=81..118)
  canvas.fillRoundRect(81, btnY, btnW, btnH, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(81, btnY, btnW, btnH, 5, COLOR_HEX_BORDER);
  uint8_t dotR = (szVal == 1U) ? 2U : (szVal == 2U) ? 3U : (szVal == 4U) ? 5U : 6U;
  canvas.fillCircle(99, btnY + 11, dotR, COLOR_ACCENT);
  char szBuf[8];
  snprintf(szBuf, sizeof(szBuf), "%upx", (uint16_t)(szVal * 2U));
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString(szBuf, 99, btnY + 28);

  // 3: Brush Type (x=120..157)
  canvas.fillRoundRect(120, btnY, btnW, btnH, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(120, btnY, btnW, btnH, 5, COLOR_HEX_BORDER);
  if (brIdx == 0U) {
    canvas.fillCircle(138, btnY + 11, 5, COLOR_TEXT);
  } else if (brIdx == 1U) {
    canvas.fillRect(133, btnY + 6, 10, 10, COLOR_TEXT);
  } else if (brIdx == 2U) {
    canvas.fillCircle(134, btnY + 8, 1, COLOR_ACCENT);
    canvas.fillCircle(141, btnY + 7, 1, COLOR_ACCENT);
    canvas.fillCircle(138, btnY + 11, 1, COLOR_TEXT);
    canvas.fillCircle(133, btnY + 14, 1, COLOR_ACCENT);
    canvas.fillCircle(143, btnY + 14, 1, COLOR_TEXT);
  } else {
    canvas.fillRect(126, btnY + 10, 6, 3, COLOR_ACCENT);
    canvas.fillRect(135, btnY + 10, 6, 3, COLOR_ACCENT);
    canvas.fillRect(144, btnY + 10, 6, 3, COLOR_ACCENT);
  }
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString(PAINT_BRUSH_NAMES[brIdx], 138, btnY + 28);

  // 4: Clear Canvas (x=159..196)
  canvas.fillRoundRect(159, btnY, btnW, btnH, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(159, btnY, btnW, btnH, 5, COLOR_RED);
  canvas.drawLine(173, btnY + 7, 182, btnY + 16, COLOR_RED);
  canvas.drawLine(182, btnY + 7, 173, btnY + 16, COLOR_RED);
  canvas.setTextColor(COLOR_RED, COLOR_HEX_FILL);
  canvas.drawString("CLR", 177, btnY + 28);

  // 5: Save / Update Lossless to Flash (x=198..235)
  bool justSaved = (paintSaveBannerMs != 0UL && (millis() - paintSaveBannerMs < 1600UL));
  uint16_t svCol = (justSaved && paintBannerIsError) ? COLOR_RED : COLOR_GREEN;
  uint16_t svFill = justSaved ? svCol : COLOR_HEX_ACTIVE;
  canvas.fillRoundRect(198, btnY, btnW, btnH, 5, svFill);
  canvas.drawRoundRect(198, btnY, btnW, btnH, 5, svCol);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(justSaved ? COLOR_BG : svCol, svFill);
  if (justSaved) {
    canvas.drawString(paintBannerIsError ? "ERR" : "OK!", 216, btnY + 18);
  } else {
    canvas.drawString((paintActiveFileIdx >= 0) ? "UPD" : "SAVE", 216, btnY + 18);
  }

  // Brief banner overlay on top of canvas after Save/Update/Error
  if (justSaved) {
    uint16_t bCol = paintBannerIsError ? COLOR_RED : COLOR_GREEN;
    canvas.fillRoundRect(46, 34, 148, 20, 6, COLOR_TOPBAR);
    canvas.drawRoundRect(46, 34, 148, 20, 6, bCol);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(bCol, COLOR_TOPBAR);
    canvas.drawString(paintBannerText, 120, 44);
  }
}

static void drawPaintGalleryThumb(int16_t ox, int16_t oy, uint8_t row) {
  const int16_t tw = 40;
  const int16_t th = 29;
  uint16_t bgCol = PAINT_BG_COLORS[paintThumbSlotBg[row] % PAINT_BG_COUNT];
  canvas.fillRect(ox, oy, tw, th, bgCol);
  if (paintThumbCache != nullptr && paintThumbSlotIdx[row] >= 0) {
    const uint8_t* slotBuf = paintThumbCache + ((size_t)row * (size_t)PAINT_BUF_BYTES);
    for (int16_t ty = 0; ty < th; ty++) {
      int16_t ly = (int16_t)(((int32_t)ty * PAINT_BUF_H) / th);
      for (int16_t tx = 0; tx < tw; tx++) {
        int16_t lx = (int16_t)(((int32_t)tx * PAINT_BUF_W) / tw);
        uint8_t pix = paintGetPixelFromBuf(slotBuf, lx, ly);
        if (pix > 0U && pix <= PAINT_COLOR_COUNT) {
          canvas.drawPixel(ox + tx, oy + ty, PAINT_COLORS[pix - 1U]);
        }
      }
    }
  }
  canvas.drawRect(ox, oy, tw, th, COLOR_HEX_BORDER);
}

static void drawPaintGalleryView() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftArrowIcon(); // Back to Canvas Editor

  // Top-right +NEW button (x=184..236, y=3..25)
  canvas.fillRoundRect(184, 3, 52, 22, 5, 0x0260);
  canvas.drawRoundRect(184, 3, 52, 22, 5, COLOR_GREEN);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_GREEN, 0x0260);
  canvas.drawString("+NEW", 210, 14);

  // Header line (y=29..45): Gallery (N) + PSRAM badge + used/2M
  char titleBuf[20];
  snprintf(titleBuf, sizeof(titleBuf), "Gallery(%u)", (uint16_t)paintFileCount);
  canvas.setTextDatum(middle_left);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_TEXT, COLOR_BG);
  canvas.drawString(titleBuf, 8, 37);

  uint16_t memCol = paintUsingPsram ? 0x07FF : 0xFFE0;
  canvas.fillRoundRect(96, 30, 46, 14, 3, COLOR_HEX_FILL);
  canvas.drawRoundRect(96, 30, 46, 14, 3, memCol);
  canvas.setTextDatum(middle_center);
  canvas.setTextColor(memCol, COLOR_HEX_FILL);
  canvas.drawString(paintUsingPsram ? "PSRAM" : "DRAM", 119, 37);

  char usedStr[10], qHdr[20];
  paintFormatSizeShort(paintUsedBytes, usedStr, sizeof(usedStr));
  snprintf(qHdr, sizeof(qHdr), "%s/2.0M", usedStr);
  canvas.setTextDatum(middle_right);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString(qHdr, 232, 37);

  if (paintFileCount == 0U) {
    canvas.fillRoundRect(12, 74, 216, 72, 8, COLOR_HEX_FILL);
    canvas.drawRoundRect(12, 74, 216, 72, 8, COLOR_HEX_BORDER);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
    canvas.drawString("No saved drawings", 120, 102);
    canvas.setFont(&fonts::Font0);
    canvas.drawString("Draw and tap SAVE", 120, 124);
  } else {
    paintEnsureVisibleThumbsLoaded();
    uint8_t maxScroll = (paintFileCount > PAINT_VISIBLE_GALLERY_ROWS)
                          ? (uint8_t)(paintFileCount - PAINT_VISIBLE_GALLERY_ROWS)
                          : 0U;
    if (paintGalleryScroll > maxScroll) paintGalleryScroll = maxScroll;

    for (uint8_t row = 0; row < PAINT_VISIBLE_GALLERY_ROWS; row++) {
      uint8_t idx = (uint8_t)(paintGalleryScroll + row);
      if (idx >= paintFileCount) break;

      int16_t ry = (int16_t)(49 + row * 37);
      bool isActive = ((int16_t)idx == paintActiveFileIdx);
      uint16_t rowFill = isActive ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL;
      uint16_t rowBord = isActive ? COLOR_ACCENT : COLOR_HEX_BORDER;

      // Thumbnail + Info box (x=6..133)
      canvas.fillRoundRect(6, ry, 128, 33, 5, rowFill);
      canvas.drawRoundRect(6, ry, 128, 33, 5, rowBord);

      drawPaintGalleryThumb(8, (int16_t)(ry + 2), row);

      const PaintFileEntry &fe = paintFiles[idx];
      const char* disp = (strncmp(fe.name, "IMG_", 4) == 0) ? (fe.name + 4) : fe.name;
      char shortName[18];
      strncpy(shortName, disp, sizeof(shortName) - 1);
      shortName[sizeof(shortName) - 1] = '\0';
      char* dot = strrchr(shortName, '.');
      if (dot != NULL) *dot = '\0';

      char szBuf[10], metaBuf[22];
      paintFormatSizeShort(fe.sizeBytes, szBuf, sizeof(szBuf));
      snprintf(metaBuf, sizeof(metaBuf), "%s %s", szBuf,
               (fe.codec == PAINT_CODEC_RLE4_LOSSLESS) ? "RLE" : "RAW");

      canvas.setClipRect(50, ry + 1, 82, 31);
      canvas.setTextDatum(middle_left);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(isActive ? COLOR_ACCENT : COLOR_TEXT, rowFill);
      canvas.drawString(shortName, 51, ry + 10);
      canvas.setTextColor(COLOR_SUBTEXT, rowFill);
      canvas.drawString(metaBuf, 51, ry + 23);
      canvas.clearClipRect();

      // Inline EDIT button (x=137..164)
      canvas.fillRoundRect(137, ry, 28, 33, 5, isActive ? 0x0260 : COLOR_HEX_FILL);
      canvas.drawRoundRect(137, ry, 28, 33, 5, COLOR_GREEN);
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(COLOR_GREEN, isActive ? 0x0260 : COLOR_HEX_FILL);
      canvas.drawString("ED", 151, ry + 17);

      // Inline DELETE button (x=168..194)
      canvas.fillRoundRect(168, ry, 27, 33, 5, 0x3800);
      canvas.drawRoundRect(168, ry, 27, 33, 5, COLOR_RED);
      canvas.drawLine(176, ry + 11, 186, ry + 21, COLOR_RED);
      canvas.drawLine(186, ry + 11, 176, ry + 21, COLOR_RED);
    }

    // Right scroll UP / DOWN buttons (x=199..233)
    bool canUp   = (paintGalleryScroll > 0U);
    bool canDown = (paintGalleryScroll < maxScroll);

    canvas.fillRoundRect(199, 49, 34, 56, 6, COLOR_HEX_FILL);
    canvas.drawRoundRect(199, 49, 34, 56, 6, canUp ? COLOR_ACCENT : COLOR_HEX_BORDER);
    canvas.fillTriangle(216, 68, 208, 85, 224, 85, canUp ? COLOR_ACCENT : COLOR_SUBTEXT);

    char pgBuf[10];
    snprintf(pgBuf, sizeof(pgBuf), "%u/%u",
             (uint16_t)(paintGalleryScroll + 1U),
             (uint16_t)(maxScroll + 1U));
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString(pgBuf, 216, 121);

    canvas.fillRoundRect(199, 137, 34, 56, 6, COLOR_HEX_FILL);
    canvas.drawRoundRect(199, 137, 34, 56, 6, canDown ? COLOR_ACCENT : COLOR_HEX_BORDER);
    canvas.fillTriangle(216, 174, 208, 157, 224, 157, canDown ? COLOR_ACCENT : COLOR_SUBTEXT);
  }

  // Footer: 2 MB Flash Quota Bar + status (y=201..235)
  canvas.fillRoundRect(6, 201, 228, 34, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(6, 201, 228, 34, 6, COLOR_HEX_BORDER);

  uint32_t pct = (paintEffectiveQuota > 0UL)
                   ? (uint32_t)(((uint64_t)paintUsedBytes * 100ULL) / (uint64_t)paintEffectiveQuota)
                   : 0UL;
  if (pct > 100UL) pct = 100UL;
  int16_t fw = (int16_t)((pct * 208UL) / 100UL);
  canvas.fillRoundRect(14, 221, 212, 8, 3, 0x10A2);
  if (fw > 0) {
    uint16_t qCol = (pct >= 90UL) ? COLOR_RED : ((pct >= 70UL) ? 0xFFE0 : COLOR_ACCENT);
    canvas.fillRoundRect(15, 222, fw, 6, 2, qCol);
  }
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString(paintStatusMsg, 120, 211);
}

static void drawPaintConfirmDeleteModal() {
  drawPaintGalleryView();

  canvas.fillRoundRect(18, 60, 204, 128, 10, 0x0841);
  canvas.drawRoundRect(18, 60, 204, 128, 10, COLOR_RED);
  canvas.drawRoundRect(19, 61, 202, 126, 9, COLOR_RED);

  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_RED, 0x0841);
  canvas.drawString("Delete drawing?", 120, 80);

  if (paintPendingDelIdx >= 0 && paintPendingDelIdx < (int16_t)paintFileCount) {
    const PaintFileEntry &fe = paintFiles[paintPendingDelIdx];
    char szBuf[10], infoBuf[24];
    paintFormatSizeShort(fe.sizeBytes, szBuf, sizeof(szBuf));
    snprintf(infoBuf, sizeof(infoBuf), "%s | Lossless", szBuf);

    canvas.setClipRect(24, 94, 192, 40);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_TEXT, 0x0841);
    canvas.drawString(fe.name, 120, 104);
    canvas.setTextColor(COLOR_SUBTEXT, 0x0841);
    canvas.drawString(infoBuf, 120, 120);
    canvas.clearClipRect();
  }

  // Cancel (x=28..112, y=144..176)
  canvas.fillRoundRect(28, 144, 84, 32, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(28, 144, 84, 32, 6, COLOR_ACCENT);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString("Cancel", 70, 160);

  // Delete (x=128..212, y=144..176)
  canvas.fillRoundRect(128, 144, 84, 32, 6, 0x5800);
  canvas.drawRoundRect(128, 144, 84, 32, 6, COLOR_RED);
  canvas.setTextColor(COLOR_TEXT, 0x5800);
  canvas.drawString("Delete", 170, 160);
}

void drawPaintScreen() {
  if (paintView == PAINT_VIEW_CONFIRM_DEL) {
    drawPaintConfirmDeleteModal();
  } else if (paintView == PAINT_VIEW_GALLERY) {
    drawPaintGalleryView();
  } else {
    drawPaintCanvasView();
  }
}

// ----------------------------------------------------------------------------
// TOUCH INPUT HANDLERS (CANVAS + GALLERY + DELETE CONFIRMATION)
// ----------------------------------------------------------------------------

void handlePaintScreenTap(int16_t x, int16_t y) {
  // 1. Delete Confirmation Modal
  if (paintView == PAINT_VIEW_CONFIRM_DEL) {
    paintDrawing = false;
    if (y >= 140 && y <= 182 && x >= 24 && x <= 116) {
      paintPendingDelIdx = -1;
      paintView = PAINT_VIEW_GALLERY;
      renderCurrentScreen();
      return;
    }
    if (y >= 140 && y <= 182 && x >= 124 && x <= 216) {
      int16_t idx = paintPendingDelIdx;
      paintPendingDelIdx = -1;
      paintDeleteDrawing(idx);
      paintView = PAINT_VIEW_GALLERY;
      renderCurrentScreen();
      return;
    }
    return;
  }

  // 2. Flash Gallery View
  if (paintView == PAINT_VIEW_GALLERY) {
    paintDrawing = false;
    // Top-left back arrow -> return to Canvas Editor
    if (x <= 44 && y <= 34) {
      paintView = PAINT_VIEW_CANVAS;
      renderCurrentScreen();
      return;
    }
    // Top-right +NEW button -> start fresh blank drawing
    if (x >= 180 && y <= 34) {
      paintStartNewDrawing();
      renderCurrentScreen();
      return;
    }
    // Scroll UP / DOWN buttons
    uint8_t maxScroll = (paintFileCount > PAINT_VISIBLE_GALLERY_ROWS)
                          ? (uint8_t)(paintFileCount - PAINT_VISIBLE_GALLERY_ROWS)
                          : 0U;
    if (x >= 197 && y >= 47 && y <= 109) {
      if (paintGalleryScroll > 0U) {
        paintGalleryScroll--;
        paintInvalidateThumbCache();
        renderCurrentScreen();
      }
      return;
    }
    if (x >= 197 && y >= 133 && y <= 196) {
      if (paintGalleryScroll < maxScroll) {
        paintGalleryScroll++;
        paintInvalidateThumbCache();
        renderCurrentScreen();
      }
      return;
    }
    // Gallery rows (4 visible rows, y=49..197, pitch 37)
    if (y >= 49 && y < 197 && x >= 6 && x <= 196) {
      uint8_t row = (uint8_t)((y - 49) / 37);
      uint8_t idx = (uint8_t)(paintGalleryScroll + row);
      if (idx < paintFileCount) {
        if (x >= 166) {
          // Delete drawing
          paintPendingDelIdx = (int16_t)idx;
          paintView = PAINT_VIEW_CONFIRM_DEL;
          renderCurrentScreen();
          return;
        }
        // Tap thumbnail/info or ED button -> load into PSRAM canvas for editing
        paintOpenDrawingForEdit((int16_t)idx);
        renderCurrentScreen();
        return;
      }
    }
    return;
  }

  // 3. Canvas Editor View
  // Top-left X -> free PSRAM buffers & return to main menu
  if (x <= 44 && y <= 34) {
    paintDrawing = false;
    paintLastX = -1;
    paintLastY = -1;
    paintFreePsramBuffers();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // Top-right IMG:N button -> open Flash Gallery
  if (x >= 190 && y <= 34) {
    paintDrawing = false;
    paintScanGallery();
    paintView = PAINT_VIEW_GALLERY;
    renderCurrentScreen();
    return;
  }
  // Bottom toolbar (y >= 200): COL, BG, SZ, BR, CLR, SAVE
  if (y >= 200) {
    paintDrawing = false;
    if (x < 41) {
      paintColorIdx = (paintColorIdx + 1U) % PAINT_COLOR_COUNT;
    } else if (x < 80) {
      paintBgIdx = (paintBgIdx + 1U) % PAINT_BG_COUNT;
    } else if (x < 119) {
      paintSizeIdx = (paintSizeIdx + 1U) % PAINT_SIZE_COUNT;
    } else if (x < 158) {
      paintBrushIdx = (paintBrushIdx + 1U) % PAINT_BRUSH_COUNT;
    } else if (x < 197) {
      paintClearCanvas();
    } else {
      savePaintToFlash();
      paintSaveBannerMs = millis();
    }
    renderCurrentScreen();
    return;
  }
  // Drawing canvas area (y = 28..199)
  if (y >= PAINT_CANVAS_Y && y < PAINT_CANVAS_Y + PAINT_CANVAS_H) {
    paintDrawing = true;
    paintLastX = x;
    paintLastY = y;
    paintSaveBannerMs = 0UL;
    paintDrawSegment(x, y, x, y);
    renderCurrentScreen();
    return;
  }
}

void handlePaintScreenDrag(int16_t tx, int16_t ty) {
  if (paintView != PAINT_VIEW_CANVAS) return;
  if (ty >= PAINT_CANVAS_Y && ty < PAINT_CANVAS_Y + PAINT_CANVAS_H) {
    if (paintLastX >= 0 && paintLastY >= 0) {
      paintDrawSegment(paintLastX, paintLastY, tx, ty);
    } else {
      paintDrawSegment(tx, ty, tx, ty);
    }
    paintLastX = tx;
    paintLastY = ty;
    renderCurrentScreen();
  }
}

#endif // APP_PAINT_H
