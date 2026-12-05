#ifndef APP_SUN_ACTIVITY_H
#define APP_SUN_ACTIVITY_H

// ============================================================================
// SUN ACTIVITY MODULE (SCREEN_SUN_ACTIVITY - NOAA SWPC)
// Extracted from VRXFILE-FW-TWatch-S3.ino:
//   - ESP32-S3 PSRAM streaming HTTPS loader (zero internal DRAM String alloc)
//   - Zero-copy C-string JSON parsers operating directly on PSRAM buffer
//   - NOAA R/S/G scales, Kp index & 3-day forecast, Solar Wind, IMF Bt/Bz,
//     30-day 10.7 cm solar radio flux, and Kyoto Dst geomagnetic index
//   - UI rendering (Current, 3-Day Forecast, Flux/Dst) and touch handler
// ============================================================================

#include <esp_heap_caps.h>

// Allocate buffer preferring external ESP32-S3 PSRAM so internal SRAM is never exhausted
static void* sunAllocPsram(size_t bytes) {
  if (bytes == 0) return nullptr;
  if (psramFound()) {
    void* p = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (p != nullptr) {
      sunUsedPsram = true;
      return p;
    }
  }
  sunUsedPsram = false;
  return heap_caps_malloc(bytes, MALLOC_CAP_8BIT);
}

// Release PSRAM payload buffer used during NOAA SWPC file download & parsing
void sunFreePsramBuffers() {
  if (sunPsramJsonBuf != nullptr) {
    heap_caps_free(sunPsramJsonBuf);
    sunPsramJsonBuf = nullptr;
    sunPsramJsonCap = 0;
  }
}

// Stream HTTPS response body directly into PSRAM buffer (supports keepTail sliding window)
static bool sunHttpsGetToPsram(const char* url, size_t maxBytes, bool keepTail, size_t* outLen, int* outCode) {
  if (outLen) *outLen = 0;
  if (outCode) *outCode = 0;
  if (!url || !settingWifiEnabled || WiFi.status() != WL_CONNECTED) return false;
  if (maxBytes < 512U) maxBytes = 512U;
  if (maxBytes > SUN_PSRAM_JSON_MAX) maxBytes = SUN_PSRAM_JSON_MAX;

  // Keep a single reusable PSRAM buffer sized to SUN_PSRAM_JSON_MAX (+1 NUL terminator)
  size_t allocBytes = keepTail ? SUN_PSRAM_JSON_MAX : maxBytes;
  if (sunPsramJsonBuf == nullptr || sunPsramJsonCap < (allocBytes + 1U)) {
    sunFreePsramBuffers();
    sunPsramJsonBuf = (char*)sunAllocPsram(allocBytes + 1U);
    if (sunPsramJsonBuf == nullptr) return false;
    sunPsramJsonCap = allocBytes + 1U;
  }
  sunPsramJsonBuf[0] = '\0';

  WiFiClientSecure client;
  client.setInsecure();
  client.setTimeout(10);

  HTTPClient http;
  http.setConnectTimeout(7000);
  http.setTimeout(10000);
  http.setReuse(false);
  http.useHTTP10(true);
  http.setUserAgent("TWatchS3-FW/2.0");

  if (!http.begin(client, url)) {
    client.stop();
    return false;
  }
  http.addHeader("Accept-Encoding", "identity");

  int code = http.GET();
  if (outCode) *outCode = code;
  if (code != HTTP_CODE_OK) {
    http.end();
    client.stop();
    return false;
  }

  WiFiClient* stream = http.getStreamPtr();
  if (!stream) {
    http.end();
    client.stop();
    return false;
  }

  size_t totalRead = 0;
  size_t bufLimit = sunPsramJsonCap - 1U;
  uint8_t chunk[512];
  uint32_t lastDataMs = millis();

  while (http.connected() || stream->available() > 0) {
    int avail = stream->available();
    if (avail > 0) {
      size_t toRead = (size_t)avail;
      if (toRead > sizeof(chunk)) toRead = sizeof(chunk);

      if (!keepTail) {
        size_t remain = (maxBytes > totalRead) ? (maxBytes - totalRead) : 0;
        if (remain == 0) break;
        if (toRead > remain) toRead = remain;
      }

      int got = stream->readBytes(chunk, toRead);
      if (got > 0) {
        size_t uGot = (size_t)got;
        if (keepTail && (totalRead + uGot > bufLimit)) {
          // Retain the newest tail bytes in PSRAM without internal heap allocation
          size_t keepBytes = (maxBytes < bufLimit) ? maxBytes : (bufLimit / 2U);
          if (keepBytes + uGot > bufLimit) {
            keepBytes = (bufLimit > uGot) ? (bufLimit - uGot) : 0;
          }
          if (keepBytes > 0 && totalRead > keepBytes) {
            memmove(sunPsramJsonBuf, sunPsramJsonBuf + (totalRead - keepBytes), keepBytes);
            totalRead = keepBytes;
          } else if (keepBytes == 0) {
            totalRead = 0;
          }
        }
        if (totalRead + uGot <= bufLimit) {
          memcpy(sunPsramJsonBuf + totalRead, chunk, uGot);
          totalRead += uGot;
        }
        lastDataMs = millis();
      }
    } else {
      if ((uint32_t)(millis() - lastDataMs) > 4000UL) break;
      delay(4);
    }
  }

  // If keepTail was requested and buffer exceeded maxBytes, trim front to latest maxBytes
  if (keepTail && totalRead > maxBytes) {
    size_t drop = totalRead - maxBytes;
    memmove(sunPsramJsonBuf, sunPsramJsonBuf + drop, maxBytes);
    totalRead = maxBytes;
  }

  sunPsramJsonBuf[totalRead] = '\0';
  sunPsramLastBytes = totalRead;

  http.end();
  client.stop();

  if (outLen) *outLen = totalRead;
  return (totalRead > 0);
}

// Find character within bounded slice [fromPos, limitPos) of PSRAM buffer
static int sunFindCharInPsram(const char* buf, size_t bufLen, char ch, int fromPos, int limitPos) {
  if (!buf) return -1;
  if (fromPos < 0) fromPos = 0;
  int endPos = (limitPos > 0 && (size_t)limitPos < bufLen) ? limitPos : (int)bufLen;
  for (int i = fromPos; i < endPos; i++) {
    if (buf[i] == ch) return i;
  }
  return -1;
}

// Find substring within bounded slice [fromPos, limitPos) of PSRAM buffer
static int sunFindTokenInPsram(const char* buf, size_t bufLen, const char* needle, int fromPos, int limitPos) {
  if (!buf || !needle) return -1;
  if (fromPos < 0) fromPos = 0;
  int endPos = (limitPos > 0 && (size_t)limitPos < bufLen) ? limitPos : (int)bufLen;
  if (fromPos >= endPos) return -1;
  size_t nLen = strlen(needle);
  if (nLen == 0 || (int)nLen > (endPos - fromPos)) return -1;

  for (int i = fromPos; i <= endPos - (int)nLen; i++) {
    if (buf[i] == needle[0] && memcmp(buf + i, needle, nLen) == 0) {
      return i;
    }
  }
  return -1;
}

// Zero-copy JSON string field extractor operating directly on PSRAM buffer
static bool sunJsonExtractString(const char* buf, size_t bufLen, const char* key,
                                 int fromPos, int limitPos, char* outBuf, size_t outSize, int* nextPos) {
  if (!buf || !key || !outBuf || outSize == 0) return false;
  char pat[40];
  snprintf(pat, sizeof(pat), "\"%s\"", key);
  int idx = sunFindTokenInPsram(buf, bufLen, pat, fromPos, limitPos);
  if (idx < 0) return false;

  int endPos = (limitPos > 0 && (size_t)limitPos < bufLen) ? limitPos : (int)bufLen;
  int p = idx + (int)strlen(pat);
  while (p < endPos && buf[p] != ':') p++;
  if (p >= endPos) return false;
  p++;

  while (p < endPos && (buf[p] == ' ' || buf[p] == '\t' || buf[p] == '\r' || buf[p] == '\n')) p++;
  if (p >= endPos || buf[p] != '"') return false;
  p++;

  size_t w = 0;
  while (p < endPos) {
    char c = buf[p++];
    if (c == '\\' && p < endPos) {
      c = buf[p++];
    } else if (c == '"') {
      break;
    }
    if (w + 1 < outSize) {
      outBuf[w++] = c;
    }
  }
  outBuf[w] = '\0';
  if (nextPos) *nextPos = p;
  return true;
}

// Zero-copy JSON numeric field extractor operating directly on PSRAM buffer
static bool sunJsonExtractFloat(const char* buf, size_t bufLen, const char* key,
                                int fromPos, int limitPos, float* outVal, int* nextPos) {
  if (!buf || !key) return false;
  char pat[40];
  snprintf(pat, sizeof(pat), "\"%s\"", key);
  int idx = sunFindTokenInPsram(buf, bufLen, pat, fromPos, limitPos);
  if (idx < 0) return false;

  int endPos = (limitPos > 0 && (size_t)limitPos < bufLen) ? limitPos : (int)bufLen;
  int p = idx + (int)strlen(pat);
  while (p < endPos && buf[p] != ':') p++;
  if (p >= endPos) return false;
  p++;

  while (p < endPos && (buf[p] == ' ' || buf[p] == '\t' || buf[p] == '\r' || buf[p] == '\n' || buf[p] == '"')) p++;
  if (p >= endPos || buf[p] == 'n') return false;

  char numBuf[24];
  size_t w = 0;
  while (p < endPos && w + 1 < sizeof(numBuf)) {
    char c = buf[p];
    if ((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.') {
      numBuf[w++] = c;
      p++;
    } else {
      break;
    }
  }
  numBuf[w] = '\0';
  if (w == 0) return false;
  if (outVal) *outVal = (float)atof(numBuf);
  if (nextPos) *nextPos = p;
  return true;
}

uint16_t getKpColor(float kp) {
  if (kp >= 7.0f) return COLOR_RED;
  if (kp >= 5.0f) return COLOR_WARN;
  if (kp >= 4.0f) return 0xFFE0;
  return COLOR_GREEN;
}

uint16_t getNoaaScaleColor(uint8_t scale) {
  if (scale >= 3) return COLOR_RED;
  if (scale == 2) return COLOR_WARN;
  if (scale == 1) return 0xFFE0;
  return COLOR_GREEN;
}

const char* getKpStormText(float kp) {
  if (kp >= 8.6f) return "G5 Extreme";
  if (kp >= 7.6f) return "G4 Severe";
  if (kp >= 6.6f) return "G3 Strong";
  if (kp >= 5.6f) return "G2 Moderate";
  if (kp >= 4.6f) return "G1 Minor";
  if (kp >= 3.6f) return "Unsettled";
  return "Quiet";
}

// Color for Kyoto Dst geomagnetic index (in nT, negative values = storm)
uint16_t getDstColor(int16_t dstNt) {
  if (dstNt <= -100) return COLOR_RED;
  if (dstNt <= -50)  return COLOR_WARN;
  if (dstNt <= -30)  return 0xFFE0;
  return COLOR_GREEN;
}

// Universal NOAA SWPC time-series parser operating directly on PSRAM C-string buffer
// Supports both 2D arrays ["2026-...", "val"] and object arrays {"time_tag":..., "key":val}
uint8_t parseNoaaTimeSeriesRows(const char* src, size_t srcLen, float* outVals, uint8_t maxVals, bool takeTail,
                                bool onlyPredicted, const char* key1, const char* key2, const char* key3,
                                char* lastStamp, size_t stampSize) {
  float ring[64];
  uint16_t total = 0;
  if (!src || srcLen < 6 || maxVals == 0) return 0;
  int len = (int)srcLen;

  // 1. Try parsing 2D array format: [ "2026-...", "val", ... ]
  int pos = 0;
  while (pos < len) {
    int lb = sunFindCharInPsram(src, srcLen, '[', pos, len);
    if (lb < 0) break;
    int p = lb + 1;
    while (p < len && (src[p] == ' ' || src[p] == '\t' || src[p] == '\r' || src[p] == '\n')) p++;
    if (p + 3 >= len || src[p] != '"' || src[p + 1] != '2' || src[p + 2] != '0') {
      pos = lb + 1;
      continue;
    }
    int rb = sunFindCharInPsram(src, srcLen, ']', p, len);
    if (rb < 0) break;

    if (onlyPredicted) {
      if (sunFindTokenInPsram(src, srcLen, "predicted", lb, rb) < 0 &&
          sunFindTokenInPsram(src, srcLen, "estimated", lb, rb) < 0) {
        pos = rb + 1;
        continue;
      }
    }

    int q1 = p + 1;
    int q2 = sunFindCharInPsram(src, srcLen, '"', q1, rb);
    if (q2 > q1 && q2 < rb) {
      int comma = sunFindCharInPsram(src, srcLen, ',', q2, rb);
      if (comma > 0 && comma < rb) {
        int vp = comma + 1;
        while (vp < rb && (src[vp] == ' ' || src[vp] == '\t' || src[vp] == '"')) vp++;
        char nbuf[16];
        size_t w = 0;
        while (vp < rb && w + 1 < sizeof(nbuf)) {
          char c = src[vp];
          if ((c >= '0' && c <= '9') || c == '.' || c == '-' || c == '+') {
            nbuf[w++] = c;
            vp++;
          } else {
            break;
          }
        }
        nbuf[w] = '\0';
        if (w > 0 && !(w == 1 && (nbuf[0] == '-' || nbuf[0] == '+' || nbuf[0] == '.'))) {
          float kv = (float)atof(nbuf);
          if (takeTail) {
            ring[total % 64] = kv;
            total++;
            if (lastStamp && stampSize > 10) {
              int slen = q2 - q1;
              if (slen >= (int)stampSize) slen = (int)stampSize - 1;
              memcpy(lastStamp, src + q1, (size_t)slen);
              lastStamp[slen] = '\0';
            }
          } else if (total < maxVals) {
            outVals[total++] = kv;
          }
        }
      }
    }
    pos = rb + 1;
  }

  // 2. If no 2D rows found, parse JSON object array format: {"time_tag":"2026-...", "Kp":3.33, ...}
  if (total == 0 && key1 != nullptr) {
    pos = 0;
    while (pos < len) {
      int ob = sunFindCharInPsram(src, srcLen, '{', pos, len);
      if (ob < 0) break;
      int cb = sunFindCharInPsram(src, srcLen, '}', ob, len);
      if (cb < 0) break;

      if (onlyPredicted) {
        if (sunFindTokenInPsram(src, srcLen, "predicted", ob, cb) < 0 &&
            sunFindTokenInPsram(src, srcLen, "estimated", ob, cb) < 0) {
          pos = cb + 1;
          continue;
        }
      }

      float kv = 0.0f;
      bool gotVal = sunJsonExtractFloat(src, srcLen, key1, ob, cb, &kv, nullptr);
      if (!gotVal && key2) gotVal = sunJsonExtractFloat(src, srcLen, key2, ob, cb, &kv, nullptr);
      if (!gotVal && key3) gotVal = sunJsonExtractFloat(src, srcLen, key3, ob, cb, &kv, nullptr);

      if (gotVal) {
        if (takeTail) {
          ring[total % 64] = kv;
          total++;
          if (lastStamp && stampSize > 10) {
            sunJsonExtractString(src, srcLen, "time_tag", ob, cb, lastStamp, stampSize, nullptr);
          }
        } else if (total < maxVals) {
          outVals[total++] = kv;
        }
      }
      pos = cb + 1;
    }
  }

  if (!takeTail) return (uint8_t)total;
  uint8_t count = (total < (uint16_t)maxVals) ? (uint8_t)total : maxVals;
  if (count > 64) count = 64;
  uint16_t startIdx = (total > count) ? (uint16_t)(total - count) : 0;
  for (uint8_t i = 0; i < count; i++) {
    outVals[i] = ring[(startIdx + i) % 64];
  }
  return count;
}

// Parse latest Kp value from NOAA JSON array in PSRAM (noaa-planetary-k-index.json)
uint8_t parseNoaaKpArrayRows(const char* src, size_t srcLen, float* outVals, uint8_t maxVals,
                             bool takeTail, bool onlyPredicted, char* lastStamp, size_t stampSize) {
  return parseNoaaTimeSeriesRows(src, srcLen, outVals, maxVals, takeTail, onlyPredicted,
                                 "Kp", "kp", "kp_index", lastStamp, stampSize);
}

// Find exact position of top-level object key "slotKey": { in noaa-scales.json (PSRAM zero-copy)
static int findNoaaScaleSlotPos(const char* body, size_t bodyLen, const char* slotKey) {
  if (!body || !slotKey) return -1;
  char pat[16];
  snprintf(pat, sizeof(pat), "\"%s\"", slotKey);
  int patLen = (int)strlen(pat);
  int len = (int)bodyLen;
  int searchPos = 0;
  while (searchPos < len) {
    int idx = sunFindTokenInPsram(body, bodyLen, pat, searchPos, len);
    if (idx < 0) return -1;
    int p = idx + patLen;
    while (p < len && (body[p] == ' ' || body[p] == '\t' || body[p] == '\r' || body[p] == '\n')) p++;
    if (p < len && body[p] == ':') {
      p++;
      while (p < len && (body[p] == ' ' || body[p] == '\t' || body[p] == '\r' || body[p] == '\n')) p++;
      if (p < len && body[p] == '{') {
        return idx;
      }
    }
    searchPos = idx + patLen;
  }
  return -1;
}

// Parse slot "0" / "1" / "2" / "3" in noaa-scales.json directly from PSRAM buffer
void parseNoaaScaleSlot(const char* body, size_t bodyLen, const char* slotKey, char* dateOut, size_t dateSize,
                        uint8_t* rScale, uint8_t* sScale, uint8_t* gScale,
                        uint8_t* rMinorProb, uint8_t* sProb, char* gTextOut, size_t gTextSize) {
  int sPos = findNoaaScaleSlotPos(body, bodyLen, slotKey);
  if (sPos < 0) return;

  // End of block is start of next slot or +720 bytes
  int endPos = sPos + 720;
  if (endPos > (int)bodyLen) endPos = (int)bodyLen;

  if (dateOut && dateSize > 0) {
    sunJsonExtractString(body, bodyLen, "DateStamp", sPos, endPos, dateOut, dateSize, nullptr);
  }
  float fv = 0.0f;
  int rPos   = sunFindTokenInPsram(body, bodyLen, "\"R\"", sPos, endPos);
  int sBlock = sunFindTokenInPsram(body, bodyLen, "\"S\"", sPos, endPos);
  int gPos   = sunFindTokenInPsram(body, bodyLen, "\"G\"", sPos, endPos);

  if (rPos > sPos && rPos < endPos) {
    int rEnd = (sBlock > rPos && sBlock < endPos) ? sBlock : endPos;
    if (rScale && sunJsonExtractFloat(body, bodyLen, "Scale", rPos, rEnd, &fv, nullptr)) *rScale = (uint8_t)constrain((int)fv, 0, 5);
    if (rMinorProb && sunJsonExtractFloat(body, bodyLen, "MinorProb", rPos, rEnd, &fv, nullptr)) *rMinorProb = (uint8_t)constrain((int)fv, 0, 100);
  }
  if (sBlock > sPos && sBlock < endPos) {
    int sEnd = (gPos > sBlock && gPos < endPos) ? gPos : endPos;
    if (sScale && sunJsonExtractFloat(body, bodyLen, "Scale", sBlock, sEnd, &fv, nullptr)) *sScale = (uint8_t)constrain((int)fv, 0, 5);
    if (sProb && sunJsonExtractFloat(body, bodyLen, "Prob", sBlock, sEnd, &fv, nullptr)) *sProb = (uint8_t)constrain((int)fv, 0, 100);
  }
  if (gPos > sPos && gPos < endPos) {
    if (gScale && sunJsonExtractFloat(body, bodyLen, "Scale", gPos, endPos, &fv, nullptr)) *gScale = (uint8_t)constrain((int)fv, 0, 5);
    if (gTextOut && gTextSize > 0) sunJsonExtractString(body, bodyLen, "Text", gPos, endPos, gTextOut, gTextSize, nullptr);
  }
}

void requestSunActivityFetch() {
  stopTouchVibrationNow();
  if (!settingWifiEnabled || WiFi.status() != WL_CONNECTED) {
    sunData.valid = false;
    snprintf(sunData.errorMsg, sizeof(sunData.errorMsg),
             settingWifiEnabled ? "Wi-Fi not connected" : "Wi-Fi disabled");
    sunView = SUN_VIEW_ERROR;
    sunFetchPending = false;
    return;
  }
  sunView = SUN_VIEW_LOADING;
  sunFetchPending = true;
}

void fetchSunActivityNow() {
  stopTouchVibrationNow();
  sunFetchPending = false;
  if (currentScreen != SCREEN_SUN_ACTIVITY) return;

  if (!settingWifiEnabled || WiFi.status() != WL_CONNECTED) {
    sunData.valid = false;
    snprintf(sunData.errorMsg, sizeof(sunData.errorMsg),
             settingWifiEnabled ? "Wi-Fi not connected" : "Wi-Fi disabled");
    sunView = SUN_VIEW_ERROR;
    sunFreePsramBuffers();
    renderCurrentScreen();
    return;
  }

  size_t payloadLen = 0;
  int httpCode = 0;
  bool anyOk = false;
  float fv = 0.0f;

  // 1. Current and forecast NOAA R/S/G scales (noaa-scales.json -> PSRAM)
  if (sunHttpsGetToPsram("https://services.swpc.noaa.gov/products/noaa-scales.json", 16384U, false, &payloadLen, &httpCode)) {
    anyOk = true;
    char dummyDate[14];
    parseNoaaScaleSlot(sunPsramJsonBuf, payloadLen, "0", dummyDate, sizeof(dummyDate),
                       &sunData.rScale, &sunData.sScale, &sunData.gScale,
                       nullptr, nullptr, sunData.gText, sizeof(sunData.gText));
    const char* fKeys[SUN_FORECAST_DAYS] = {"1", "2", "3"};
    for (uint8_t d = 0; d < SUN_FORECAST_DAYS; d++) {
      sunData.days[d].gScale = 0;
      sunData.days[d].rMinorProb = 0;
      sunData.days[d].sProb = 0;
      sunData.days[d].maxKp = 2.0f;
      parseNoaaScaleSlot(sunPsramJsonBuf, payloadLen, fKeys[d], sunData.days[d].date, sizeof(sunData.days[d].date),
                         nullptr, nullptr, &sunData.days[d].gScale,
                         &sunData.days[d].rMinorProb, &sunData.days[d].sProb, nullptr, 0);
    }
  }

  // 2. Observed planetary Kp index (last 8 three-hour intervals -> PSRAM)
  float obsKp[8];
  uint8_t obsCnt = 0;
  if (sunHttpsGetToPsram("https://services.swpc.noaa.gov/products/noaa-planetary-k-index.json", 32768U, true, &payloadLen, &httpCode)) {
    anyOk = true;
    obsCnt = parseNoaaKpArrayRows(sunPsramJsonBuf, payloadLen, obsKp, 8, true, false, sunData.stamp, sizeof(sunData.stamp));
    if (obsCnt > 0) {
      sunData.kpCurrent = obsKp[obsCnt - 1];
    }
  }

  // 3. 3-day Kp forecast (keepTail=true in PSRAM to avoid truncating forecast rows at file end)
  float fcstKp[8];
  uint8_t fcstCnt = 0;
  if (sunHttpsGetToPsram("https://services.swpc.noaa.gov/products/noaa-planetary-k-index-forecast.json", 32768U, true, &payloadLen, &httpCode)) {
    anyOk = true;
    fcstCnt = parseNoaaKpArrayRows(sunPsramJsonBuf, payloadLen, fcstKp, 8, false, true, nullptr, 0);
  }

  sunData.kpObsCount = obsCnt;
  sunData.kpBarCount = 0;
  for (uint8_t i = 0; i < obsCnt && sunData.kpBarCount < SUN_KP_BARS_MAX; i++) {
    sunData.kpBars[sunData.kpBarCount++] = obsKp[i];
  }
  for (uint8_t i = 0; i < fcstCnt && sunData.kpBarCount < SUN_KP_BARS_MAX; i++) {
    sunData.kpBars[sunData.kpBarCount++] = fcstKp[i];
  }
  // Compute estimated peak Kp for 3 forecast days
  for (uint8_t d = 0; d < SUN_FORECAST_DAYS; d++) {
    float gBase = (sunData.days[d].gScale > 0) ? (4.0f + (float)sunData.days[d].gScale) : 2.7f;
    float pMax = gBase;
    uint8_t startBar = (uint8_t)(d * 3);
    for (uint8_t k = 0; k < 3 && (startBar + k) < fcstCnt; k++) {
      if (fcstKp[startBar + k] > pMax) pMax = fcstKp[startBar + k];
    }
    sunData.days[d].maxKp = pMax;
  }

  // 4. Solar wind speed (km/s -> PSRAM)
  if (sunHttpsGetToPsram("https://services.swpc.noaa.gov/products/summary/solar-wind-speed.json", 2048U, false, &payloadLen, &httpCode)) {
    anyOk = true;
    if (sunJsonExtractFloat(sunPsramJsonBuf, payloadLen, "WindSpeed", 0, (int)payloadLen, &fv, nullptr)) {
      sunData.windSpeedKms = fv;
    }
  }

  // 5. Interplanetary magnetic field Bt / Bz (nT -> PSRAM)
  if (sunHttpsGetToPsram("https://services.swpc.noaa.gov/products/summary/solar-wind-mag-field.json", 2048U, false, &payloadLen, &httpCode)) {
    anyOk = true;
    if (sunJsonExtractFloat(sunPsramJsonBuf, payloadLen, "Bt", 0, (int)payloadLen, &fv, nullptr)) sunData.imfBt = fv;
    if (sunJsonExtractFloat(sunPsramJsonBuf, payloadLen, "Bz", 0, (int)payloadLen, &fv, nullptr)) sunData.imfBz = fv;
  }

  // 6. F10.7 solar radio flux (sfu -> PSRAM)
  if (sunHttpsGetToPsram("https://services.swpc.noaa.gov/products/summary/10cm-flux.json", 2048U, false, &payloadLen, &httpCode)) {
    anyOk = true;
    if (sunJsonExtractFloat(sunPsramJsonBuf, payloadLen, "Flux", 0, (int)payloadLen, &fv, nullptr)) sunData.f107Flux = fv;
  }

  // 7. 30-day 10.7 cm solar radio flux series (10cm-flux-30-day.json -> PSRAM)
  if (sunHttpsGetToPsram("https://services.swpc.noaa.gov/products/10cm-flux-30-day.json", 32768U, true, &payloadLen, &httpCode)) {
    anyOk = true;
    uint8_t fCnt = parseNoaaTimeSeriesRows(sunPsramJsonBuf, payloadLen, sunData.flux30d, SUN_FLUX30_MAX, true, false,
                                           "flux", "Flux", "f107", nullptr, 0);
    sunData.flux30dCount = fCnt;
    if (fCnt > 0) {
      float fMin = sunData.flux30d[0];
      float fMax = sunData.flux30d[0];
      float fSum = 0.0f;
      for (uint8_t i = 0; i < fCnt; i++) {
        float v = sunData.flux30d[i];
        if (v < fMin) fMin = v;
        if (v > fMax) fMax = v;
        fSum += v;
      }
      sunData.flux30dMin = fMin;
      sunData.flux30dMax = fMax;
      sunData.flux30dAvg = fSum / (float)fCnt;
      sunData.flux30dLatest = sunData.flux30d[fCnt - 1];
      if (sunData.f107Flux <= 0.0f) {
        sunData.f107Flux = sunData.flux30dLatest;
      }
    }
  }

  // 8. Kyoto Dst geomagnetic index (kyoto-dst.json, signed nT values -> PSRAM)
  if (sunHttpsGetToPsram("https://services.swpc.noaa.gov/products/kyoto-dst.json", 32768U, true, &payloadLen, &httpCode)) {
    anyOk = true;
    float dstTmp[SUN_DST_BARS_MAX];
    uint8_t dCnt = parseNoaaTimeSeriesRows(sunPsramJsonBuf, payloadLen, dstTmp, SUN_DST_BARS_MAX, true, false,
                                           "dst", "Dst", "dst_index", sunData.dstStamp, sizeof(sunData.dstStamp));
    sunData.dstCount = dCnt;
    if (dCnt > 0) {
      int16_t dMin = (int16_t)lroundf(dstTmp[0]);
      for (uint8_t i = 0; i < dCnt; i++) {
        int16_t dv = (int16_t)lroundf(dstTmp[i]);
        sunData.dstBars[i] = dv;
        if (dv < dMin) dMin = dv;
      }
      sunData.dstCurrent = sunData.dstBars[dCnt - 1];
      sunData.dstMin24h  = dMin;
    }
  }

  // Release PSRAM working buffer immediately after parsing into compact sunData struct
  sunFreePsramBuffers();

  if (!anyOk) {
    sunData.valid = false;
    snprintf(sunData.errorMsg, sizeof(sunData.errorMsg), "NOAA SWPC HTTP %d", httpCode);
    sunView = SUN_VIEW_ERROR;
    renderCurrentScreen();
    return;
  }

  sunData.valid = true;
  sunData.errorMsg[0] = '\0';
  sunView = SUN_VIEW_CURRENT;
  renderCurrentScreen();
}

// Draw Sun activity screen (current data, 3-day forecast, 10cm-flux-30-day, and kyoto-dst)
void drawSunActivityScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  if (sunView == SUN_VIEW_LOADING) {
    drawTopRightModeBadge("3d", COLOR_SUBTEXT);
    canvas.fillRoundRect(14, 62, 212, 118, 10, COLOR_HEX_FILL);
    canvas.drawRoundRect(14, 62, 212, 118, 10, COLOR_WARN);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_WARN, COLOR_HEX_FILL);
    canvas.drawString("Loading NOAA...", 120, 100);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
    canvas.drawString("services.swpc.noaa.gov", 120, 128);
    canvas.drawString("Kp, R/S/G, Wind, IMF (PSRAM)", 120, 146);
    canvas.drawString("10cm-flux-30d & Kyoto Dst", 120, 162);
    return;
  }

  if (sunView == SUN_VIEW_ERROR) {
    drawTopRightModeBadge("3d", COLOR_SUBTEXT);
    canvas.fillRoundRect(14, 58, 212, 132, 10, COLOR_HEX_FILL);
    canvas.drawRoundRect(14, 58, 212, 132, 10, COLOR_RED);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_RED, COLOR_HEX_FILL);
    canvas.drawString("Sun activity", 120, 86);
    canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
    canvas.drawString(sunData.errorMsg[0] ? sunData.errorMsg : "NOAA SWPC error", 120, 118);
    canvas.fillRoundRect(74, 148, 92, 28, 6, COLOR_HEX_ACTIVE);
    canvas.drawRoundRect(74, 148, 92, 28, 6, COLOR_ACCENT);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_ACTIVE);
    canvas.drawString("RETRY", 120, 162);
    return;
  }

  if (sunView == SUN_VIEW_FORECAST) {
    drawTopRightModeBadge("Dst", COLOR_WARN);

    // Top 3-hour Kp bar chart (observed + forecast)
    canvas.fillRoundRect(6, 32, 228, 96, 8, COLOR_HEX_FILL);
    canvas.drawRoundRect(6, 32, 228, 96, 8, COLOR_HEX_BORDER);
    canvas.setTextDatum(middle_left);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
    canvas.drawString("Kp Timeline (Obs | Fcst)", 12, 42);
    canvas.setTextDatum(middle_right);
    canvas.setTextColor(COLOR_WARN, COLOR_HEX_FILL);
    canvas.drawString("Storm>=5", 228, 42);

    // Geomagnetic storm threshold line Kp = 5
    int16_t plotY0 = 120;
    int16_t plotH  = 66;
    int16_t stormY = plotY0 - (int16_t)((5.0f / 9.0f) * plotH);
    for (int16_t dx = 14; dx < 226; dx += 6) {
      canvas.drawFastHLine(dx, stormY, 3, COLOR_WARN);
    }

    uint8_t cnt = sunData.kpBarCount;
    for (uint8_t i = 0; i < cnt && i < SUN_KP_BARS_MAX; i++) {
      float kv = constrain(sunData.kpBars[i], 0.0f, 9.0f);
      int16_t bh = (int16_t)((kv / 9.0f) * plotH);
      if (bh < 3) bh = 3;
      int16_t bx = 14 + i * 13;
      uint16_t bc = getKpColor(kv);
      canvas.fillRect(bx, plotY0 - bh, 10, bh, bc);
      if (i >= sunData.kpObsCount) {
        canvas.drawRect(bx, plotY0 - bh, 10, bh, COLOR_TEXT);
      }
    }
    if (sunData.kpObsCount > 0 && sunData.kpObsCount < cnt) {
      int16_t divX = 12 + sunData.kpObsCount * 13;
      canvas.drawFastVLine(divX, 52, 70, COLOR_ACCENT);
    }

    // Bottom 3-day NOAA forecast table (G/R/S)
    canvas.setTextDatum(middle_left);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString("3-Day NOAA Storm Forecast", 8, 138);

    for (uint8_t d = 0; d < SUN_FORECAST_DAYS; d++) {
      int16_t y = 147 + d * 30;
      uint16_t gCol = getNoaaScaleColor(sunData.days[d].gScale);
      canvas.fillRoundRect(6, y, 228, 27, 6, COLOR_HEX_FILL);
      canvas.drawRoundRect(6, y, 228, 27, 6, gCol);

      char dtStr[12];
      formatShortDateWithDow(sunData.days[d].date, dtStr, sizeof(dtStr));
      canvas.setTextDatum(middle_left);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
      canvas.drawString(dtStr, 12, y + 13);

      char gBadge[10];
      snprintf(gBadge, sizeof(gBadge), "G%u", sunData.days[d].gScale);
      canvas.fillRoundRect(74, y + 5, 28, 17, 4, gCol);
      canvas.setTextDatum(middle_center);
      canvas.setTextColor(COLOR_BG, gCol);
      canvas.drawString(gBadge, 88, y + 13);

      char kpMaxBuf[14];
      snprintf(kpMaxBuf, sizeof(kpMaxBuf), "Kp %.1f", sunData.days[d].maxKp);
      canvas.setTextDatum(middle_left);
      canvas.setTextColor(getKpColor(sunData.days[d].maxKp), COLOR_HEX_FILL);
      canvas.drawString(kpMaxBuf, 108, y + 13);

      char probBuf[20];
      snprintf(probBuf, sizeof(probBuf), "R:%u%% S:%u%%", sunData.days[d].rMinorProb, sunData.days[d].sProb);
      canvas.setTextDatum(middle_right);
      canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
      canvas.drawString(probBuf, 228, y + 13);
    }
    return;
  }

  if (sunView == SUN_VIEW_FLUX_DST) {
    // Page 3: 30-day F10.7 flux chart (10cm-flux-30-day.json) and Kyoto Dst index (kyoto-dst.json)
    drawTopRightModeBadge("Now", COLOR_GREEN);

    // Top card: 10.7cm Solar Radio Flux (30 days)
    canvas.fillRoundRect(6, 32, 228, 98, 8, COLOR_HEX_FILL);
    canvas.drawRoundRect(6, 32, 228, 98, 8, COLOR_ACCENT);
    canvas.setTextDatum(middle_left);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
    canvas.drawString("10cm Flux (30d)", 12, 42);

    char fHdr[24];
    snprintf(fHdr, sizeof(fHdr), "%.0f sfu (avg %.0f)", sunData.flux30dLatest, sunData.flux30dAvg);
    canvas.setTextDatum(middle_right);
    canvas.setTextColor(COLOR_WARN, COLOR_HEX_FILL);
    canvas.drawString(fHdr, 228, 42);

    if (sunData.flux30dCount > 0) {
      float lo = sunData.flux30dMin - 10.0f;
      if (lo < 50.0f) lo = 50.0f;
      float hi = sunData.flux30dMax + 10.0f;
      if (hi <= lo + 10.0f) hi = lo + 20.0f;
      int16_t plotBottom = 114;
      int16_t plotH = 56;
      uint8_t n = sunData.flux30dCount;
      for (uint8_t i = 0; i < n && i < SUN_FLUX30_MAX; i++) {
        float norm = (sunData.flux30d[i] - lo) / (hi - lo);
        norm = constrain(norm, 0.05f, 1.0f);
        int16_t bh = (int16_t)(norm * plotH);
        if (bh < 3) bh = 3;
        int16_t bx = (int16_t)(14 + (int32_t)i * 212 / (n > 1 ? n : 1));
        int16_t bw = (int16_t)(212 / (n > 1 ? n : 1) - 1);
        if (bw < 3) bw = 3;
        uint16_t fc = (sunData.flux30d[i] >= 180.0f) ? COLOR_WARN : COLOR_ACCENT;
        canvas.fillRect(bx, plotBottom - bh, bw, bh, fc);
      }
      char fRange[28];
      snprintf(fRange, sizeof(fRange), "Min:%.0f  Max:%.0f  %ud", sunData.flux30dMin, sunData.flux30dMax, (unsigned)n);
      canvas.setTextDatum(middle_left);
      canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
      canvas.drawString(fRange, 12, 123);
    } else {
      canvas.setTextDatum(middle_center);
      canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
      canvas.drawString("No 10cm-flux-30-day data", 120, 84);
    }

    // Bottom card: Kyoto Dst Index (24h, signed nT)
    uint16_t dstCol = getDstColor(sunData.dstCurrent);
    canvas.fillRoundRect(6, 136, 228, 98, 8, COLOR_HEX_FILL);
    canvas.drawRoundRect(6, 136, 228, 98, 8, dstCol);
    canvas.setTextDatum(middle_left);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(dstCol, COLOR_HEX_FILL);
    canvas.drawString("Kyoto Dst (nT)", 12, 146);

    char dHdr[24];
    snprintf(dHdr, sizeof(dHdr), "Now:%+d  Min:%+d", (int)sunData.dstCurrent, (int)sunData.dstMin24h);
    canvas.setTextDatum(middle_right);
    canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
    canvas.drawString(dHdr, 228, 146);

    if (sunData.dstCount > 0) {
      int16_t zeroY = 170; // 0 nT baseline near top (Dst is usually negative)
      canvas.drawFastHLine(12, zeroY, 216, COLOR_SUBTEXT);
      int16_t stormY = 192; // -50 nT moderate storm threshold
      for (int16_t dx = 12; dx < 226; dx += 6) {
        canvas.drawFastHLine(dx, stormY, 3, COLOR_WARN);
      }

      int16_t maxNeg = (sunData.dstMin24h < -100) ? (int16_t)(-sunData.dstMin24h) : 100;
      uint8_t dn = sunData.dstCount;
      for (uint8_t i = 0; i < dn && i < SUN_DST_BARS_MAX; i++) {
        int16_t dv = sunData.dstBars[i];
        int16_t bx = (int16_t)(14 + (int32_t)i * 212 / (dn > 1 ? dn : 1));
        int16_t bw = (int16_t)(212 / (dn > 1 ? dn : 1) - 1);
        if (bw < 4) bw = 4;
        uint16_t dc = getDstColor(dv);
        if (dv < 0) {
          int16_t bh = (int16_t)(((int32_t)(-dv) * 44L) / maxNeg);
          if (bh < 3) bh = 3;
          if (bh > 46) bh = 46;
          canvas.fillRect(bx, zeroY + 1, bw, bh, dc);
        } else if (dv > 0) {
          int16_t bh = (int16_t)(((int32_t)dv * 14L) / 40L);
          if (bh < 2) bh = 2;
          if (bh > 14) bh = 14;
          canvas.fillRect(bx, zeroY - bh, bw, bh, COLOR_ACCENT);
        } else {
          canvas.fillRect(bx, zeroY - 1, bw, 2, COLOR_GREEN);
        }
      }
      canvas.setTextDatum(middle_left);
      canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
      char dstSt[28];
      snprintf(dstSt, sizeof(dstSt), "0nT / -50nT  %.12s", sunData.dstStamp);
      canvas.drawString(dstSt, 12, 226);
    } else {
      canvas.setTextDatum(middle_center);
      canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
      canvas.drawString("No kyoto-dst.json data", 120, 188);
    }
    return;
  }

  // SUN_VIEW_CURRENT: current geomagnetic and solar conditions
  drawTopRightModeBadge("3d", COLOR_ACCENT);

  // Kp index and geomagnetic storm status card
  uint16_t kpCol = getKpColor(sunData.kpCurrent);
  canvas.fillRoundRect(6, 32, 228, 63, 8, COLOR_HEX_FILL);
  canvas.drawRoundRect(6, 32, 228, 63, 8, kpCol);

  char kpStr[12];
  snprintf(kpStr, sizeof(kpStr), "Kp %.1f", sunData.kpCurrent);
  canvas.setTextDatum(middle_left);
  canvas.setFont(&fonts::Font4);
  canvas.setTextColor(kpCol, COLOR_HEX_FILL);
  canvas.drawString(kpStr, 14, 52);

  canvas.setTextDatum(middle_right);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(kpCol, COLOR_HEX_FILL);
  canvas.drawString(getKpStormText(sunData.kpCurrent), 226, 52);

  // 9-segment Kp bar scale (1..9)
  for (uint8_t seg = 1; seg <= 9; seg++) {
    int16_t sx = 14 + (seg - 1) * 24;
    bool filled = (sunData.kpCurrent >= (float)seg - 0.35f);
    uint16_t sc = getKpColor((float)seg);
    canvas.fillRoundRect(sx, 74, 20, 12, 3, filled ? sc : COLOR_BG);
    canvas.drawRoundRect(sx, 74, 20, 12, 3, filled ? sc : COLOR_HEX_BORDER);
  }

  // NOAA scales strip: R (Radio), S (Solar Radiation), G (Geomagnetic Storms)
  const char* scaleTitles[3] = {"Radio", "Rad", "Geomag"};
  const char scalePrefix[3]  = {'R', 'S', 'G'};
  const uint8_t scaleVals[3] = {sunData.rScale, sunData.sScale, sunData.gScale};
  for (uint8_t k = 0; k < 3; k++) {
    int16_t bx = 6 + k * 78;
    uint16_t sc = getNoaaScaleColor(scaleVals[k]);
    canvas.fillRoundRect(bx, 100, 72, 42, 7, COLOR_HEX_FILL);
    canvas.drawRoundRect(bx, 100, 72, 42, 7, sc);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
    canvas.drawString(scaleTitles[k], bx + 36, 111);
    char sv[6];
    snprintf(sv, sizeof(sv), "%c%u", scalePrefix[k], scaleVals[k]);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(sc, COLOR_HEX_FILL);
    canvas.drawString(sv, bx + 36, 129);
  }

  // Solar wind, IMF Bt/Bz, F10.7 flux, and Kyoto Dst card
  canvas.fillRoundRect(6, 147, 228, 56, 8, COLOR_HEX_FILL);
  canvas.drawRoundRect(6, 147, 228, 56, 8, COLOR_HEX_BORDER);

  char wLine[34], bLine[34], fLine[34];
  snprintf(wLine, sizeof(wLine), "Solar Wind: %.0f km/s", sunData.windSpeedKms);
  snprintf(bLine, sizeof(bLine), "IMF Bt: %.1f nT   Bz: %+.1f nT", sunData.imfBt, sunData.imfBz);
  snprintf(fLine, sizeof(fLine), "F10.7: %.0f sfu   Dst: %+d nT", sunData.f107Flux, (int)sunData.dstCurrent);
  canvas.setTextDatum(middle_left);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(sunData.windSpeedKms >= 550.0f ? COLOR_WARN : COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString(wLine, 14, 160);
  canvas.setTextColor(sunData.imfBz <= -5.0f ? COLOR_RED : COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString(bLine, 14, 176);
  canvas.setTextColor(getDstColor(sunData.dstCurrent), COLOR_HEX_FILL);
  canvas.drawString(fLine, 14, 192);

  // Bottom bar: NOAA SWPC label and refresh button
  canvas.setTextDatum(middle_left);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  char stBuf[24];
  snprintf(stBuf, sizeof(stBuf), "NOAA %.16s", sunData.stamp);
  canvas.drawString(stBuf, 8, 221);

  canvas.fillRoundRect(160, 208, 74, 26, 6, COLOR_HEX_ACTIVE);
  canvas.drawRoundRect(160, 208, 74, 26, 6, COLOR_ACCENT);
  canvas.setTextDatum(middle_center);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_ACTIVE);
  canvas.drawString("REFRESH", 197, 221);
}

// Handle touch events on SCREEN_SUN_ACTIVITY
void handleSunActivityScreenTap(int16_t x, int16_t y) {
  // Top-left X -> release PSRAM working buffer and return to main menu
  if (x <= 44 && y <= 34) {
    sunFetchPending = false;
    sunFreePsramBuffers();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }

  // Top-right button -> cycle screens: Now -> 3d -> Flux/Dst -> Now
  if (x >= 196 && y <= 34 && sunData.valid) {
    if (sunView == SUN_VIEW_CURRENT) sunView = SUN_VIEW_FORECAST;
    else if (sunView == SUN_VIEW_FORECAST) sunView = SUN_VIEW_FLUX_DST;
    else sunView = SUN_VIEW_CURRENT;
    renderCurrentScreen();
    return;
  }

  // Retry request on error screen
  if (sunView == SUN_VIEW_ERROR && y >= 58 && y <= 192) {
    requestSunActivityFetch();
    renderCurrentScreen();
    return;
  }

  // REFRESH button at bottom of current solar activity screen
  if (sunView == SUN_VIEW_CURRENT && x >= 156 && x <= 236 && y >= 204 && y <= 238) {
    requestSunActivityFetch();
    renderCurrentScreen();
    return;
  }
}

#endif // APP_SUN_ACTIVITY_H
