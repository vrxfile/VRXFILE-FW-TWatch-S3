#ifndef APP_NASA_EPIC_H
#define APP_NASA_EPIC_H

// ============================================================================
// NASA DSCOVR EPIC SATELLITE PHOTO MODULE (SCREEN_NASA_EPIC)
// Fetches live Earth full-disk imagery from NASA DSCOVR EPIC API
// (https://epic.gsfc.nasa.gov/about/api) for layers: natural, aerosol, cloud.
// Supports Auto geolocation (Wi-Fi IP -> GPS fallback) or Manual capital choice
// (matching Weather), uses ESP32-S3 PSRAM for JSON, downloaded image file, and
// 240x240 decoded sprite buffer, and separates full-screen photo view from
// city/layer settings via the top-right switcher button.
// ============================================================================

#include <esp_heap_caps.h>

#define NASA_EPIC_API_BASE          "https://epic.gsfc.nasa.gov/api"
#define NASA_EPIC_ARCHIVE_BASE      "https://epic.gsfc.nasa.gov/archive"
#define NASA_EPIC_JSON_MAX_BYTES    98304U   // 96 KB JSON metadata buffer in PSRAM
#define NASA_EPIC_IMG_MAX_BYTES     1048576U // 1 MB satellite image buffer in PSRAM
#define NASA_EPIC_CITIES_VISIBLE    5

enum NasaEpicLayer : uint8_t {
  NASA_EPIC_LAYER_NATURAL = 0,
  NASA_EPIC_LAYER_AEROSOL = 1,
  NASA_EPIC_LAYER_CLOUD   = 2
};
#define NASA_EPIC_LAYER_COUNT 3

const char* const NASA_EPIC_LAYER_SLUGS[NASA_EPIC_LAYER_COUNT] = {
  "natural", "aerosol", "cloud"
};

const char* const NASA_EPIC_LAYER_LABELS[NASA_EPIC_LAYER_COUNT] = {
  "Natural", "Aerosol", "Cloud"
};

enum NasaEpicView : uint8_t {
  NASA_EPIC_VIEW_PHOTO   = 0,
  NASA_EPIC_VIEW_CONFIG  = 1,
  NASA_EPIC_VIEW_CITIES  = 2
};

struct EpicCapitalCoord {
  float lat;
  float lon;
};

// Coordinates for all 53 sovereign capitals (1:1 order with WORLD_CAPITALS)
const EpicCapitalCoord EPIC_CAPITAL_COORDS[WORLD_CAPITALS_COUNT] = {
  { 55.7558f,   37.6173f}, // Moscow
  { 24.4539f,   54.3773f}, // Abu Dhabi
  { 52.3676f,    4.9041f}, // Amsterdam
  { 39.9334f,   32.8597f}, // Ankara
  { 51.1694f,   71.4491f}, // Astana
  { 37.9838f,   23.7275f}, // Athens
  { 40.4093f,   49.8671f}, // Baku
  { 13.7563f,  100.5018f}, // Bangkok
  { 39.9042f,  116.4074f}, // Beijing
  { 44.7866f,   20.4489f}, // Belgrade
  { 52.5200f,   13.4050f}, // Berlin
  { 46.9480f,    7.4474f}, // Bern
  {  4.7110f,  -74.0721f}, // Bogota
  {-15.8267f,  -47.9218f}, // Brasilia
  { 50.8503f,    4.3517f}, // Brussels
  { 44.4268f,   26.1025f}, // Bucharest
  { 47.4979f,   19.0402f}, // Budapest
  {-34.6037f,  -58.3816f}, // Buenos Aires
  { 30.0444f,   31.2357f}, // Cairo
  {-35.2809f,  149.1300f}, // Canberra
  { 55.6761f,   12.5683f}, // Copenhagen
  { 53.3498f,   -6.2603f}, // Dublin
  { 21.0278f,  105.8342f}, // Hanoi
  { 60.1699f,   24.9384f}, // Helsinki
  { -6.2088f,  106.8456f}, // Jakarta
  {  3.1390f,  101.6869f}, // Kuala Lumpur
  { 50.4501f,   30.5234f}, // Kyiv
  {-12.0464f,  -77.0428f}, // Lima
  { 38.7223f,   -9.1393f}, // Lisbon
  { 51.5072f,   -0.1276f}, // London
  { 40.4168f,   -3.7038f}, // Madrid
  { 19.4326f,  -99.1332f}, // Mexico City
  { 53.9006f,   27.5590f}, // Minsk
  { -1.2921f,   36.8219f}, // Nairobi
  { 28.6139f,   77.2090f}, // New Delhi
  { 59.9139f,   10.7522f}, // Oslo
  { 45.4215f,  -75.6972f}, // Ottawa
  { 48.8566f,    2.3522f}, // Paris
  { 50.0755f,   14.4378f}, // Prague
  { 64.1466f,  -21.9426f}, // Reykjavik
  { 24.7136f,   46.6753f}, // Riyadh
  { 41.9028f,   12.4964f}, // Rome
  { 37.5665f,  126.9780f}, // Seoul
  {  1.3521f,  103.8198f}, // Singapore
  { 59.3293f,   18.0686f}, // Stockholm
  { 41.2995f,   69.2401f}, // Tashkent
  { 41.7151f,   44.8271f}, // Tbilisi
  { 35.6762f,  139.6503f}, // Tokyo
  { 48.2082f,   16.3738f}, // Vienna
  { 52.2297f,   21.0122f}, // Warsaw
  { 38.9072f,  -77.0369f}, // Washington
  {-41.2865f,  174.7762f}, // Wellington
  { 40.1872f,   44.5152f}  // Yerevan
};

// Persistent NASA EPIC preferences (stored in NVS "watch_cfg")
bool          nasaEpicAutoLocate = true;
uint8_t       nasaEpicCityIdx    = 0;
NasaEpicLayer nasaEpicLayer      = NASA_EPIC_LAYER_NATURAL;

// Runtime NASA EPIC state & PSRAM buffers
NasaEpicView  nasaEpicView         = NASA_EPIC_VIEW_PHOTO;
int16_t       nasaEpicCityScroll   = 0;
bool          nasaEpicFetchPending = false;
bool          nasaEpicLoading      = false;
bool          nasaEpicHasPhoto     = false;
bool          nasaEpicConfigDirty  = false;
char          nasaEpicErrorMsg[40] = "";
char          nasaEpicImageId[44]  = "";
char          nasaEpicDateStr[24]  = "";
char          nasaEpicLocName[28]  = "Moscow";
char          nasaEpicLocSource[12]= "Auto";
float         nasaEpicTargetLat    = 55.7558f;
float         nasaEpicTargetLon    = 37.6173f;
float         nasaEpicCentroidLat  = 0.0f;
float         nasaEpicCentroidLon  = 0.0f;
size_t        nasaEpicImgBytes     = 0;
size_t        nasaEpicJsonBytes    = 0;

// PSRAM-backed decoded 240x240 photo sprite and raw file buffer
LGFX_Sprite   nasaEpicSprite(&tft);
bool          nasaEpicSpriteReady  = false;
uint8_t*      nasaEpicPsramImgBuf  = nullptr;

// Allocate buffer preferring external ESP32-S3 PSRAM so internal DRAM is never exhausted
void* nasaEpicAllocPsram(size_t bytes) {
  if (bytes == 0) return nullptr;
  if (psramFound()) {
    void* p = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (p != nullptr) return p;
  }
  return heap_caps_malloc(bytes, MALLOC_CAP_8BIT);
}

void* nasaEpicReallocPsram(void* ptr, size_t bytes) {
  if (psramFound()) {
    void* p = heap_caps_realloc(ptr, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (p != nullptr) return p;
  }
  return heap_caps_realloc(ptr, bytes, MALLOC_CAP_8BIT);
}

void nasaEpicFreeBuf(void* ptr) {
  if (ptr != nullptr) {
    heap_caps_free(ptr);
  }
}

// Release all PSRAM buffers and offscreen sprite when leaving NASA EPIC
void freeNasaEpicPsram() {
  if (nasaEpicPsramImgBuf != nullptr) {
    nasaEpicFreeBuf(nasaEpicPsramImgBuf);
    nasaEpicPsramImgBuf = nullptr;
  }
  if (nasaEpicSpriteReady) {
    nasaEpicSprite.deleteSprite();
    nasaEpicSpriteReady = false;
  }
  nasaEpicHasPhoto  = false;
  nasaEpicImgBytes  = 0;
  nasaEpicJsonBytes = 0;
}

// Ensure 240x240 RGB565 photo sprite is allocated in PSRAM
bool ensureNasaEpicSpriteInPsram() {
  if (nasaEpicSpriteReady) return true;
  nasaEpicSprite.setColorDepth(16);
  if (psramFound()) {
    nasaEpicSprite.setPsram(true);
  }
  if (nasaEpicSprite.createSprite(240, 240) != NULL) {
    nasaEpicSpriteReady = true;
    return true;
  }
  return false;
}

// Load NASA EPIC settings from NVS Flash
void loadNasaEpicSettingsFromPrefs() {
  nasaEpicAutoLocate = settingsPrefs.getBool("epic_auto", true);
  uint8_t cIdx       = settingsPrefs.getUChar("epic_city", 0);
  nasaEpicCityIdx    = (cIdx < WORLD_CAPITALS_COUNT) ? cIdx : 0;
  uint8_t lyr        = settingsPrefs.getUChar("epic_lyr", (uint8_t)NASA_EPIC_LAYER_NATURAL);
  nasaEpicLayer      = (lyr < NASA_EPIC_LAYER_COUNT) ? (NasaEpicLayer)lyr : NASA_EPIC_LAYER_NATURAL;
}

// Save NASA EPIC settings to NVS Flash
void saveNasaEpicSettingsToFlash() {
  if (!settingsPrefs.begin("watch_cfg", false)) return;
  settingsPrefs.putBool("epic_auto", nasaEpicAutoLocate);
  settingsPrefs.putUChar("epic_city", nasaEpicCityIdx);
  settingsPrefs.putUChar("epic_lyr", (uint8_t)nasaEpicLayer);
  settingsPrefs.end();
}

// Stream an HTTPS resource directly into a PSRAM buffer (zero internal SRAM String allocation)
bool nasaEpicHttpsDownloadToPsram(const char* url, uint8_t** outBuf, size_t* outLen,
                                  size_t maxBytes, const char* acceptHdr, int* outCode) {
  *outBuf = nullptr;
  *outLen = 0;
  if (outCode) *outCode = 0;
  if (WiFi.status() != WL_CONNECTED) return false;

  WiFiClientSecure client;
  client.setInsecure();
  client.setTimeout(15);

  HTTPClient http;
  http.setConnectTimeout(10000);
  http.setTimeout(15000);
  http.setReuse(false);
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  http.useHTTP10(true);
  http.setUserAgent("TWatchS3-FW/2.0");

  if (!http.begin(client, url)) {
    client.stop();
    return false;
  }
  if (acceptHdr && acceptHdr[0] != '\0') {
    http.addHeader("Accept", acceptHdr);
  }
  http.addHeader("Accept-Encoding", "identity");
  http.addHeader("Connection", "close");

  int code = http.GET();
  if (outCode) *outCode = code;
  if (code != HTTP_CODE_OK) {
    http.end();
    client.stop();
    return false;
  }

  int contentLen = http.getSize();
  if (contentLen > 0 && (size_t)contentLen > maxBytes) {
    http.end();
    client.stop();
    return false;
  }

  size_t cap = (contentLen > 0) ? ((size_t)contentLen + 1U) : 16384U;
  if (cap > maxBytes + 1U) cap = maxBytes + 1U;

  uint8_t* buf = (uint8_t*)nasaEpicAllocPsram(cap);
  if (buf == nullptr) {
    http.end();
    client.stop();
    return false;
  }

  WiFiClient* stream = http.getStreamPtr();
  size_t total = 0;
  int remaining = contentLen;
  uint32_t lastDataMs = millis();

  while (http.connected() || (stream && stream->available() > 0)) {
    int avail = stream ? stream->available() : 0;
    if (avail > 0) {
      int toRead = (avail > 1024) ? 1024 : avail;
      if (remaining > 0 && toRead > remaining) toRead = remaining;
      if (total + (size_t)toRead > maxBytes) {
        toRead = (int)(maxBytes - total);
      }
      if (toRead <= 0) break;

      if (total + (size_t)toRead + 1U > cap) {
        size_t newCap = cap * 2U;
        if (newCap < total + (size_t)toRead + 1U) newCap = total + (size_t)toRead + 1U;
        if (newCap > maxBytes + 1U) newCap = maxBytes + 1U;
        uint8_t* grown = (uint8_t*)nasaEpicReallocPsram(buf, newCap);
        if (grown == nullptr) {
          nasaEpicFreeBuf(buf);
          http.end();
          client.stop();
          return false;
        }
        buf = grown;
        cap = newCap;
      }

      int n = stream->readBytes(buf + total, toRead);
      if (n > 0) {
        total += (size_t)n;
        if (remaining > 0) remaining -= n;
        lastDataMs = millis();
        if (remaining == 0) break;
      }
    } else {
      if (remaining == 0) break;
      if ((uint32_t)(millis() - lastDataMs) > 4500UL) break;
      delay(4);
    }
  }

  http.end();
  client.stop();

  if (total == 0) {
    nasaEpicFreeBuf(buf);
    return false;
  }
  buf[total] = 0; // Null-terminate for safe JSON scanning
  *outBuf = buf;
  *outLen = total;
  return true;
}

// Parse JSON string value from raw C buffer (PSRAM-resident JSON)
bool nasaEpicExtractJsonStr(const char* src, const char* key, const char* from, const char* limit,
                            char* outBuf, size_t outSize) {
  if (!src || !key || !from || !outBuf || outSize == 0) return false;
  outBuf[0] = '\0';
  char pat[36];
  snprintf(pat, sizeof(pat), "\"%s\"", key);
  const char* p = strstr(from, pat);
  if (!p || (limit && p >= limit)) return false;
  p += strlen(pat);
  while (p < limit && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')) p++;
  if (!p || p >= limit || *p != ':') return false;
  p++;
  while (p < limit && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')) p++;
  if (p >= limit || *p != '"') return false;
  p++;
  size_t w = 0;
  while (p < limit && *p != '\0' && *p != '"') {
    if (*p == '\\' && (p + 1) < limit) p++;
    if (w + 1 < outSize) outBuf[w++] = *p;
    p++;
  }
  outBuf[w] = '\0';
  return (w > 0);
}

// Parse JSON float value from raw C buffer (PSRAM-resident JSON)
bool nasaEpicExtractJsonFloat(const char* src, const char* key, const char* from, const char* limit,
                              float* outVal) {
  if (!src || !key || !from || !outVal) return false;
  char pat[36];
  snprintf(pat, sizeof(pat), "\"%s\"", key);
  const char* p = strstr(from, pat);
  if (!p || (limit && p >= limit)) return false;
  p += strlen(pat);
  while (p < limit && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')) p++;
  if (p >= limit || *p != ':') return false;
  p++;
  while (p < limit && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n' || *p == '"')) p++;
  if (p >= limit) return false;
  char numBuf[24];
  size_t w = 0;
  while (p < limit && w + 1 < sizeof(numBuf)) {
    char c = *p;
    if ((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.') {
      numBuf[w++] = c;
      p++;
    } else {
      break;
    }
  }
  numBuf[w] = '\0';
  if (w == 0) return false;
  *outVal = (float)atof(numBuf);
  return true;
}

// Great-circle angular distance (degrees) between target location and EPIC sub-satellite centroid
float nasaEpicAngularDistDeg(float lat1, float lon1, float lat2, float lon2) {
  const float DEG2RAD = 0.0174532925f;
  float p1 = lat1 * DEG2RAD;
  float p2 = lat2 * DEG2RAD;
  float dl = (lon2 - lon1) * DEG2RAD;
  float c = sinf(p1) * sinf(p2) + cosf(p1) * cosf(p2) * cosf(dl);
  if (c > 1.0f) c = 1.0f;
  if (c < -1.0f) c = -1.0f;
  return acosf(c) * 57.2957795f;
}

// Parse width & height from JPEG SOF0/SOF2 marker in PSRAM buffer
bool nasaEpicGetJpgDimensions(const uint8_t* buf, size_t len, uint16_t* outW, uint16_t* outH) {
  if (!buf || len < 16 || buf[0] != 0xFF || buf[1] != 0xD8) return false;
  size_t i = 2;
  while (i + 8 < len) {
    if (buf[i] != 0xFF) {
      i++;
      continue;
    }
    while (i < len && buf[i] == 0xFF) i++;
    if (i >= len) break;
    uint8_t marker = buf[i++];
    if (marker == 0xD9 || marker == 0xDA) break;
    if (i + 2 > len) break;
    uint16_t segLen = (uint16_t)(((uint16_t)buf[i] << 8) | buf[i + 1]);
    if (segLen < 2 || i + segLen > len) break;
    if (marker == 0xC0 || marker == 0xC1 || marker == 0xC2) {
      if (segLen >= 7) {
        *outH = (uint16_t)(((uint16_t)buf[i + 3] << 8) | buf[i + 4]);
        *outW = (uint16_t)(((uint16_t)buf[i + 5] << 8) | buf[i + 6]);
        return (*outW > 0 && *outH > 0);
      }
    }
    i += segLen;
  }
  return false;
}

// Parse width & height from PNG IHDR chunk in PSRAM buffer
bool nasaEpicGetPngDimensions(const uint8_t* buf, size_t len, uint16_t* outW, uint16_t* outH) {
  if (!buf || len < 24) return false;
  if (buf[0] != 0x89 || buf[1] != 'P' || buf[2] != 'N' || buf[3] != 'G') return false;
  uint32_t w = ((uint32_t)buf[16] << 24) | ((uint32_t)buf[17] << 16) | ((uint32_t)buf[18] << 8) | buf[19];
  uint32_t h = ((uint32_t)buf[20] << 24) | ((uint32_t)buf[21] << 16) | ((uint32_t)buf[22] << 8) | buf[23];
  if (w == 0 || h == 0 || w > 8192 || h > 8192) return false;
  *outW = (uint16_t)w;
  *outH = (uint16_t)h;
  return true;
}

// Resolve target coordinates (same Auto Wi-Fi/GPS -> Manual capital priority as Weather)
void resolveNasaEpicTargetLocation() {
  uint8_t cIdx = (nasaEpicCityIdx < WORLD_CAPITALS_COUNT) ? nasaEpicCityIdx : 0;
  if (!nasaEpicAutoLocate) {
    nasaEpicTargetLat = EPIC_CAPITAL_COORDS[cIdx].lat;
    nasaEpicTargetLon = EPIC_CAPITAL_COORDS[cIdx].lon;
    strncpy(nasaEpicLocName, WORLD_CAPITALS[cIdx].name, sizeof(nasaEpicLocName) - 1);
    nasaEpicLocName[sizeof(nasaEpicLocName) - 1] = '\0';
    strncpy(nasaEpicLocSource, "Manual", sizeof(nasaEpicLocSource) - 1);
    nasaEpicLocSource[sizeof(nasaEpicLocSource) - 1] = '\0';
    return;
  }

  // 1. Auto via Wi-Fi IP geolocation (reusing WeatherAPI auto:ip endpoint)
  String geoBody;
  int geoCode = 0;
  char geoUrl[180];
  snprintf(geoUrl, sizeof(geoUrl),
           "https://api.weatherapi.com/v1/current.json?key=%s&q=auto:ip&aqi=no",
           WEATHER_API_KEY);
  if (httpsGetPayload(geoUrl, geoBody, 4096, false, &geoCode)) {
    int locPos = geoBody.indexOf("\"location\"");
    int curPos = geoBody.indexOf("\"current\"");
    if (locPos >= 0) {
      int lim = (curPos > locPos) ? curPos : geoBody.length();
      float gLat = 0.0f, gLon = 0.0f;
      if (jsonExtractFloat(geoBody, "lat", locPos, lim, &gLat, nullptr) &&
          jsonExtractFloat(geoBody, "lon", locPos, lim, &gLon, nullptr)) {
        nasaEpicTargetLat = gLat;
        nasaEpicTargetLon = gLon;
        char cityTmp[28] = "";
        if (jsonExtractString(geoBody, "name", locPos, lim, cityTmp, sizeof(cityTmp), nullptr) && cityTmp[0] != '\0') {
          strncpy(nasaEpicLocName, cityTmp, sizeof(nasaEpicLocName) - 1);
          nasaEpicLocName[sizeof(nasaEpicLocName) - 1] = '\0';
        } else {
          snprintf(nasaEpicLocName, sizeof(nasaEpicLocName), "Wi-Fi Geo");
        }
        strncpy(nasaEpicLocSource, "Wi-Fi", sizeof(nasaEpicLocSource) - 1);
        nasaEpicLocSource[sizeof(nasaEpicLocSource) - 1] = '\0';
        return;
      }
    }
  }

  // 2. Fallback to MIA-M10Q GPS coordinates
  if (gps.location.isValid()) {
    nasaEpicTargetLat = (float)gps.location.lat();
    nasaEpicTargetLon = (float)gps.location.lng();
    snprintf(nasaEpicLocName, sizeof(nasaEpicLocName), "%.2f,%.2f", nasaEpicTargetLat, nasaEpicTargetLon);
    strncpy(nasaEpicLocSource, "GPS", sizeof(nasaEpicLocSource) - 1);
    nasaEpicLocSource[sizeof(nasaEpicLocSource) - 1] = '\0';
    return;
  }

  // 3. Fallback to saved capital coordinates
  nasaEpicTargetLat = EPIC_CAPITAL_COORDS[cIdx].lat;
  nasaEpicTargetLon = EPIC_CAPITAL_COORDS[cIdx].lon;
  strncpy(nasaEpicLocName, WORLD_CAPITALS[cIdx].name, sizeof(nasaEpicLocName) - 1);
  nasaEpicLocName[sizeof(nasaEpicLocName) - 1] = '\0';
  strncpy(nasaEpicLocSource, "Default", sizeof(nasaEpicLocSource) - 1);
  nasaEpicLocSource[sizeof(nasaEpicLocSource) - 1] = '\0';
}

// Schedule deferred NASA EPIC download in loop() after rendering Loading state
void requestNasaEpicFetch() {
  stopTouchVibrationNow();
  nasaEpicConfigDirty = false;
  if (!settingWifiEnabled || WiFi.status() != WL_CONNECTED) {
    nasaEpicLoading = false;
    nasaEpicFetchPending = false;
    snprintf(nasaEpicErrorMsg, sizeof(nasaEpicErrorMsg),
             settingWifiEnabled ? "Wi-Fi not connected" : "Wi-Fi disabled");
    return;
  }
  nasaEpicLoading = true;
  nasaEpicFetchPending = true;
  nasaEpicErrorMsg[0] = '\0';
}

// Execute NASA DSCOVR EPIC API metadata + archive photo download entirely in PSRAM
void fetchNasaEpicPhotoNow() {
  stopTouchVibrationNow();
  nasaEpicFetchPending = false;
  if (currentScreen != SCREEN_NASA_EPIC) {
    nasaEpicLoading = false;
    return;
  }

  if (!settingWifiEnabled || WiFi.status() != WL_CONNECTED) {
    nasaEpicLoading = false;
    snprintf(nasaEpicErrorMsg, sizeof(nasaEpicErrorMsg),
             settingWifiEnabled ? "Wi-Fi not connected" : "Wi-Fi disabled");
    renderCurrentScreen();
    return;
  }

  resolveNasaEpicTargetLocation();

  uint8_t lyrIdx = (nasaEpicLayer < NASA_EPIC_LAYER_COUNT) ? (uint8_t)nasaEpicLayer : 0;
  const char* layerSlug = NASA_EPIC_LAYER_SLUGS[lyrIdx];

  // 1. Download latest layer metadata JSON array into PSRAM
  char apiUrl[128];
  snprintf(apiUrl, sizeof(apiUrl), "%s/%s", NASA_EPIC_API_BASE, layerSlug);

  uint8_t* jsonBuf = nullptr;
  size_t   jsonLen = 0;
  int      httpCode = 0;
  if (!nasaEpicHttpsDownloadToPsram(apiUrl, &jsonBuf, &jsonLen, NASA_EPIC_JSON_MAX_BYTES,
                                    "application/json", &httpCode)) {
    nasaEpicLoading = false;
    snprintf(nasaEpicErrorMsg, sizeof(nasaEpicErrorMsg), "EPIC API HTTP %d", httpCode);
    renderCurrentScreen();
    return;
  }
  nasaEpicJsonBytes = jsonLen;

  // 2. Scan JSON array in PSRAM and pick image closest to target (lat, lon)
  const char* src = (const char*)jsonBuf;
  const char* end = src + jsonLen;
  const char* cur = src;

  char  bestImg[44]  = "";
  char  bestDate[24] = "";
  float bestLat      = 0.0f;
  float bestLon      = 0.0f;
  float bestDist     = 9999.0f;

  while (cur < end) {
    const char* imgKey = strstr(cur, "\"image\"");
    if (!imgKey || imgKey >= end) break;
    const char* nextImg = strstr(imgKey + 7, "\"image\"");
    const char* entryEnd = (nextImg && nextImg < end) ? nextImg : end;

    char  imgId[44]  = "";
    char  dateS[24]  = "";
    float cLat       = 0.0f;
    float cLon       = 0.0f;

    bool hasImg  = nasaEpicExtractJsonStr(src, "image", imgKey, entryEnd, imgId, sizeof(imgId));
    bool hasDate = nasaEpicExtractJsonStr(src, "date", imgKey, entryEnd, dateS, sizeof(dateS));
    const char* cent = strstr(imgKey, "\"centroid_coordinates\"");
    bool hasCent = false;
    if (cent && cent < entryEnd) {
      hasCent = nasaEpicExtractJsonFloat(src, "lat", cent, entryEnd, &cLat) &&
                nasaEpicExtractJsonFloat(src, "lon", cent, entryEnd, &cLon);
    }

    if (hasImg && hasDate && strlen(dateS) >= 10) {
      float dist = hasCent ? nasaEpicAngularDistDeg(nasaEpicTargetLat, nasaEpicTargetLon, cLat, cLon) : 180.0f;
      if (bestImg[0] == '\0' || dist < bestDist) {
        bestDist = dist;
        strncpy(bestImg, imgId, sizeof(bestImg) - 1);
        bestImg[sizeof(bestImg) - 1] = '\0';
        strncpy(bestDate, dateS, sizeof(bestDate) - 1);
        bestDate[sizeof(bestDate) - 1] = '\0';
        bestLat = cLat;
        bestLon = cLon;
      }
    }
    cur = entryEnd;
  }

  // Release temporary JSON metadata buffer from PSRAM before downloading the photo
  nasaEpicFreeBuf(jsonBuf);
  jsonBuf = nullptr;

  if (bestImg[0] == '\0' || strlen(bestDate) < 10) {
    nasaEpicLoading = false;
    snprintf(nasaEpicErrorMsg, sizeof(nasaEpicErrorMsg), "No EPIC frames for %s", layerSlug);
    renderCurrentScreen();
    return;
  }

  // Extract YYYY / MM / DD from "YYYY-MM-DD HH:MM:SS"
  char yyyy[5] = {bestDate[0], bestDate[1], bestDate[2], bestDate[3], '\0'};
  char mm[3]   = {bestDate[5], bestDate[6], '\0'};
  char dd[3]   = {bestDate[8], bestDate[9], '\0'};

  // 3. Download archive satellite photo into PSRAM (thumbs JPG -> jpg -> png fallback)
  if (nasaEpicPsramImgBuf != nullptr) {
    nasaEpicFreeBuf(nasaEpicPsramImgBuf);
    nasaEpicPsramImgBuf = nullptr;
    nasaEpicImgBytes = 0;
  }

  char imgUrl[200];
  uint8_t* imgBuf = nullptr;
  size_t   imgLen = 0;
  bool     isPng  = false;
  bool     dlOk   = false;

  snprintf(imgUrl, sizeof(imgUrl), "%s/%s/%s/%s/%s/thumbs/%s.jpg",
           NASA_EPIC_ARCHIVE_BASE, layerSlug, yyyy, mm, dd, bestImg);
  dlOk = nasaEpicHttpsDownloadToPsram(imgUrl, &imgBuf, &imgLen, NASA_EPIC_IMG_MAX_BYTES,
                                      "image/jpeg,image/png,*/*", &httpCode);
  if (!dlOk) {
    snprintf(imgUrl, sizeof(imgUrl), "%s/%s/%s/%s/%s/jpg/%s.jpg",
             NASA_EPIC_ARCHIVE_BASE, layerSlug, yyyy, mm, dd, bestImg);
    dlOk = nasaEpicHttpsDownloadToPsram(imgUrl, &imgBuf, &imgLen, NASA_EPIC_IMG_MAX_BYTES,
                                        "image/jpeg,*/*", &httpCode);
  }
  if (!dlOk) {
    snprintf(imgUrl, sizeof(imgUrl), "%s/%s/%s/%s/%s/png/%s.png",
             NASA_EPIC_ARCHIVE_BASE, layerSlug, yyyy, mm, dd, bestImg);
    dlOk = nasaEpicHttpsDownloadToPsram(imgUrl, &imgBuf, &imgLen, NASA_EPIC_IMG_MAX_BYTES,
                                        "image/png,*/*", &httpCode);
    isPng = dlOk;
  }

  if (!dlOk || imgBuf == nullptr || imgLen < 64) {
    if (imgBuf) nasaEpicFreeBuf(imgBuf);
    nasaEpicLoading = false;
    snprintf(nasaEpicErrorMsg, sizeof(nasaEpicErrorMsg), "EPIC IMG HTTP %d", httpCode);
    renderCurrentScreen();
    return;
  }

  nasaEpicPsramImgBuf = imgBuf;
  nasaEpicImgBytes    = imgLen;

  // 4. Decode image into 240x240 PSRAM sprite, scaled to fill the screen
  if (!ensureNasaEpicSpriteInPsram()) {
    nasaEpicLoading = false;
    snprintf(nasaEpicErrorMsg, sizeof(nasaEpicErrorMsg), "PSRAM sprite alloc fail");
    renderCurrentScreen();
    return;
  }

  nasaEpicSprite.fillScreen(TFT_BLACK);
  uint16_t imgW = 0, imgH = 0;
  bool dimOk = isPng ? nasaEpicGetPngDimensions(imgBuf, imgLen, &imgW, &imgH)
                     : nasaEpicGetJpgDimensions(imgBuf, imgLen, &imgW, &imgH);
  float scale = 1.0f;
  int32_t drawX = 0, drawY = 0;
  if (dimOk && imgW > 0 && imgH > 0) {
    float sx = 240.0f / (float)imgW;
    float sy = 240.0f / (float)imgH;
    scale = (sx < sy) ? sx : sy;
    int32_t sw = (int32_t)((float)imgW * scale);
    int32_t sh = (int32_t)((float)imgH * scale);
    drawX = (240 - sw) / 2;
    drawY = (240 - sh) / 2;
  }

  bool decoded = false;
  if (isPng) {
    decoded = nasaEpicSprite.drawPng(imgBuf, (uint32_t)imgLen, drawX, drawY, 240, 240, 0, 0, scale, scale);
  } else {
    decoded = nasaEpicSprite.drawJpg(imgBuf, (uint32_t)imgLen, drawX, drawY, 240, 240, 0, 0, scale, scale);
  }

  // Free raw compressed file buffer from PSRAM now that 240x240 RGB565 sprite is rendered
  nasaEpicFreeBuf(nasaEpicPsramImgBuf);
  nasaEpicPsramImgBuf = nullptr;

  if (!decoded) {
    nasaEpicHasPhoto = false;
    nasaEpicLoading  = false;
    snprintf(nasaEpicErrorMsg, sizeof(nasaEpicErrorMsg), "Image decode error");
    renderCurrentScreen();
    return;
  }

  strncpy(nasaEpicImageId, bestImg, sizeof(nasaEpicImageId) - 1);
  nasaEpicImageId[sizeof(nasaEpicImageId) - 1] = '\0';
  strncpy(nasaEpicDateStr, bestDate, sizeof(nasaEpicDateStr) - 1);
  nasaEpicDateStr[sizeof(nasaEpicDateStr) - 1] = '\0';
  nasaEpicCentroidLat = bestLat;
  nasaEpicCentroidLon = bestLon;
  nasaEpicHasPhoto    = true;
  nasaEpicLoading     = false;
  nasaEpicErrorMsg[0] = '\0';
  renderCurrentScreen();
}

// Draw Screen 1 (photo-only full-screen view) or Screen 2 (city/location + layer config) or Capital list
void drawNasaEpicScreen() {
  // Screen 1: Photo-only full-screen view (requirement 3.7)
  if (nasaEpicView == NASA_EPIC_VIEW_PHOTO) {
    canvas.fillScreen(TFT_BLACK);
    if (nasaEpicHasPhoto && nasaEpicSpriteReady) {
      nasaEpicSprite.pushSprite(&canvas, 0, 0);
    } else if (nasaEpicLoading) {
      canvas.fillScreen(COLOR_BG);
      canvas.fillRoundRect(18, 66, 204, 108, 10, COLOR_HEX_FILL);
      canvas.drawRoundRect(18, 66, 204, 108, 10, COLOR_ACCENT);
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
      canvas.drawString("Loading EPIC...", 120, 102);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
      char sub[34];
      uint8_t lyrIdx = (nasaEpicLayer < NASA_EPIC_LAYER_COUNT) ? (uint8_t)nasaEpicLayer : 0;
      snprintf(sub, sizeof(sub), "Layer: %s (PSRAM)", NASA_EPIC_LAYER_SLUGS[lyrIdx]);
      canvas.drawString(sub, 120, 130);
      canvas.drawString("epic.gsfc.nasa.gov", 120, 148);
    } else {
      canvas.fillScreen(COLOR_BG);
      canvas.fillRoundRect(18, 58, 204, 124, 10, COLOR_HEX_FILL);
      canvas.drawRoundRect(18, 58, 204, 124, 10, COLOR_WARN);
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_WARN, COLOR_HEX_FILL);
      canvas.drawString("NASA EPIC", 120, 84);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
      canvas.drawString(nasaEpicErrorMsg[0] ? nasaEpicErrorMsg : "Tap to load photo", 120, 112);
      canvas.fillRoundRect(74, 138, 92, 28, 6, COLOR_HEX_ACTIVE);
      canvas.drawRoundRect(74, 138, 92, 28, 6, COLOR_ACCENT);
      canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_ACTIVE);
      canvas.drawString("RETRY", 120, 152);
    }

    // Minimal corner controls only on photo screen: top-left X and top-right settings button
    drawTopLeftCloseIcon();
    drawTopRightModeBadge("CFG", COLOR_ACCENT);
    return;
  }

  // Screen 2b: Scrollable world capital list (identical to Weather capital picker)
  if (nasaEpicView == NASA_EPIC_VIEW_CITIES) {
    canvas.fillScreen(COLOR_BG);
    drawTopStatusBar();
    drawTopLeftCloseIcon();
    drawTopRightModeBadge("<", COLOR_ACCENT);

    for (uint8_t row = 0; row < NASA_EPIC_CITIES_VISIBLE; row++) {
      int16_t idx = (int16_t)(nasaEpicCityScroll + row);
      if (idx >= WORLD_CAPITALS_COUNT) break;
      int16_t y = (int16_t)(34 + row * 41);
      bool isSelected = (!nasaEpicAutoLocate && idx == nasaEpicCityIdx);
      uint16_t bgCol = isSelected ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL;
      uint16_t bdCol = isSelected ? COLOR_GREEN : COLOR_HEX_BORDER;
      canvas.fillRoundRect(6, y, 188, 37, 6, bgCol);
      canvas.drawRoundRect(6, y, 188, 37, 6, bdCol);

      canvas.setTextDatum(middle_left);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_TEXT, bgCol);
      canvas.drawString(WORLD_CAPITALS[idx].name, 14, y + 19);

      canvas.setTextDatum(middle_right);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(isSelected ? COLOR_GREEN : COLOR_ACCENT, bgCol);
      canvas.drawString(WORLD_CAPITALS[idx].country, 186, y + 19);
    }

    bool canUp = (nasaEpicCityScroll > 0);
    bool canDn = (nasaEpicCityScroll + NASA_EPIC_CITIES_VISIBLE < WORLD_CAPITALS_COUNT);
    canvas.fillRoundRect(200, 34, 34, 54, 6, COLOR_HEX_FILL);
    canvas.drawRoundRect(200, 34, 34, 54, 6, canUp ? COLOR_ACCENT : COLOR_HEX_BORDER);
    canvas.fillTriangle(217, 50, 207, 70, 227, 70, canUp ? COLOR_ACCENT : COLOR_HEX_BORDER);

    char cntBuf[12];
    snprintf(cntBuf, sizeof(cntBuf), "%d/%d", (int)(nasaEpicCityScroll + 1), WORLD_CAPITALS_COUNT);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString(cntBuf, 217, 134);

    canvas.fillRoundRect(200, 182, 34, 54, 6, COLOR_HEX_FILL);
    canvas.drawRoundRect(200, 182, 34, 54, 6, canDn ? COLOR_ACCENT : COLOR_HEX_BORDER);
    canvas.fillTriangle(217, 220, 207, 200, 227, 200, canDn ? COLOR_ACCENT : COLOR_HEX_BORDER);
    return;
  }

  // Screen 2a: Configuration view (photo layer: natural / aerosol / cloud + location Auto/Manual + capital)
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();
  drawTopRightModeBadge("PIC", COLOR_GREEN);

  canvas.setTextDatum(top_left);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
  canvas.drawString("NASA DSCOVR EPIC LAYER", 10, 34);

  // 3 layer selector buttons (y = 48..88): natural | aerosol | cloud
  for (uint8_t i = 0; i < NASA_EPIC_LAYER_COUNT; i++) {
    int16_t bx = (int16_t)(8 + i * 76);
    bool sel = ((uint8_t)nasaEpicLayer == i);
    uint16_t bg = sel ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL;
    uint16_t bd = sel ? COLOR_GREEN : COLOR_HEX_BORDER;
    canvas.fillRoundRect(bx, 48, 72, 38, 7, bg);
    canvas.drawRoundRect(bx, 48, 72, 38, 7, bd);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(sel ? COLOR_GREEN : COLOR_TEXT, bg);
    canvas.drawString(NASA_EPIC_LAYER_SLUGS[i], bx + 36, 67);
  }

  // Geolocation + Capital controls (matching Weather bottom controls, y = 96..138)
  uint16_t modeBg = nasaEpicAutoLocate ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL;
  uint16_t modeBd = nasaEpicAutoLocate ? COLOR_GREEN : COLOR_WARN;
  canvas.fillRoundRect(8, 96, 108, 42, 7, modeBg);
  canvas.drawRoundRect(8, 96, 108, 42, 7, modeBd);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, modeBg);
  canvas.drawString("Geolocation", 62, 108);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(modeBd, modeBg);
  canvas.drawString(nasaEpicAutoLocate ? "AUTO" : "MANUAL", 62, 126);

  uint8_t cIdx = (nasaEpicCityIdx < WORLD_CAPITALS_COUNT) ? nasaEpicCityIdx : 0;
  canvas.fillRoundRect(124, 96, 108, 42, 7, COLOR_HEX_FILL);
  canvas.drawRoundRect(124, 96, 108, 42, 7, COLOR_ACCENT);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString("Capital list", 178, 108);
  char capShort[14];
  strncpy(capShort, WORLD_CAPITALS[cIdx].name, sizeof(capShort) - 1);
  capShort[sizeof(capShort) - 1] = '\0';
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString(capShort, 178, 126);

  // Frame & PSRAM telemetry box (y = 144..190)
  canvas.fillRoundRect(8, 144, 224, 46, 7, COLOR_TOPBAR);
  canvas.drawRoundRect(8, 144, 224, 46, 7, COLOR_HEX_BORDER);
  canvas.setTextDatum(top_left);
  canvas.setFont(&fonts::Font0);
  char locLine[36];
  snprintf(locLine, sizeof(locLine), "Loc: %.14s (%s)", nasaEpicLocName, nasaEpicLocSource);
  canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
  canvas.drawString(locLine, 14, 150);

  char dtLine[36];
  snprintf(dtLine, sizeof(dtLine), "UTC: %s", nasaEpicDateStr[0] ? nasaEpicDateStr : "Not loaded");
  canvas.setTextColor(COLOR_ACCENT, COLOR_TOPBAR);
  canvas.drawString(dtLine, 14, 163);

  char memLine[36];
  uint32_t freePsramKb = psramFound() ? (uint32_t)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024U) : 0U;
  snprintf(memLine, sizeof(memLine), "PSRAM free:%luKB Img:%uKB",
           (unsigned long)freePsramKb, (unsigned)((nasaEpicImgBytes + 1023U) / 1024U));
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString(memLine, 14, 176);

  // Load & View Photo button (y = 196..234)
  canvas.fillRoundRect(8, 196, 224, 38, 8, COLOR_HEX_ACTIVE);
  canvas.drawRoundRect(8, 196, 224, 38, 8, COLOR_GREEN);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_GREEN, COLOR_HEX_ACTIVE);
  canvas.drawString("Load Photo", 120, 215);
}

// Handle touch tap on SCREEN_NASA_EPIC
void handleNasaEpicScreenTap(int16_t x, int16_t y) {
  // Top-left X -> exit to main menu, free PSRAM buffers, and disable SoftAP if active (requirement 3.6)
  if (x <= 44 && y <= 34) {
    nasaEpicFetchPending = false;
    nasaEpicLoading = false;
    freeNasaEpicPsram();
    if (wifiApActive) {
      stopWifiAp();
    }
    nasaEpicView = NASA_EPIC_VIEW_PHOTO;
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }

  // Screen 1: Photo view
  if (nasaEpicView == NASA_EPIC_VIEW_PHOTO) {
    // Top-right button -> switch to city/location & layer settings screen (requirement 3.7)
    if (x >= 196 && y <= 34) {
      nasaEpicView = NASA_EPIC_VIEW_CONFIG;
      renderCurrentScreen();
      return;
    }
    // Tap center retry card when photo is not yet loaded
    if (!nasaEpicHasPhoto && !nasaEpicLoading && y >= 56 && y <= 186) {
      requestNasaEpicFetch();
      renderCurrentScreen();
      return;
    }
    return;
  }

  // Screen 2b: Capital list view
  if (nasaEpicView == NASA_EPIC_VIEW_CITIES) {
    if (x >= 196 && y <= 34) {
      nasaEpicView = NASA_EPIC_VIEW_CONFIG;
      renderCurrentScreen();
      return;
    }
    if (x >= 196 && y >= 34 && y <= 92) {
      if (nasaEpicCityScroll > 0) {
        nasaEpicCityScroll--;
        renderCurrentScreen();
      }
      return;
    }
    if (x >= 196 && y >= 178 && y <= 239) {
      if (nasaEpicCityScroll + NASA_EPIC_CITIES_VISIBLE < WORLD_CAPITALS_COUNT) {
        nasaEpicCityScroll++;
        renderCurrentScreen();
      }
      return;
    }
    if (x >= 6 && x <= 194 && y >= 34 && y <= 238) {
      int16_t row = (int16_t)((y - 34) / 41);
      int16_t idx = (int16_t)(nasaEpicCityScroll + row);
      if (idx >= 0 && idx < WORLD_CAPITALS_COUNT) {
        nasaEpicCityIdx = (uint8_t)idx;
        nasaEpicAutoLocate = false;
        nasaEpicConfigDirty = true;
        saveNasaEpicSettingsToFlash();
        nasaEpicView = NASA_EPIC_VIEW_CONFIG;
        renderCurrentScreen();
      }
      return;
    }
    return;
  }

  // Screen 2a: Config view
  // Top-right button -> switch back to photo view (refreshing if layer/location changed)
  if (x >= 196 && y <= 34) {
    nasaEpicView = NASA_EPIC_VIEW_PHOTO;
    if (nasaEpicConfigDirty || !nasaEpicHasPhoto) {
      requestNasaEpicFetch();
    }
    renderCurrentScreen();
    return;
  }

  // Layer selector row (y = 46..88): natural | aerosol | cloud
  if (y >= 46 && y <= 88) {
    uint8_t chosen = (x < 84) ? 0 : ((x < 160) ? 1 : 2);
    if ((uint8_t)nasaEpicLayer != chosen) {
      nasaEpicLayer = (NasaEpicLayer)chosen;
      nasaEpicConfigDirty = true;
      saveNasaEpicSettingsToFlash();
      renderCurrentScreen();
    }
    return;
  }

  // Geolocation AUTO/MANUAL & Capital list row (y = 94..140)
  if (y >= 94 && y <= 140) {
    if (x < 120) {
      nasaEpicAutoLocate = !nasaEpicAutoLocate;
      nasaEpicConfigDirty = true;
      saveNasaEpicSettingsToFlash();
      renderCurrentScreen();
      return;
    } else {
      int16_t targetScroll = (int16_t)nasaEpicCityIdx - 2;
      if (targetScroll < 0) targetScroll = 0;
      if (targetScroll > WORLD_CAPITALS_COUNT - NASA_EPIC_CITIES_VISIBLE) {
        targetScroll = WORLD_CAPITALS_COUNT - NASA_EPIC_CITIES_VISIBLE;
      }
      nasaEpicCityScroll = targetScroll;
      nasaEpicView = NASA_EPIC_VIEW_CITIES;
      renderCurrentScreen();
      return;
    }
  }

  // Load Photo button (y = 194..236) -> switch to photo view & start PSRAM fetch
  if (y >= 194 && y <= 236) {
    nasaEpicView = NASA_EPIC_VIEW_PHOTO;
    requestNasaEpicFetch();
    renderCurrentScreen();
    return;
  }
}

#endif // APP_NASA_EPIC_H
