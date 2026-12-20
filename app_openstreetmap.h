#pragma once
// ============================================================================
// OpenStreetMap Viewer Module (app_openstreetmap.h)
//   - Downloads raster map tiles from https://tile.openstreetmap.org/{z}/{x}/{y}.png
//     (https://openstreetmap.org) with a mandatory custom HTTP User-Agent header
//   - Resolves current location identically to Weather (Wi-Fi auto:ip -> GPS ->
//     saved capital fallback) and plots the current position dot on the map
//   - Provides touch buttons for Pan (Left / Up / Down / Right), Zoom (- / +),
//     Refresh interval (OFF / 15s / 30s / 60s / 5m), and Re-center (LOC)
//   - Streams HTTPS responses & decodes 240x168 map sprite strictly in ESP32-S3
//     PSRAM (heap_caps_malloc MALLOC_CAP_SPIRAM + LGFX_Sprite.setPsram(true))
// ============================================================================

#include <esp_heap_caps.h>
#include <math.h>

#define OSM_SITE_URL            "https://openstreetmap.org"
#define OSM_TILE_URL_FMT        "https://tile.openstreetmap.org/%u/%ld/%ld.png"
#define OSM_CUSTOM_USER_AGENT   "VRXFILE-FW-TWatch-S3/2.0 (LILYGO T-Watch S3 Plus; contact: vrxfile@mail.ru)"

#define OSM_MAP_X               0
#define OSM_MAP_Y               28
#define OSM_MAP_W               240
#define OSM_MAP_H               168
#define OSM_TILE_SIZE           256

#define OSM_ZOOM_MIN            2
#define OSM_ZOOM_MAX            18
#define OSM_ZOOM_DEFAULT        15

#define OSM_REFRESH_OPT_COUNT   5
#define OSM_JSON_MAX_BYTES      16384U
#define OSM_TILE_MAX_BYTES      131072U
#define OSM_TILE_CACHE_SLOTS    16U
#define OSM_TILE_MIN_TTL_SEC    300UL
#define OSM_TILE_DEF_TTL_SEC    3600UL
#define OSM_TILE_PACING_MS      120UL

static const uint16_t OSM_REFRESH_INTERVALS_SEC[OSM_REFRESH_OPT_COUNT] = {
  0, 15, 30, 60, 300
};
static const char* OSM_REFRESH_LABELS[OSM_REFRESH_OPT_COUNT] = {
  "OFF", "15s", "30s", "60s", "5m"
};

// Persistent settings (saved to Flash NVS "watch_cfg")
uint8_t       osmZoom            = OSM_ZOOM_DEFAULT;
uint8_t       osmRefreshIdx      = 2; // Default: 30s auto-refresh

// Runtime OpenStreetMap viewer state
bool          osmFetchPending    = false;
bool          osmLoading         = false;
bool          osmHasMap          = false;
bool          osmNeedLocate      = true;
bool          osmHasUserLoc      = false;
double        osmUserLat         = 55.7558;
double        osmUserLon         = 37.6173;
double        osmCenterLat       = 55.7558;
double        osmCenterLon       = 37.6173;
char          osmLocationName[24]   = "Moscow";
char          osmLocationSource[12] = "Wi-Fi";
char          osmErrorMsg[44]       = "";
uint8_t       osmTilesLoaded     = 0;
uint32_t      osmLastFetchMs     = 0;
size_t        osmPeakPsramBytes  = 0;

// PSRAM-backed RGB565 sprite for composited 240x168 OpenStreetMap map view (~80 KB in PSRAM)
LGFX_Sprite   osmMapSprite(&tft);
bool          osmSpriteReady     = false;

// PSRAM-backed LRU PNG tile cache (mandatory per OSM Tile Usage Policy: cache downloaded tiles)
struct OsmCachedTile {
  bool     valid;
  uint8_t  z;
  int32_t  x;
  int32_t  y;
  uint8_t* pngBuf;
  size_t   pngLen;
  uint32_t cachedMs;
  uint32_t ttlMs;
  uint32_t useSeq;
};

static OsmCachedTile osmTileCache[OSM_TILE_CACHE_SLOTS];
static uint32_t      osmTileCacheSeq = 0;

// Allocate buffer strictly in PSRAM when available (prevents internal SRAM exhaustion)
static uint8_t* osmAllocPsram(size_t bytes) {
  if (bytes == 0) return nullptr;
  uint8_t* p = nullptr;
  if (psramFound()) {
    p = (uint8_t*)heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  }
  if (!p) {
    p = (uint8_t*)malloc(bytes);
  }
  return p;
}

static uint8_t* osmReallocPsram(uint8_t* oldPtr, size_t bytes) {
  uint8_t* p = nullptr;
  if (psramFound()) {
    p = (uint8_t*)heap_caps_realloc(oldPtr, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  }
  if (!p) {
    p = (uint8_t*)realloc(oldPtr, bytes);
  }
  return p;
}

static void osmFreeBuf(uint8_t* ptr) {
  if (ptr) {
    heap_caps_free(ptr);
  }
}

static size_t osmTileCacheBytes() {
  size_t sum = 0;
  for (uint8_t i = 0; i < OSM_TILE_CACHE_SLOTS; i++) {
    if (osmTileCache[i].valid && osmTileCache[i].pngBuf) {
      sum += osmTileCache[i].pngLen;
    }
  }
  return sum;
}

static void freeOsmTileCache() {
  for (uint8_t i = 0; i < OSM_TILE_CACHE_SLOTS; i++) {
    if (osmTileCache[i].pngBuf) {
      osmFreeBuf(osmTileCache[i].pngBuf);
      osmTileCache[i].pngBuf = nullptr;
    }
    osmTileCache[i].valid = false;
    osmTileCache[i].pngLen = 0;
  }
}

static OsmCachedTile* osmCacheFind(uint8_t z, int32_t x, int32_t y) {
  uint32_t now = millis();
  for (uint8_t i = 0; i < OSM_TILE_CACHE_SLOTS; i++) {
    OsmCachedTile& slot = osmTileCache[i];
    if (slot.valid && slot.pngBuf && slot.z == z && slot.x == x && slot.y == y) {
      if ((uint32_t)(now - slot.cachedMs) < slot.ttlMs) {
        slot.useSeq = ++osmTileCacheSeq;
        return &slot;
      }
      // Expired slot: release PSRAM memory
      osmFreeBuf(slot.pngBuf);
      slot.pngBuf = nullptr;
      slot.valid = false;
      slot.pngLen = 0;
    }
  }
  return nullptr;
}

// Takes ownership of pngBuf (allocated in PSRAM) on success
static void osmCachePut(uint8_t z, int32_t x, int32_t y, uint8_t* pngBuf, size_t pngLen, uint32_t ttlSec) {
  if (!pngBuf || pngLen == 0) return;
  if (ttlSec < OSM_TILE_MIN_TTL_SEC) ttlSec = OSM_TILE_MIN_TTL_SEC;
  if (ttlSec > 86400UL) ttlSec = 86400UL;

  uint8_t target = 0;
  uint32_t oldestSeq = 0xFFFFFFFFUL;
  for (uint8_t i = 0; i < OSM_TILE_CACHE_SLOTS; i++) {
    if (!osmTileCache[i].valid) {
      target = i;
      break;
    }
    if (osmTileCache[i].z == z && osmTileCache[i].x == x && osmTileCache[i].y == y) {
      target = i;
      break;
    }
    if (osmTileCache[i].useSeq < oldestSeq) {
      oldestSeq = osmTileCache[i].useSeq;
      target = i;
    }
  }

  if (osmTileCache[target].pngBuf) {
    osmFreeBuf(osmTileCache[target].pngBuf);
  }
  osmTileCache[target].valid    = true;
  osmTileCache[target].z        = z;
  osmTileCache[target].x        = x;
  osmTileCache[target].y        = y;
  osmTileCache[target].pngBuf   = pngBuf;
  osmTileCache[target].pngLen   = pngLen;
  osmTileCache[target].cachedMs = millis();
  osmTileCache[target].ttlMs    = ttlSec * 1000UL;
  osmTileCache[target].useSeq   = ++osmTileCacheSeq;
}

// Release all PSRAM buffers (sprite + tile cache) used by OpenStreetMap when exiting the app
void freeOsmPsram() {
  if (osmSpriteReady) {
    osmMapSprite.deleteSprite();
    osmSpriteReady = false;
  }
  freeOsmTileCache();
  osmHasMap = false;
  osmPeakPsramBytes = 0;
}

// Lazily create 240x168 16-bit RGB565 map sprite in PSRAM (~80.6 KB)
bool ensureOsmSpriteInPsram() {
  if (osmSpriteReady) return true;
  osmMapSprite.setColorDepth(16);
  if (psramFound()) {
    osmMapSprite.setPsram(true);
  }
  if (osmMapSprite.createSprite(OSM_MAP_W, OSM_MAP_H) != NULL) {
    osmSpriteReady = true;
    return true;
  }
  return false;
}

// Load OpenStreetMap zoom & refresh interval settings from NVS Flash
void loadOsmSettingsFromPrefs() {
  uint8_t z = settingsPrefs.getUChar("osm_zoom", OSM_ZOOM_DEFAULT);
  if (z < OSM_ZOOM_MIN || z > OSM_ZOOM_MAX) z = OSM_ZOOM_DEFAULT;
  osmZoom = z;
  uint8_t r = settingsPrefs.getUChar("osm_rfr", 2);
  osmRefreshIdx = (r < OSM_REFRESH_OPT_COUNT) ? r : 2;
}

// Save OpenStreetMap zoom & refresh interval settings to NVS Flash
void saveOsmSettingsToFlash() {
  if (!settingsPrefs.begin("watch_cfg", false)) return;
  settingsPrefs.putUChar("osm_zoom", osmZoom);
  settingsPrefs.putUChar("osm_rfr", osmRefreshIdx);
  settingsPrefs.end();
}

// Clamp latitude to Web Mercator valid range [-85.0511, 85.0511]
static double osmClampLat(double lat) {
  if (lat > 85.05112878) return 85.05112878;
  if (lat < -85.05112878) return -85.05112878;
  return lat;
}

// Wrap longitude to [-180.0, 180.0)
static double osmWrapLon(double lon) {
  while (lon >= 180.0) lon -= 360.0;
  while (lon < -180.0) lon += 360.0;
  return lon;
}

// Convert WGS84 (lat, lon) to continuous Web Mercator slippy-map tile coordinates (fx, fy)
static void osmLatLonToTileF(double lat, double lon, uint8_t zoom, double* outFx, double* outFy) {
  double clampedLat = osmClampLat(lat);
  double wrappedLon = osmWrapLon(lon);
  double n = (double)(1UL << zoom);
  double latRad = clampedLat * DEG_TO_RAD;
  double fx = (wrappedLon + 180.0) / 360.0 * n;
  double fy = (1.0 - log(tan(latRad) + 1.0 / cos(latRad)) / M_PI) * 0.5 * n;
  if (outFx) *outFx = fx;
  if (outFy) *outFy = fy;
}

// Convert continuous Web Mercator tile coordinates (fx, fy) back to WGS84 (lat, lon)
static void osmTileFToLatLon(double fx, double fy, uint8_t zoom, double* outLat, double* outLon) {
  double n = (double)(1UL << zoom);
  double lon = fx / n * 360.0 - 180.0;
  double mercN = M_PI * (1.0 - 2.0 * fy / n);
  double lat = atan(sinh(mercN)) * RAD_TO_DEG;
  if (outLat) *outLat = osmClampLat(lat);
  if (outLon) *outLon = osmWrapLon(lon);
}

// Parse max-age=<seconds> from HTTP Cache-Control header
static uint32_t osmParseCacheMaxAge(const String& cc) {
  if (cc.length() == 0) return OSM_TILE_DEF_TTL_SEC;
  int idx = cc.indexOf("max-age=");
  if (idx < 0) return OSM_TILE_DEF_TTL_SEC;
  long val = cc.substring(idx + 8).toInt();
  if (val < (long)OSM_TILE_MIN_TTL_SEC) return OSM_TILE_MIN_TTL_SEC;
  if (val > 86400L) return 86400UL;
  return (uint32_t)val;
}

// Stream an HTTPS resource directly into a PSRAM buffer with a single policy-compliant User-Agent.
// IMPORTANT (OSM Tile Usage Policy):
//   - Send ONE unique User-Agent via http.setUserAgent() ONLY (never duplicate via addHeader)
//   - NEVER send a spoofed "Referer: https://openstreetmap.org/" header (triggers x-blocked)
//   - NEVER send "Cache-Control: no-cache"
static bool osmHttpsDownloadToPsram(const char* url, uint8_t** outBuf, size_t* outLen,
                                    size_t maxBytes, const char* acceptHdr, int* outCode,
                                    bool* outBlocked, uint32_t* outTtlSec) {
  *outBuf = nullptr;
  *outLen = 0;
  if (outCode) *outCode = 0;
  if (outBlocked) *outBlocked = false;
  if (outTtlSec) *outTtlSec = OSM_TILE_DEF_TTL_SEC;
  if (WiFi.status() != WL_CONNECTED) return false;

  WiFiClientSecure client;
  client.setInsecure();
  client.setTimeout(12);

  HTTPClient http;
  http.setConnectTimeout(10000);
  http.setTimeout(12000);
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  if (!http.begin(client, url)) {
    return false;
  }
  // Set single custom User-Agent (replaces ESP32HTTPClient default without duplicating header)
  http.setUserAgent(OSM_CUSTOM_USER_AGENT);
  http.addHeader("Accept", acceptHdr);
  http.addHeader("Accept-Encoding", "identity");

  const char* collectKeys[2] = { "x-blocked", "cache-control" };
  http.collectHeaders(collectKeys, 2);

  int code = http.GET();
  if (outCode) *outCode = code;
  if (http.hasHeader("x-blocked")) {
    if (outBlocked) *outBlocked = true;
    http.end();
    return false;
  }
  if (code != HTTP_CODE_OK) {
    http.end();
    return false;
  }
  if (outTtlSec && http.hasHeader("cache-control")) {
    *outTtlSec = osmParseCacheMaxAge(http.header("cache-control"));
  }

  int contentLen = http.getSize();
  if (contentLen > (int)maxBytes) {
    http.end();
    return false;
  }

  size_t cap = (contentLen > 0) ? ((size_t)contentLen + 1U) : 8192U;
  if (cap > maxBytes + 1U) cap = maxBytes + 1U;
  uint8_t* buf = osmAllocPsram(cap);
  if (!buf) {
    http.end();
    return false;
  }

  WiFiClient* stream = http.getStreamPtr();
  size_t total = 0;
  uint32_t lastReadMs = millis();

  while (http.connected() && (contentLen < 0 || total < (size_t)contentLen)) {
    size_t avail = (size_t)stream->available();
    if (avail > 0) {
      size_t toRead = (avail > 1024U) ? 1024U : avail;
      if (total + toRead > maxBytes) {
        toRead = maxBytes - total;
      }
      if (toRead == 0) break;

      if (total + toRead + 1U > cap) {
        size_t newCap = cap * 2U;
        if (newCap < total + toRead + 1U) newCap = total + toRead + 1U;
        if (newCap > maxBytes + 1U) newCap = maxBytes + 1U;
        uint8_t* grown = osmReallocPsram(buf, newCap);
        if (!grown) {
          osmFreeBuf(buf);
          http.end();
          return false;
        }
        buf = grown;
        cap = newCap;
      }

      int n = stream->readBytes(buf + total, toRead);
      if (n > 0) {
        total += (size_t)n;
        lastReadMs = millis();
      }
    } else {
      if (millis() - lastReadMs > 8000UL) break;
      delay(4);
    }
  }

  http.end();
  if (total == 0) {
    osmFreeBuf(buf);
    return false;
  }
  buf[total] = '\0';
  *outBuf = buf;
  *outLen = total;
  return true;
}

// Parse JSON string value from PSRAM response buffer
static bool osmExtractJsonStr(const char* key, const char* rangeStart, const char* rangeEnd,
                              char* out, size_t outSize) {
  char pat[32];
  snprintf(pat, sizeof(pat), "\"%s\"", key);
  const char* p = strstr(rangeStart, pat);
  if (!p || p >= rangeEnd) return false;
  p += strlen(pat);
  while (p < rangeEnd && (*p == ' ' || *p == ':' || *p == '\t')) p++;
  if (p >= rangeEnd || *p != '"') return false;
  p++;
  size_t n = 0;
  while (p < rangeEnd && *p != '"' && n + 1 < outSize) {
    out[n++] = *p++;
  }
  out[n] = '\0';
  return (n > 0);
}

// Parse JSON numeric value from PSRAM response buffer
static bool osmExtractJsonDouble(const char* key, const char* rangeStart, const char* rangeEnd,
                                 double* outVal) {
  char pat[32];
  snprintf(pat, sizeof(pat), "\"%s\"", key);
  const char* p = strstr(rangeStart, pat);
  if (!p || p >= rangeEnd) return false;
  p += strlen(pat);
  while (p < rangeEnd && (*p == ' ' || *p == ':' || *p == '\t')) p++;
  if (p >= rangeEnd) return false;
  char numBuf[24];
  size_t n = 0;
  while (p < rangeEnd && n + 1 < sizeof(numBuf) &&
         ((*p >= '0' && *p <= '9') || *p == '-' || *p == '+' || *p == '.')) {
    numBuf[n++] = *p++;
  }
  numBuf[n] = '\0';
  if (n == 0) return false;
  *outVal = strtod(numBuf, nullptr);
  return true;
}

// Resolve current user location identically to Weather:
//   - Auto mode: Wi-Fi IP geolocation (WeatherAPI auto:ip via PSRAM) -> MIA-M10Q GPS -> saved capital
//   - Manual mode: selected capital from WORLD_CAPITALS / EPIC_CAPITAL_COORDS
void resolveOsmCurrentLocation() {
  uint8_t cIdx = (weatherCityIdx < WORLD_CAPITALS_COUNT) ? weatherCityIdx : 0;

  if (!weatherAutoLocate) {
    osmUserLat = (double)EPIC_CAPITAL_COORDS[cIdx].lat;
    osmUserLon = (double)EPIC_CAPITAL_COORDS[cIdx].lon;
    strncpy(osmLocationName, WORLD_CAPITALS[cIdx].name, sizeof(osmLocationName) - 1);
    osmLocationName[sizeof(osmLocationName) - 1] = '\0';
    strncpy(osmLocationSource, "Manual", sizeof(osmLocationSource) - 1);
    osmLocationSource[sizeof(osmLocationSource) - 1] = '\0';
    osmHasUserLoc = true;
    return;
  }

  // 1. Auto-locate via Wi-Fi IP (same WeatherAPI auto:ip endpoint used by Weather)
  if (WiFi.status() == WL_CONNECTED) {
    char url[180];
    snprintf(url, sizeof(url),
             "https://api.weatherapi.com/v1/current.json?key=%s&q=auto:ip&aqi=no",
             WEATHER_API_KEY);
    uint8_t* buf = nullptr;
    size_t len = 0;
    int httpCode = 0;
    if (osmHttpsDownloadToPsram(url, &buf, &len, OSM_JSON_MAX_BYTES, "application/json",
                                &httpCode, nullptr, nullptr) &&
        buf != nullptr && len > 20) {
      const char* s = (const char*)buf;
      const char* e = s + len;
      double lat = 0.0, lon = 0.0;
      if (osmExtractJsonDouble("lat", s, e, &lat) && osmExtractJsonDouble("lon", s, e, &lon)) {
        osmUserLat = osmClampLat(lat);
        osmUserLon = osmWrapLon(lon);
        char cityBuf[24] = "";
        if (osmExtractJsonStr("name", s, e, cityBuf, sizeof(cityBuf))) {
          strncpy(osmLocationName, cityBuf, sizeof(osmLocationName) - 1);
          osmLocationName[sizeof(osmLocationName) - 1] = '\0';
        } else {
          strncpy(osmLocationName, "Wi-Fi IP", sizeof(osmLocationName) - 1);
          osmLocationName[sizeof(osmLocationName) - 1] = '\0';
        }
        strncpy(osmLocationSource, "Wi-Fi", sizeof(osmLocationSource) - 1);
        osmLocationSource[sizeof(osmLocationSource) - 1] = '\0';
        osmHasUserLoc = true;
        osmFreeBuf(buf);
        return;
      }
    }
    if (buf) osmFreeBuf(buf);
  }

  // 2. Fallback to MIA-M10Q GPS coordinates when valid fix is available
  if (gps.location.isValid()) {
    osmUserLat = osmClampLat(gps.location.lat());
    osmUserLon = osmWrapLon(gps.location.lng());
    strncpy(osmLocationName, "GPS Fix", sizeof(osmLocationName) - 1);
    osmLocationName[sizeof(osmLocationName) - 1] = '\0';
    strncpy(osmLocationSource, "GPS", sizeof(osmLocationSource) - 1);
    osmLocationSource[sizeof(osmLocationSource) - 1] = '\0';
    osmHasUserLoc = true;
    return;
  }

  // 3. Fallback to saved Weather capital coordinates (default: Moscow)
  osmUserLat = (double)EPIC_CAPITAL_COORDS[cIdx].lat;
  osmUserLon = (double)EPIC_CAPITAL_COORDS[cIdx].lon;
  strncpy(osmLocationName, WORLD_CAPITALS[cIdx].name, sizeof(osmLocationName) - 1);
  osmLocationName[sizeof(osmLocationName) - 1] = '\0';
  strncpy(osmLocationSource, "City", sizeof(osmLocationSource) - 1);
  osmLocationSource[sizeof(osmLocationSource) - 1] = '\0';
  osmHasUserLoc = true;
}

// Request deferred OpenStreetMap tile fetch (runs in loop() after rendering Loading state)
void requestOsmFetch(bool reLocate) {
  stopTouchVibrationNow();
  if (reLocate) {
    osmNeedLocate = true;
  }
  if (!settingWifiEnabled || WiFi.status() != WL_CONNECTED) {
    osmLoading = false;
    osmFetchPending = false;
    snprintf(osmErrorMsg, sizeof(osmErrorMsg),
             settingWifiEnabled ? "Wi-Fi not connected" : "Wi-Fi disabled");
    return;
  }
  osmLoading = true;
  osmFetchPending = true;
  osmErrorMsg[0] = '\0';
}

// Enter OpenStreetMap app from Main Menu or Start Application
void enterOpenStreetMapScreen() {
  stopTouchVibrationNow();
  osmNeedLocate = true;
  osmLastFetchMs = millis();
  currentScreen = SCREEN_OPENSTREETMAP;
  requestOsmFetch(true);
}

// Pan map center Left (-1,0), Right (+1,0), Up (0,-1), Down (0,+1)
void osmPanBy(int8_t dxStep, int8_t dyStep) {
  double fx = 0.0, fy = 0.0;
  osmLatLonToTileF(osmCenterLat, osmCenterLon, osmZoom, &fx, &fy);
  double n = (double)(1UL << osmZoom);
  double stepX = ((double)OSM_MAP_W * 0.45) / (double)OSM_TILE_SIZE;
  double stepY = ((double)OSM_MAP_H * 0.45) / (double)OSM_TILE_SIZE;
  fx += (double)dxStep * stepX;
  fy += (double)dyStep * stepY;
  while (fx < 0.0) fx += n;
  while (fx >= n) fx -= n;
  if (fy < 0.02) fy = 0.02;
  if (fy > n - 0.02) fy = n - 0.02;
  osmTileFToLatLon(fx, fy, osmZoom, &osmCenterLat, &osmCenterLon);
  requestOsmFetch(false);
}

// Step OSM zoom level (-1 or +1), persist to Flash, and re-fetch map tiles
void osmStepZoom(int8_t delta) {
  int16_t nextZ = (int16_t)osmZoom + (int16_t)delta;
  if (nextZ < OSM_ZOOM_MIN) nextZ = OSM_ZOOM_MIN;
  if (nextZ > OSM_ZOOM_MAX) nextZ = OSM_ZOOM_MAX;
  if ((uint8_t)nextZ == osmZoom) return;
  osmZoom = (uint8_t)nextZ;
  saveOsmSettingsToFlash();
  requestOsmFetch(false);
}

// Cycle auto-refresh interval (OFF -> 15s -> 30s -> 60s -> 5m -> OFF) and save to Flash
void osmCycleRefreshInterval() {
  osmRefreshIdx = (uint8_t)((osmRefreshIdx + 1U) % OSM_REFRESH_OPT_COUNT);
  osmLastFetchMs = millis();
  saveOsmSettingsToFlash();
}

// Snap map center back to current location and refresh tiles + geolocation
void osmRecenterToUser() {
  requestOsmFetch(true);
}

// Execute OpenStreetMap HTTPS tile downloads into PSRAM and composite 240x168 map sprite
void fetchOsmMapNow() {
  stopTouchVibrationNow();
  osmFetchPending = false;
  if (currentScreen != SCREEN_OPENSTREETMAP) {
    osmLoading = false;
    return;
  }

  if (!settingWifiEnabled || WiFi.status() != WL_CONNECTED) {
    osmLoading = false;
    snprintf(osmErrorMsg, sizeof(osmErrorMsg),
             settingWifiEnabled ? "Wi-Fi not connected" : "Wi-Fi disabled");
    renderCurrentScreen();
    return;
  }

  // 1. Resolve current location via Weather-compatible Wi-Fi/GPS lookup when requested
  if (osmNeedLocate || !osmHasUserLoc) {
    resolveOsmCurrentLocation();
    osmCenterLat = osmUserLat;
    osmCenterLon = osmUserLon;
    osmNeedLocate = false;
  }

  // 2. Ensure 240x168 RGB565 sprite is allocated in PSRAM
  if (!ensureOsmSpriteInPsram()) {
    osmLoading = false;
    snprintf(osmErrorMsg, sizeof(osmErrorMsg), "PSRAM sprite alloc fail");
    renderCurrentScreen();
    return;
  }

  // 3. Compute covering Web Mercator tiles (1..4 tiles of 256x256 PNG)
  double centerFx = 0.0, centerFy = 0.0;
  osmLatLonToTileF(osmCenterLat, osmCenterLon, osmZoom, &centerFx, &centerFy);
  double worldCx = centerFx * (double)OSM_TILE_SIZE;
  double worldCy = centerFy * (double)OSM_TILE_SIZE;
  double vpLeft  = worldCx - (double)OSM_MAP_W * 0.5;
  double vpTop   = worldCy - (double)OSM_MAP_H * 0.5;

  int32_t txMin = (int32_t)floor(vpLeft / (double)OSM_TILE_SIZE);
  int32_t txMax = (int32_t)floor((vpLeft + (double)(OSM_MAP_W - 1)) / (double)OSM_TILE_SIZE);
  int32_t tyMin = (int32_t)floor(vpTop / (double)OSM_TILE_SIZE);
  int32_t tyMax = (int32_t)floor((vpTop + (double)(OSM_MAP_H - 1)) / (double)OSM_TILE_SIZE);

  int32_t maxTiles = (int32_t)(1UL << osmZoom);
  osmMapSprite.fillScreen(0x18E3); // Soft dark slate base while tiles decode

  uint8_t loaded = 0;
  uint8_t netFetches = 0;
  int lastHttpCode = 0;
  bool anyBlocked = false;
  size_t spriteBytes = (size_t)OSM_MAP_W * (size_t)OSM_MAP_H * 2U;
  osmPeakPsramBytes = spriteBytes + osmTileCacheBytes();

  for (int32_t ty = tyMin; ty <= tyMax; ty++) {
    if (ty < 0 || ty >= maxTiles) continue;
    for (int32_t tx = txMin; tx <= txMax; tx++) {
      int32_t wrappedTx = ((tx % maxTiles) + maxTiles) % maxTiles;
      int32_t drawX = (int32_t)lround((double)tx * (double)OSM_TILE_SIZE - vpLeft);
      int32_t drawY = (int32_t)lround((double)ty * (double)OSM_TILE_SIZE - vpTop);

      // 1. Check PSRAM LRU tile cache first (respects OSM Tile Usage Policy)
      OsmCachedTile* cached = osmCacheFind(osmZoom, wrappedTx, ty);
      if (cached && cached->pngBuf && cached->pngLen >= 64) {
        if (osmMapSprite.drawPng(cached->pngBuf, (uint32_t)cached->pngLen, drawX, drawY)) {
          loaded++;
          continue;
        }
      }

      // 2. Polite pacing between sequential tile HTTP downloads
      if (netFetches > 0) {
        delay(OSM_TILE_PACING_MS);
      }
      netFetches++;

      char tileUrl[128];
      snprintf(tileUrl, sizeof(tileUrl), OSM_TILE_URL_FMT,
               (unsigned)osmZoom, (long)wrappedTx, (long)ty);

      uint8_t* pngBuf = nullptr;
      size_t   pngLen = 0;
      int      httpCode = 0;
      bool     blocked = false;
      uint32_t ttlSec = OSM_TILE_DEF_TTL_SEC;
      bool ok = osmHttpsDownloadToPsram(tileUrl, &pngBuf, &pngLen, OSM_TILE_MAX_BYTES,
                                        "image/png", &httpCode, &blocked, &ttlSec);
      lastHttpCode = httpCode;
      if (blocked) anyBlocked = true;
      if (ok && pngBuf != nullptr && pngLen >= 64) {
        if (osmMapSprite.drawPng(pngBuf, (uint32_t)pngLen, drawX, drawY)) {
          loaded++;
          // Store valid tile in PSRAM LRU cache (takes ownership of pngBuf)
          osmCachePut(osmZoom, wrappedTx, ty, pngBuf, pngLen, ttlSec);
          pngBuf = nullptr;
        }
      }
      if (pngBuf) {
        osmFreeBuf(pngBuf);
      }
      size_t curPsram = spriteBytes + osmTileCacheBytes();
      if (curPsram > osmPeakPsramBytes) {
        osmPeakPsramBytes = curPsram;
      }
    }
  }

  osmTilesLoaded = loaded;
  osmLastFetchMs = millis();
  osmLoading     = false;

  if (loaded == 0) {
    osmHasMap = false;
    if (anyBlocked) {
      snprintf(osmErrorMsg, sizeof(osmErrorMsg), "OSM policy blocked");
    } else {
      snprintf(osmErrorMsg, sizeof(osmErrorMsg), "OSM tile HTTP %d", lastHttpCode);
    }
  } else {
    osmHasMap = true;
    osmErrorMsg[0] = '\0';
  }
  renderCurrentScreen();
}

// Project a WGS84 point onto OpenStreetMap screen coordinates
static bool osmProjectPointToScreen(double lat, double lon, int16_t* outX, int16_t* outY) {
  double cFx = 0.0, cFy = 0.0;
  double pFx = 0.0, pFy = 0.0;
  osmLatLonToTileF(osmCenterLat, osmCenterLon, osmZoom, &cFx, &cFy);
  osmLatLonToTileF(lat, lon, osmZoom, &pFx, &pFy);

  double n = (double)(1UL << osmZoom);
  double dxTiles = pFx - cFx;
  if (dxTiles > n * 0.5) dxTiles -= n;
  if (dxTiles < -n * 0.5) dxTiles += n;
  double dyTiles = pFy - cFy;

  int32_t sx = (int32_t)lround((double)OSM_MAP_W * 0.5 + dxTiles * (double)OSM_TILE_SIZE);
  int32_t sy = (int32_t)OSM_MAP_Y + (int32_t)lround((double)OSM_MAP_H * 0.5 + dyTiles * (double)OSM_TILE_SIZE);

  if (outX) *outX = (int16_t)sx;
  if (outY) *outY = (int16_t)sy;
  return (sx >= OSM_MAP_X + 4 && sx <= OSM_MAP_X + OSM_MAP_W - 4 &&
          sy >= OSM_MAP_Y + 4 && sy <= OSM_MAP_Y + OSM_MAP_H - 18);
}

// Draw OpenStreetMap screen (top bar + PSRAM map + current location dot + pan/zoom/refresh controls)
void drawOpenStreetMapScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();
  drawTopRightModeBadge("LOC", COLOR_GREEN);

  // 1. Map viewport (240x168 at y=28..195)
  if (osmHasMap && osmSpriteReady) {
    osmMapSprite.pushSprite(&canvas, OSM_MAP_X, OSM_MAP_Y);
  } else if (osmLoading) {
    canvas.fillRect(OSM_MAP_X, OSM_MAP_Y, OSM_MAP_W, OSM_MAP_H, 0x0882);
    canvas.fillRoundRect(20, 62, 200, 96, 8, COLOR_HEX_FILL);
    canvas.drawRoundRect(20, 62, 200, 96, 8, COLOR_ACCENT);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
    canvas.drawString("Loading OSM map...", 120, 92);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
    canvas.drawString("tile.openstreetmap.org", 120, 118);
    char sub[36];
    snprintf(sub, sizeof(sub), "Zoom Z%u | PSRAM buffer", (unsigned)osmZoom);
    canvas.drawString(sub, 120, 136);
  } else {
    canvas.fillRect(OSM_MAP_X, OSM_MAP_Y, OSM_MAP_W, OSM_MAP_H, 0x0882);
    canvas.fillRoundRect(18, 56, 204, 112, 8, COLOR_HEX_FILL);
    canvas.drawRoundRect(18, 56, 204, 112, 8, COLOR_WARN);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_WARN, COLOR_HEX_FILL);
    canvas.drawString("OpenStreetMap", 120, 80);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
    canvas.drawString(osmErrorMsg[0] ? osmErrorMsg : "Tap map to load", 120, 106);
    canvas.fillRoundRect(74, 126, 92, 28, 6, COLOR_HEX_ACTIVE);
    canvas.drawRoundRect(74, 126, 92, 28, 6, COLOR_ACCENT);
    canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_ACTIVE);
    canvas.drawString("RETRY", 120, 140);
  }

  // 2. Subtle center crosshair & required OSM attribution badge
  if (osmHasMap) {
    int16_t cx = OSM_MAP_X + OSM_MAP_W / 2;
    int16_t cy = OSM_MAP_Y + OSM_MAP_H / 2;
    canvas.drawFastHLine(cx - 5, cy, 11, 0x2104);
    canvas.drawFastVLine(cx, cy - 5, 11, 0x2104);

    canvas.fillRect(184, 29, 55, 11, 0x10A2);
    canvas.setFont(&fonts::Font0);
    canvas.setTextDatum(middle_right);
    canvas.setTextColor(COLOR_SUBTEXT, 0x10A2);
    canvas.drawString("(c) OSM", 237, 35);
  }

  // 3. Plot current user location dot on the map (or edge pointer if panned off-screen)
  if (osmHasMap && osmHasUserLoc) {
    int16_t ux = 0, uy = 0;
    bool inView = osmProjectPointToScreen(osmUserLat, osmUserLon, &ux, &uy);
    if (inView) {
      // Pulsing outer ring + white halo + bright red core dot
      bool pulse = ((millis() / 600UL) & 1UL) != 0;
      canvas.drawCircle(ux, uy, pulse ? 9 : 7, 0x05BF);
      canvas.fillCircle(ux, uy, 6, TFT_WHITE);
      canvas.fillCircle(ux, uy, 4, COLOR_RED);
      canvas.drawPixel(ux - 1, uy - 1, TFT_WHITE);
    } else {
      // Clamp directional dot to viewport edge so user can pan back to their location
      int16_t ex = ux;
      int16_t ey = uy;
      if (ex < OSM_MAP_X + 7) ex = OSM_MAP_X + 7;
      if (ex > OSM_MAP_X + OSM_MAP_W - 7) ex = OSM_MAP_X + OSM_MAP_W - 7;
      if (ey < OSM_MAP_Y + 7) ey = OSM_MAP_Y + 7;
      if (ey > OSM_MAP_Y + OSM_MAP_H - 22) ey = OSM_MAP_Y + OSM_MAP_H - 22;
      canvas.fillCircle(ex, ey, 5, TFT_WHITE);
      canvas.fillCircle(ex, ey, 3, COLOR_WARN);
    }
  }

  // 4. Compact telemetry bar at bottom of map viewport (y=180..195)
  canvas.fillRect(0, 180, 240, 16, 0x10A2);
  canvas.drawFastHLine(0, 180, 240, COLOR_HEX_BORDER);
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(middle_left);
  canvas.setTextColor(COLOR_ACCENT, 0x10A2);
  char infoLeft[32];
  snprintf(infoLeft, sizeof(infoLeft), "Z%u %.3f,%.3f",
           (unsigned)osmZoom, osmCenterLat, osmCenterLon);
  canvas.drawString(infoLeft, 4, 188);

  canvas.setTextDatum(middle_right);
  canvas.setTextColor(osmLoading ? COLOR_WARN : COLOR_GREEN, 0x10A2);
  char infoRight[24];
  if (osmLoading) {
    snprintf(infoRight, sizeof(infoRight), "SYNC...");
  } else {
    snprintf(infoRight, sizeof(infoRight), "%s %uKB",
             osmLocationSource, (unsigned)((osmPeakPsramBytes + 1023U) / 1024U));
  }
  canvas.drawString(infoRight, 236, 188);

  // 5. Bottom Control Dock (y=196..239): Pan (< ^ v >), Zoom (- +), Refresh Interval
  canvas.fillRect(0, 196, 240, 44, COLOR_TOPBAR);
  canvas.drawFastHLine(0, 196, 240, COLOR_HEX_BORDER);

  // Pan Left (<): x=4..35, y=200..235
  canvas.fillRoundRect(4, 200, 32, 36, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(4, 200, 32, 36, 5, COLOR_ACCENT);
  canvas.fillTriangle(12, 218, 26, 210, 26, 226, COLOR_ACCENT);

  // Pan Up (^): x=38..69, y=200..235
  canvas.fillRoundRect(38, 200, 32, 36, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(38, 200, 32, 36, 5, COLOR_ACCENT);
  canvas.fillTriangle(54, 210, 46, 225, 62, 225, COLOR_ACCENT);

  // Pan Down (v): x=72..103, y=200..235
  canvas.fillRoundRect(72, 200, 32, 36, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(72, 200, 32, 36, 5, COLOR_ACCENT);
  canvas.fillTriangle(88, 226, 80, 211, 96, 211, COLOR_ACCENT);

  // Pan Right (>): x=106..137, y=200..235
  canvas.fillRoundRect(106, 200, 32, 36, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(106, 200, 32, 36, 5, COLOR_ACCENT);
  canvas.fillTriangle(130, 218, 116, 210, 116, 226, COLOR_ACCENT);

  // Zoom Out (-): x=142..169, y=200..235
  uint16_t zmOutCol = (osmZoom > OSM_ZOOM_MIN) ? COLOR_WARN : COLOR_SUBTEXT;
  canvas.fillRoundRect(142, 200, 28, 36, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(142, 200, 28, 36, 5, zmOutCol);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(zmOutCol, COLOR_HEX_FILL);
  canvas.drawString("-", 156, 218);

  // Zoom In (+): x=172..199, y=200..235
  uint16_t zmInCol = (osmZoom < OSM_ZOOM_MAX) ? COLOR_GREEN : COLOR_SUBTEXT;
  canvas.fillRoundRect(172, 200, 28, 36, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(172, 200, 28, 36, 5, zmInCol);
  canvas.setTextColor(zmInCol, COLOR_HEX_FILL);
  canvas.drawString("+", 186, 218);

  // Refresh Interval selector: x=203..236, y=200..235
  uint8_t rIdx = (osmRefreshIdx < OSM_REFRESH_OPT_COUNT) ? osmRefreshIdx : 0;
  uint16_t rfrCol = (OSM_REFRESH_INTERVALS_SEC[rIdx] > 0) ? COLOR_ACCENT : COLOR_SUBTEXT;
  canvas.fillRoundRect(203, 200, 34, 36, 5, COLOR_HEX_ACTIVE);
  canvas.drawRoundRect(203, 200, 34, 36, 5, rfrCol);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_ACTIVE);
  canvas.drawString("UPD", 220, 210);
  canvas.setTextColor(rfrCol, COLOR_HEX_ACTIVE);
  canvas.drawString(OSM_REFRESH_LABELS[rIdx], 220, 225);
}

// Handle touch input on OpenStreetMap screen
void handleOpenStreetMapScreenTap(int16_t x, int16_t y) {
  // Top-left X: free PSRAM buffers and return to Main Menu Page 8
  if (x <= 42 && y <= 32) {
    osmFetchPending = false;
    osmLoading = false;
    freeOsmPsram();
    mainMenuPage = 7;
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }

  // Top-right LOC: re-center on current location & refresh immediately
  if (x >= 198 && y <= 32) {
    osmRecenterToUser();
    renderCurrentScreen();
    return;
  }

  // Bottom Control Dock (y >= 196)
  if (y >= 196) {
    if (x >= 2 && x <= 36) {
      osmPanBy(-1, 0); // Left
    } else if (x >= 37 && x <= 70) {
      osmPanBy(0, -1); // Up
    } else if (x >= 71 && x <= 104) {
      osmPanBy(0, 1);  // Down
    } else if (x >= 105 && x <= 139) {
      osmPanBy(1, 0);  // Right
    } else if (x >= 140 && x <= 170) {
      osmStepZoom(-1); // Zoom out
    } else if (x >= 171 && x <= 201) {
      osmStepZoom(1);  // Zoom in
    } else if (x >= 202) {
      osmCycleRefreshInterval(); // Refresh interval
    }
    renderCurrentScreen();
    return;
  }

  // Tap on map area when error / empty -> retry download
  if (!osmHasMap && !osmLoading && y >= OSM_MAP_Y && y < 196) {
    requestOsmFetch(true);
    renderCurrentScreen();
  }
}

// Periodic scheduler called from loop(): executes deferred tile fetch & auto-refresh interval
void updateOpenStreetMap() {
  if (currentScreen != SCREEN_OPENSTREETMAP) return;

  if (osmFetchPending) {
    fetchOsmMapNow();
    return;
  }

  uint8_t rIdx = (osmRefreshIdx < OSM_REFRESH_OPT_COUNT) ? osmRefreshIdx : 0;
  uint16_t intervalSec = OSM_REFRESH_INTERVALS_SEC[rIdx];
  if (intervalSec > 0 && !osmLoading && blState != BL_STATE_OFF && settingWifiEnabled &&
      WiFi.status() == WL_CONNECTED) {
    uint32_t now = millis();
    if (now - osmLastFetchMs >= (uint32_t)intervalSec * 1000UL) {
      osmLastFetchMs = now;
      requestOsmFetch(true);
      renderCurrentScreen();
    }
  }
}
