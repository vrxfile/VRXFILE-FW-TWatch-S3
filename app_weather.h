#ifndef APP_WEATHER_H
#define APP_WEATHER_H

// ============================================================================
// WEATHER MODULE (SCREEN_WEATHER)
// Extracted from VRXFILE-FW-TWatch-S3.ino: ESP32-S3 PSRAM streaming HTTPS
// loader & zero-copy C-string JSON parser for WeatherAPI forecast.json
// (current weather, 7-day forecast, astronomy, 53 world capitals), condition &
// moon icons, UI rendering, and touch handler.
// ============================================================================

#include <esp_heap_caps.h>

// Allocate buffer preferring external ESP32-S3 PSRAM so internal DRAM is never exhausted
static void* weatherAllocPsram(size_t bytes) {
  if (bytes == 0) return nullptr;
  if (psramFound()) {
    void* p = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (p != nullptr) {
      weatherUsedPsram = true;
      return p;
    }
  }
  weatherUsedPsram = false;
  return heap_caps_malloc(bytes, MALLOC_CAP_8BIT);
}

// Release PSRAM payload buffer used during WeatherAPI file download & parsing
void weatherFreePsramBuffers() {
  if (weatherPsramJsonBuf != nullptr) {
    heap_caps_free(weatherPsramJsonBuf);
    weatherPsramJsonBuf = nullptr;
    weatherPsramJsonCap = 0;
  }
}

// Stream HTTPS response body directly into PSRAM buffer (zero internal SRAM String allocation)
static bool weatherHttpsGetToPsram(const char* url, size_t maxBytes, size_t* outLen, int* outCode) {
  if (outLen) *outLen = 0;
  if (outCode) *outCode = 0;
  if (!url || WiFi.status() != WL_CONNECTED) return false;
  if (maxBytes < 1024U) maxBytes = 1024U;

  // Ensure PSRAM buffer of requested capacity (+1 NUL terminator)
  if (weatherPsramJsonBuf == nullptr || weatherPsramJsonCap < (maxBytes + 1U)) {
    weatherFreePsramBuffers();
    weatherPsramJsonBuf = (char*)weatherAllocPsram(maxBytes + 1U);
    if (weatherPsramJsonBuf == nullptr) return false;
    weatherPsramJsonCap = maxBytes + 1U;
  }
  weatherPsramJsonBuf[0] = '\0';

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
  uint8_t chunk[512];
  uint32_t lastDataMs = millis();

  while (http.connected() || stream->available() > 0) {
    int avail = stream->available();
    if (avail > 0) {
      size_t remain = maxBytes - totalRead;
      if (remain == 0) break;
      size_t toRead = (size_t)avail;
      if (toRead > sizeof(chunk)) toRead = sizeof(chunk);
      if (toRead > remain) toRead = remain;

      int got = stream->readBytes(chunk, toRead);
      if (got > 0) {
        memcpy(weatherPsramJsonBuf + totalRead, chunk, (size_t)got);
        totalRead += (size_t)got;
        lastDataMs = millis();
      }
    } else {
      if ((uint32_t)(millis() - lastDataMs) > 4000UL) break;
      delay(4);
    }
  }

  weatherPsramJsonBuf[totalRead] = '\0';
  weatherPsramLastBytes = totalRead;

  http.end();
  client.stop();

  if (outLen) *outLen = totalRead;
  return (totalRead > 0);
}

// Find substring within bounded slice [fromPos, limitPos) of PSRAM JSON buffer
static int weatherFindTokenInPsram(const char* buf, size_t bufLen, const char* needle, int fromPos, int limitPos) {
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
static bool weatherJsonExtractString(const char* buf, size_t bufLen, const char* key,
                                     int fromPos, int limitPos, char* outBuf, size_t outSize, int* nextPos) {
  if (!buf || !key || !outBuf || outSize == 0) return false;
  char pat[40];
  snprintf(pat, sizeof(pat), "\"%s\"", key);
  int idx = weatherFindTokenInPsram(buf, bufLen, pat, fromPos, limitPos);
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
static bool weatherJsonExtractFloat(const char* buf, size_t bufLen, const char* key,
                                    int fromPos, int limitPos, float* outVal, int* nextPos) {
  if (!buf || !key) return false;
  char pat[40];
  snprintf(pat, sizeof(pat), "\"%s\"", key);
  int idx = weatherFindTokenInPsram(buf, bufLen, pat, fromPos, limitPos);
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

// Parse WeatherAPI forecast.json response directly from PSRAM buffer (current + astro + up to 7 forecast days)
bool parseWeatherApiResponsePsram(const char* body, size_t bodyLen, const char* sourceTag) {
  if (!body || bodyLen == 0) return false;

  int locPos = weatherFindTokenInPsram(body, bodyLen, "\"location\"", 0, (int)bodyLen);
  int curPos = weatherFindTokenInPsram(body, bodyLen, "\"current\"", 0, (int)bodyLen);
  if (locPos < 0 || curPos < 0) return false;

  char tmp[32];
  if (weatherJsonExtractString(body, bodyLen, "name", locPos, curPos, tmp, sizeof(tmp), nullptr)) {
    strncpy(weatherData.city, tmp, sizeof(weatherData.city) - 1);
    weatherData.city[sizeof(weatherData.city) - 1] = '\0';
  }
  if (weatherJsonExtractString(body, bodyLen, "country", locPos, curPos, tmp, sizeof(tmp), nullptr)) {
    strncpy(weatherData.country, tmp, sizeof(weatherData.country) - 1);
    weatherData.country[sizeof(weatherData.country) - 1] = '\0';
  }
  strncpy(weatherData.sourceLabel, sourceTag, sizeof(weatherData.sourceLabel) - 1);
  weatherData.sourceLabel[sizeof(weatherData.sourceLabel) - 1] = '\0';

  int fcstPos = weatherFindTokenInPsram(body, bodyLen, "\"forecast\"", curPos, (int)bodyLen);
  int curEnd  = (fcstPos > curPos) ? fcstPos : (int)bodyLen;

  float fval = 0.0f;
  if (weatherJsonExtractFloat(body, bodyLen, "temp_c", curPos, curEnd, &fval, nullptr)) weatherData.tempC = fval;
  if (weatherJsonExtractFloat(body, bodyLen, "feelslike_c", curPos, curEnd, &fval, nullptr)) weatherData.feelsLikeC = fval;
  if (weatherJsonExtractFloat(body, bodyLen, "humidity", curPos, curEnd, &fval, nullptr)) weatherData.humidity = (uint8_t)constrain((int)fval, 0, 100);
  if (weatherJsonExtractFloat(body, bodyLen, "wind_kph", curPos, curEnd, &fval, nullptr)) weatherData.windKph = fval;
  if (weatherJsonExtractFloat(body, bodyLen, "pressure_mb", curPos, curEnd, &fval, nullptr)) weatherData.pressureMb = fval;
  if (weatherJsonExtractFloat(body, bodyLen, "is_day", curPos, curEnd, &fval, nullptr)) weatherData.isDay = (fval >= 0.5f);

  int condPos = weatherFindTokenInPsram(body, bodyLen, "\"condition\"", curPos, curEnd);
  if (condPos > curPos && condPos < curEnd) {
    if (weatherJsonExtractString(body, bodyLen, "text", condPos, curEnd, tmp, sizeof(tmp), nullptr)) {
      strncpy(weatherData.conditionText, tmp, sizeof(weatherData.conditionText) - 1);
      weatherData.conditionText[sizeof(weatherData.conditionText) - 1] = '\0';
    }
    if (weatherJsonExtractFloat(body, bodyLen, "code", condPos, curEnd, &fval, nullptr)) {
      weatherData.conditionCode = (uint16_t)fval;
    }
  }

  weatherForecastCount = 0;
  if (fcstPos > 0) {
    int scanPos = weatherFindTokenInPsram(body, bodyLen, "\"forecastday\"", fcstPos, (int)bodyLen);
    while (scanPos > 0 && weatherForecastCount < WEATHER_FORECAST_MAX) {
      int datePos = weatherFindTokenInPsram(body, bodyLen, "\"date\"", scanPos, (int)bodyLen);
      if (datePos < 0) break;
      int nextDatePos = weatherFindTokenInPsram(body, bodyLen, "\"date\"", datePos + 10, (int)bodyLen);
      int dayEnd = (nextDatePos > datePos) ? nextDatePos : (int)bodyLen;

      WeatherForecastDay& d = weatherForecast[weatherForecastCount];
      memset(&d, 0, sizeof(d));
      weatherJsonExtractString(body, bodyLen, "date", datePos, dayEnd, d.date, sizeof(d.date), nullptr);

      int dayBlock = weatherFindTokenInPsram(body, bodyLen, "\"day\"", datePos, dayEnd);
      int astroBlock = weatherFindTokenInPsram(body, bodyLen, "\"astro\"", datePos, dayEnd);
      int dayBlockEnd = (astroBlock > dayBlock && astroBlock < dayEnd) ? astroBlock : dayEnd;

      if (dayBlock > 0 && dayBlock < dayEnd) {
        if (weatherJsonExtractFloat(body, bodyLen, "maxtemp_c", dayBlock, dayBlockEnd, &fval, nullptr)) d.maxTempC = fval;
        if (weatherJsonExtractFloat(body, bodyLen, "mintemp_c", dayBlock, dayBlockEnd, &fval, nullptr)) d.minTempC = fval;
        if (weatherJsonExtractFloat(body, bodyLen, "daily_chance_of_rain", dayBlock, dayBlockEnd, &fval, nullptr)) {
          d.chanceOfRain = (uint8_t)constrain((int)fval, 0, 100);
        }
        int dCond = weatherFindTokenInPsram(body, bodyLen, "\"condition\"", dayBlock, dayBlockEnd);
        if (dCond > dayBlock && dCond < dayBlockEnd) {
          weatherJsonExtractString(body, bodyLen, "text", dCond, dayBlockEnd, d.conditionText, sizeof(d.conditionText), nullptr);
          if (weatherJsonExtractFloat(body, bodyLen, "code", dCond, dayBlockEnd, &fval, nullptr)) {
            d.conditionCode = (uint16_t)fval;
          }
        }
      }

      // Take astronomy data (sunrise, sunset, moon phase) from first forecast day (today)
      if (weatherForecastCount == 0 && astroBlock > 0 && astroBlock < dayEnd) {
        weatherJsonExtractString(body, bodyLen, "sunrise", astroBlock, dayEnd, weatherData.sunrise, sizeof(weatherData.sunrise), nullptr);
        weatherJsonExtractString(body, bodyLen, "sunset", astroBlock, dayEnd, weatherData.sunset, sizeof(weatherData.sunset), nullptr);
        weatherJsonExtractString(body, bodyLen, "moon_phase", astroBlock, dayEnd, weatherData.moonPhase, sizeof(weatherData.moonPhase), nullptr);
        if (weatherJsonExtractFloat(body, bodyLen, "moon_illumination", astroBlock, dayEnd, &fval, nullptr)) {
          weatherData.moonIllum = (uint8_t)constrain((int)fval, 0, 100);
        }
      }

      weatherForecastCount++;
      scanPos = (nextDatePos > 0) ? nextDatePos : -1;
    }
  }

  weatherData.valid = true;
  weatherData.errorMsg[0] = '\0';
  return true;
}

// Compatibility wrapper accepting String (delegates to PSRAM C-string parser)
bool parseWeatherApiResponse(const String& body, const char* sourceTag) {
  return parseWeatherApiResponsePsram(body.c_str(), body.length(), sourceTag);
}

// Request weather update (deferred execution in loop after rendering Loading screen)
void requestWeatherFetch() {
  stopTouchVibrationNow();
  if (WiFi.status() != WL_CONNECTED) {
    weatherData.valid = false;
    snprintf(weatherData.errorMsg, sizeof(weatherData.errorMsg), "Wi-Fi not connected");
    weatherView = WEATHER_VIEW_ERROR;
    weatherFetchPending = false;
    return;
  }
  weatherView = WEATHER_VIEW_LOADING;
  weatherFetchPending = true;
}

// Execute WeatherAPI HTTPS request into PSRAM with priority: Manual -> Auto Wi-Fi (auto:ip) -> GPS fallback
void fetchWeatherDataNow() {
  stopTouchVibrationNow();
  weatherFetchPending = false;
  if (currentScreen != SCREEN_WEATHER) {
    weatherFreePsramBuffers();
    return;
  }

  if (!settingWifiEnabled || WiFi.status() != WL_CONNECTED) {
    weatherFreePsramBuffers();
    weatherData.valid = false;
    snprintf(weatherData.errorMsg, sizeof(weatherData.errorMsg),
             settingWifiEnabled ? "Wi-Fi not connected" : "Wi-Fi disabled");
    weatherView = WEATHER_VIEW_ERROR;
    renderCurrentScreen();
    return;
  }

  size_t payloadLen = 0;
  int httpCode = 0;
  char url[220];
  bool ok = false;

  if (weatherAutoLocate) {
    // Auto-locate via Wi-Fi (auto:ip) and fetch 7-day forecast (without hourly blocks hour=25) into PSRAM
    snprintf(url, sizeof(url),
             "https://api.weatherapi.com/v1/forecast.json?key=%s&q=auto:ip&days=7&hour=25&aqi=no&alerts=no",
             WEATHER_API_KEY);
    if (weatherHttpsGetToPsram(url, WEATHER_PSRAM_JSON_MAX, &payloadLen, &httpCode)) {
      ok = parseWeatherApiResponsePsram(weatherPsramJsonBuf, payloadLen, "Wi-Fi");
    }

    // If Wi-Fi auto-location fails, fall back to GPS coordinates
    if (!ok && gps.location.isValid()) {
      snprintf(url, sizeof(url),
               "https://api.weatherapi.com/v1/forecast.json?key=%s&q=%.4f,%.4f&days=7&hour=25&aqi=no&alerts=no",
               WEATHER_API_KEY, gps.location.lat(), gps.location.lng());
      if (weatherHttpsGetToPsram(url, WEATHER_PSRAM_JSON_MAX, &payloadLen, &httpCode)) {
        ok = parseWeatherApiResponsePsram(weatherPsramJsonBuf, payloadLen, "GPS");
      }
    }

    // Release temporary PSRAM download buffer immediately after parsing
    weatherFreePsramBuffers();

    if (!ok) {
      weatherData.valid = false;
      snprintf(weatherData.errorMsg, sizeof(weatherData.errorMsg),
               gps.location.isValid() ? "WeatherAPI HTTP %d" : "No Wi-Fi/GPS geo", httpCode);
      weatherView = WEATHER_VIEW_ERROR;
      renderCurrentScreen();
      return;
    }
  } else {
    // Manual mode: selected capital from WORLD_CAPITALS
    uint8_t idx = (weatherCityIdx < WORLD_CAPITALS_COUNT) ? weatherCityIdx : 0;
    snprintf(url, sizeof(url),
             "https://api.weatherapi.com/v1/forecast.json?key=%s&q=%s&days=7&hour=25&aqi=no&alerts=no",
             WEATHER_API_KEY, WORLD_CAPITALS[idx].query);
    if (weatherHttpsGetToPsram(url, WEATHER_PSRAM_JSON_MAX, &payloadLen, &httpCode)) {
      ok = parseWeatherApiResponsePsram(weatherPsramJsonBuf, payloadLen, "Manual");
    }

    // Release temporary PSRAM download buffer immediately after parsing
    weatherFreePsramBuffers();

    if (!ok) {
      weatherData.valid = false;
      snprintf(weatherData.errorMsg, sizeof(weatherData.errorMsg), "WeatherAPI HTTP %d", httpCode);
      weatherView = WEATHER_VIEW_ERROR;
      renderCurrentScreen();
      return;
    }
  }

  weatherView = WEATHER_VIEW_CURRENT;
  renderCurrentScreen();
}

// Miniature weather condition icon by WeatherAPI code (1000=Clear, 1003..1009=Cloudy, 1063..1201=Rain, 1210..1258=Snow, 1087/1273+=Storm)
void drawWeatherConditionIcon(int16_t cx, int16_t cy, uint16_t code, bool isDay, bool smallIcon) {
  int16_t r = smallIcon ? 5 : 10;
  if (code == 1000) {
    // Clear: sun or crescent moon
    if (isDay) {
      canvas.fillCircle(cx, cy, r - 2, 0xFFE0);
      for (int8_t k = 0; k < 8; k++) {
        float ang = k * 0.7854f;
        int16_t x1 = cx + (int16_t)(cosf(ang) * (r + 1));
        int16_t y1 = cy + (int16_t)(sinf(ang) * (r + 1));
        int16_t x2 = cx + (int16_t)(cosf(ang) * (r + (smallIcon ? 3 : 5)));
        int16_t y2 = cy + (int16_t)(sinf(ang) * (r + (smallIcon ? 3 : 5)));
        canvas.drawLine(x1, y1, x2, y2, COLOR_WARN);
      }
    } else {
      canvas.fillCircle(cx, cy, r - 1, 0xFFE0);
      canvas.fillCircle(cx + (smallIcon ? 3 : 5), cy - 2, r - 2, COLOR_HEX_FILL);
    }
    return;
  }

  // Cloud (base for overcast/rain/snow/storm)
  if (code == 1003) {
    canvas.fillCircle(cx - r / 2, cy - r / 2, r / 2 + 1, 0xFFE0);
  }
  uint16_t cloudCol = (code >= 1063) ? 0x9CF3 : 0xDEFB;
  canvas.fillCircle(cx - r / 2, cy, r / 2 + 1, cloudCol);
  canvas.fillCircle(cx + r / 2, cy, r / 2, cloudCol);
  canvas.fillCircle(cx, cy - r / 3, r / 2 + 2, cloudCol);
  canvas.fillRect(cx - r / 2, cy, r, r / 2 + 1, cloudCol);

  if (code == 1087 || code >= 1273) {
    // Lightning bolt
    canvas.drawLine(cx, cy + r / 2, cx - 2, cy + r + 1, 0xFFE0);
    canvas.drawLine(cx - 2, cy + r + 1, cx + 2, cy + r + 1, 0xFFE0);
    canvas.drawLine(cx + 2, cy + r + 1, cx - 1, cy + r + (smallIcon ? 4 : 6), COLOR_WARN);
  } else if ((code >= 1210 && code <= 1225) || code == 1066 || code == 1114 || code == 1255 || code == 1258) {
    // Snowflakes
    canvas.fillCircle(cx - 4, cy + r + 2, 1, COLOR_TEXT);
    canvas.fillCircle(cx, cy + r + 3, 1, COLOR_ACCENT);
    canvas.fillCircle(cx + 4, cy + r + 2, 1, COLOR_TEXT);
  } else if (code >= 1063 && code != 1135 && code != 1147) {
    // Raindrops
    int16_t dLen = smallIcon ? 3 : 5;
    canvas.drawLine(cx - 4, cy + r / 2 + 2, cx - 5, cy + r / 2 + 2 + dLen, COLOR_ACCENT);
    canvas.drawLine(cx, cy + r / 2 + 3, cx - 1, cy + r / 2 + 3 + dLen, COLOR_ACCENT);
    canvas.drawLine(cx + 4, cy + r / 2 + 2, cx + 3, cy + r / 2 + 2 + dLen, COLOR_ACCENT);
  }
}

// Graphical moon phase icon
void drawMoonPhaseIcon(int16_t cx, int16_t cy, int16_t r, const char* phaseName, uint8_t illumPct) {
  canvas.fillCircle(cx, cy, r, 0x18E3);
  canvas.drawCircle(cx, cy, r, COLOR_SUBTEXT);
  bool waning = (phaseName && strstr(phaseName, "Waning") != nullptr) ||
                (phaseName && strstr(phaseName, "Last") != nullptr);
  if (illumPct >= 92) {
    canvas.fillCircle(cx, cy, r - 1, 0xFFE0);
  } else if (illumPct > 8) {
    // Illuminated portion of lunar disc
    int16_t xStart = waning ? (cx - r + 1) : (cx - (int16_t)((illumPct - 50) * (r - 1) / 50));
    int16_t xEnd   = waning ? (cx + (int16_t)((illumPct - 50) * (r - 1) / 50)) : (cx + r - 1);
    for (int16_t dy = -(r - 1); dy <= (r - 1); dy++) {
      int16_t halfW = (int16_t)sqrtf((float)((r - 1) * (r - 1) - dy * dy));
      int16_t lx = (xStart > cx - halfW) ? xStart : (cx - halfW);
      int16_t rx = (xEnd < cx + halfW) ? xEnd : (cx + halfW);
      if (rx >= lx) {
        canvas.drawFastHLine(lx, cy + dy, rx - lx + 1, 0xFFE0);
      }
    }
  }
}

// Bottom bar for Auto/Manual toggle and world capital selector
void drawWeatherBottomControls() {
  uint16_t modeBg = weatherAutoLocate ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL;
  uint16_t modeBd = weatherAutoLocate ? COLOR_GREEN : COLOR_WARN;
  canvas.fillRoundRect(6, 191, 111, 42, 7, modeBg);
  canvas.drawRoundRect(6, 191, 111, 42, 7, modeBd);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, modeBg);
  canvas.drawString("Geolocation", 61, 203);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(modeBd, modeBg);
  canvas.drawString(weatherAutoLocate ? "AUTO" : "MANUAL", 61, 221);

  canvas.fillRoundRect(123, 191, 111, 42, 7, COLOR_HEX_FILL);
  canvas.drawRoundRect(123, 191, 111, 42, 7, COLOR_ACCENT);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString("Capital list", 178, 203);
  char capShort[14];
  uint8_t cIdx = (weatherCityIdx < WORLD_CAPITALS_COUNT) ? weatherCityIdx : 0;
  strncpy(capShort, WORLD_CAPITALS[cIdx].name, sizeof(capShort) - 1);
  capShort[sizeof(capShort) - 1] = '\0';
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString(capShort, 178, 221);
}

// Draw Weather screen
void drawWeatherScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  if (weatherView == WEATHER_VIEW_LOADING) {
    drawTopRightModeBadge("7d", COLOR_SUBTEXT);
    canvas.fillRoundRect(14, 54, 212, 118, 10, COLOR_HEX_FILL);
    canvas.drawRoundRect(14, 54, 212, 118, 10, COLOR_ACCENT);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
    canvas.drawString("Loading weather...", 120, 96);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
    if (weatherAutoLocate) {
      canvas.drawString("Mode: Auto (Wi-Fi / GPS)", 120, 124);
    } else {
      uint8_t cIdx = (weatherCityIdx < WORLD_CAPITALS_COUNT) ? weatherCityIdx : 0;
      char sub[32];
      snprintf(sub, sizeof(sub), "Capital: %s", WORLD_CAPITALS[cIdx].name);
      canvas.drawString(sub, 120, 124);
    }
    canvas.drawString("PSRAM buffer -> weatherapi.com", 120, 146);
    drawWeatherBottomControls();
    return;
  }

  if (weatherView == WEATHER_VIEW_ERROR) {
    drawTopRightModeBadge("7d", COLOR_SUBTEXT);
    canvas.fillRoundRect(14, 46, 212, 134, 10, COLOR_HEX_FILL);
    canvas.drawRoundRect(14, 46, 212, 134, 10, COLOR_WARN);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_WARN, COLOR_HEX_FILL);
    canvas.drawString("Weather", 120, 72);
    canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
    canvas.drawString(weatherData.errorMsg[0] ? weatherData.errorMsg : "Request failed", 120, 102);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
    canvas.drawString("Tap card to retry", 120, 132);
    canvas.fillRoundRect(74, 146, 92, 24, 6, COLOR_HEX_ACTIVE);
    canvas.drawRoundRect(74, 146, 92, 24, 6, COLOR_ACCENT);
    canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_ACTIVE);
    canvas.drawString("RETRY", 120, 158);
    drawWeatherBottomControls();
    return;
  }

  if (weatherView == WEATHER_VIEW_CITIES) {
    // Scrollable list of world capitals
    drawTopRightModeBadge("<", COLOR_ACCENT);

    for (uint8_t row = 0; row < WEATHER_CITIES_VISIBLE; row++) {
      int16_t idx = (int16_t)(weatherCityScroll + row);
      if (idx >= WORLD_CAPITALS_COUNT) break;
      int16_t y = 34 + row * 41;
      bool isSelected = (!weatherAutoLocate && idx == weatherCityIdx);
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

    // Scroll up/down buttons on right
    bool canUp = (weatherCityScroll > 0);
    bool canDn = (weatherCityScroll + WEATHER_CITIES_VISIBLE < WORLD_CAPITALS_COUNT);
    canvas.fillRoundRect(200, 34, 34, 54, 6, COLOR_HEX_FILL);
    canvas.drawRoundRect(200, 34, 34, 54, 6, canUp ? COLOR_ACCENT : COLOR_HEX_BORDER);
    canvas.fillTriangle(217, 50, 207, 70, 227, 70, canUp ? COLOR_ACCENT : COLOR_HEX_BORDER);

    char cntBuf[12];
    snprintf(cntBuf, sizeof(cntBuf), "%d/%d", (int)(weatherCityScroll + 1), WORLD_CAPITALS_COUNT);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString(cntBuf, 217, 134);

    canvas.fillRoundRect(200, 182, 34, 54, 6, COLOR_HEX_FILL);
    canvas.drawRoundRect(200, 182, 34, 54, 6, canDn ? COLOR_ACCENT : COLOR_HEX_BORDER);
    canvas.fillTriangle(217, 220, 207, 200, 227, 200, canDn ? COLOR_ACCENT : COLOR_HEX_BORDER);
    return;
  }

  if (weatherView == WEATHER_VIEW_FORECAST) {
    // 7-day weather forecast screen
    drawTopRightModeBadge("Now", COLOR_GREEN);

    char hdr[36];
    snprintf(hdr, sizeof(hdr), "7-Day: %.16s", weatherData.city);
    canvas.setTextDatum(middle_left);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
    canvas.drawString(hdr, 8, 37);

    char cnt[12];
    snprintf(cnt, sizeof(cnt), "%u d", weatherForecastCount);
    canvas.setTextDatum(middle_right);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString(cnt, 232, 37);

    if (weatherForecastCount == 0) {
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
      canvas.drawString("No forecast data", 120, 132);
      return;
    }

    uint8_t rows = (weatherForecastCount <= WEATHER_FORECAST_MAX) ? weatherForecastCount : WEATHER_FORECAST_MAX;
    for (uint8_t i = 0; i < rows; i++) {
      int16_t y = 46 + i * 27;
      uint16_t bgCol = (i == 0) ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL;
      uint16_t bdCol = (i == 0) ? COLOR_ACCENT : COLOR_HEX_BORDER;
      canvas.fillRoundRect(6, y, 228, 25, 5, bgCol);
      canvas.drawRoundRect(6, y, 228, 25, 5, bdCol);

      char dtStr[12];
      formatShortDateWithDow(weatherForecast[i].date, dtStr, sizeof(dtStr));
      canvas.setTextDatum(middle_left);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(i == 0 ? COLOR_ACCENT : COLOR_TEXT, bgCol);
      canvas.drawString(dtStr, 12, y + 12);

      drawWeatherConditionIcon(76, y + 12, weatherForecast[i].conditionCode, true, true);

      char rainBuf[8];
      snprintf(rainBuf, sizeof(rainBuf), "%u%%", weatherForecast[i].chanceOfRain);
      canvas.setTextDatum(middle_center);
      canvas.setTextColor((weatherForecast[i].chanceOfRain >= 50) ? COLOR_ACCENT : COLOR_SUBTEXT, bgCol);
      canvas.drawString(rainBuf, 114, y + 12);

      char tempRng[20];
      snprintf(tempRng, sizeof(tempRng), "%+.0f / %+.0f C", weatherForecast[i].minTempC, weatherForecast[i].maxTempC);
      canvas.setTextDatum(middle_right);
      canvas.setTextColor(COLOR_TEXT, bgCol);
      canvas.drawString(tempRng, 228, y + 12);
    }
    return;
  }

  // WEATHER_VIEW_CURRENT
  drawTopRightModeBadge("7d", COLOR_ACCENT);

  // City title and geolocation source line (Wi-Fi / GPS / Manual)
  canvas.setTextDatum(middle_left);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_TEXT, COLOR_BG);
  canvas.drawString(weatherData.city, 8, 39);

  canvas.setTextDatum(middle_right);
  canvas.setFont(&fonts::Font0);
  uint16_t srcCol = (strcmp(weatherData.sourceLabel, "Manual") == 0) ? COLOR_WARN : COLOR_GREEN;
  canvas.setTextColor(srcCol, COLOR_BG);
  canvas.drawString(weatherData.sourceLabel, 232, 39);

  // Main current weather card
  canvas.fillRoundRect(6, 50, 228, 72, 8, COLOR_HEX_FILL);
  canvas.drawRoundRect(6, 50, 228, 72, 8, COLOR_ACCENT);

  drawWeatherConditionIcon(34, 78, weatherData.conditionCode, weatherData.isDay, false);

  char tempBuf[16];
  snprintf(tempBuf, sizeof(tempBuf), "%+.1f C", weatherData.tempC);
  canvas.setTextDatum(middle_left);
  canvas.setFont(&fonts::Font4);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString(tempBuf, 64, 70);

  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString(weatherData.conditionText, 64, 90);

  char metricsBuf[42];
  snprintf(metricsBuf, sizeof(metricsBuf), "Fl:%+.0fC  H:%u%%  W:%.0fkm/h  %.0fhPa",
           weatherData.feelsLikeC, weatherData.humidity, weatherData.windKph, weatherData.pressureMb);
  canvas.setTextDatum(middle_center);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString(metricsBuf, 120, 110);

  // Astronomy card: sunrise, sunset, and moon phase
  canvas.fillRoundRect(6, 126, 228, 60, 8, COLOR_HEX_FILL);
  canvas.drawRoundRect(6, 126, 228, 60, 8, COLOR_HEX_BORDER);

  canvas.setTextDatum(middle_left);
  canvas.setFont(&fonts::Font0);
  char sunLine1[26], sunLine2[26];
  snprintf(sunLine1, sizeof(sunLine1), "Rise: %s", weatherData.sunrise);
  snprintf(sunLine2, sizeof(sunLine2), "Set:  %s", weatherData.sunset);
  canvas.setTextColor(COLOR_WARN, COLOR_HEX_FILL);
  canvas.drawString(sunLine1, 12, 143);
  canvas.setTextColor(0xFD60, COLOR_HEX_FILL);
  canvas.drawString(sunLine2, 12, 166);

  drawMoonPhaseIcon(124, 156, 12, weatherData.moonPhase, weatherData.moonIllum);
  canvas.setTextDatum(middle_left);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  char moonLbl[16];
  strncpy(moonLbl, weatherData.moonPhase, sizeof(moonLbl) - 1);
  moonLbl[sizeof(moonLbl) - 1] = '\0';
  canvas.drawString(moonLbl, 142, 147);
  char illumBuf[16];
  snprintf(illumBuf, sizeof(illumBuf), "Moon %u%%", weatherData.moonIllum);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString(illumBuf, 142, 165);

  // Auto/Manual and Capital list buttons
  drawWeatherBottomControls();
}

// Handle touch tap on Weather screen (SCREEN_WEATHER)
void handleWeatherScreenTap(int16_t x, int16_t y) {
  // Top-left X -> release PSRAM buffers and return to main menu
  if (x <= 44 && y <= 34) {
    weatherFetchPending = false;
    weatherFreePsramBuffers();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }

  if (weatherView == WEATHER_VIEW_CITIES) {
    // Back "<" button in top-right corner
    if (x >= 196 && y <= 34) {
      weatherView = weatherData.valid ? WEATHER_VIEW_CURRENT : WEATHER_VIEW_ERROR;
      renderCurrentScreen();
      return;
    }
    // Scroll up
    if (x >= 196 && y >= 34 && y <= 94) {
      if (weatherCityScroll > 0) {
        weatherCityScroll--;
        renderCurrentScreen();
      }
      return;
    }
    // Scroll down
    if (x >= 196 && y >= 178 && y <= 239) {
      if (weatherCityScroll + WEATHER_CITIES_VISIBLE < WORLD_CAPITALS_COUNT) {
        weatherCityScroll++;
        renderCurrentScreen();
      }
      return;
    }
    // Select capital from list (switch to manual mode and fetch weather immediately)
    if (x >= 4 && x <= 195 && y >= 34 && y < 34 + WEATHER_CITIES_VISIBLE * 41) {
      int16_t row = (int16_t)((y - 34) / 41);
      int16_t idx = (int16_t)(weatherCityScroll + row);
      if (idx >= 0 && idx < WORLD_CAPITALS_COUNT) {
        weatherCityIdx = (uint8_t)idx;
        weatherAutoLocate = false;
        saveWatchSettings();
        requestWeatherFetch();
        renderCurrentScreen();
      }
      return;
    }
    return;
  }

  // Top-right button -> toggle between current weather and 7-day forecast
  if (x >= 196 && y <= 34 && weatherData.valid) {
    weatherView = (weatherView == WEATHER_VIEW_CURRENT) ? WEATHER_VIEW_FORECAST : WEATHER_VIEW_CURRENT;
    renderCurrentScreen();
    return;
  }

  // Retry request on error screen
  if (weatherView == WEATHER_VIEW_ERROR && y >= 46 && y <= 180) {
    requestWeatherFetch();
    renderCurrentScreen();
    return;
  }

  // Bottom Auto/Manual and Capital list buttons available on Current / Error / Loading views
  if (weatherView != WEATHER_VIEW_FORECAST && y >= 188 && y <= 238) {
    if (x >= 4 && x <= 118) {
      weatherAutoLocate = !weatherAutoLocate;
      saveWatchSettings();
      requestWeatherFetch();
      renderCurrentScreen();
      return;
    }
    if (x >= 122 && x <= 236) {
      weatherFetchPending = false;
      int16_t targetScroll = (int16_t)weatherCityIdx - 2;
      if (targetScroll < 0) targetScroll = 0;
      if (targetScroll > WORLD_CAPITALS_COUNT - WEATHER_CITIES_VISIBLE) {
        targetScroll = WORLD_CAPITALS_COUNT - WEATHER_CITIES_VISIBLE;
      }
      weatherCityScroll = targetScroll;
      weatherView = WEATHER_VIEW_CITIES;
      renderCurrentScreen();
      return;
    }
  }
}

#endif // APP_WEATHER_H
