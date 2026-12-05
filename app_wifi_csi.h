#ifndef APP_WIFI_CSI_H
#define APP_WIFI_CSI_H

// ============================================================================
// WI-FI CSI MODULE (PROMISCUOUS / STA SUBCARRIER MOTION DETECTOR & UI)
// ============================================================================

#define WIFI_CSI_SUBCARRIERS         52
#define WIFI_CSI_RAW_MAX             128
#define WIFI_CSI_HISTORY_LEN         88
#define WIFI_CSI_CALIB_FRAMES        10
#define WIFI_CSI_PROMISC_CALIB_FRAMES 6
#define WIFI_CSI_STEP_MS             80UL
#define WIFI_CSI_STA_PROBE_MS        120UL
#define WIFI_CSI_PROMISC_MIN_ISR_US  40000LL
#define WIFI_CSI_PROMISC_HUNT_MS     750UL
#define WIFI_CSI_CALIB_MAX_MS        2200UL
#define WIFI_CSI_PROMISC_REDRAW_MS   180UL

enum WifiCsiMode : uint8_t {
  WIFI_CSI_MODE_PROMISC = 0,
  WIFI_CSI_MODE_STA     = 1
};

portMUX_TYPE wifiCsiMux               = portMUX_INITIALIZER_UNLOCKED;
volatile bool wifiCsiIsrReady         = false;
volatile uint16_t wifiCsiIsrLen       = 0;
volatile int8_t wifiCsiIsrRssi        = -90;
volatile uint8_t wifiCsiIsrChan       = 6;
volatile uint32_t wifiCsiIsrPktCount  = 0;
volatile int64_t wifiCsiLastIsrUs     = 0;
int8_t wifiCsiIsrBuf[WIFI_CSI_RAW_MAX];

WifiCsiMode wifiCsiMode               = WIFI_CSI_MODE_PROMISC;
bool     wifiCsiHwOk                  = true;
bool     wifiCsiWasConnected          = false;
uint8_t  wifiCsiChannel               = 6;
int8_t   wifiCsiRssiDbm               = -90;
uint16_t wifiCsiPktRate               = 0;
uint32_t wifiCsiLastStepMs            = 0;
uint32_t wifiCsiLastPktMs             = 0;
uint32_t wifiCsiLastProbeMs           = 0;
uint32_t wifiCsiCalibStartMs          = 0;
uint32_t wifiCsiLastDrawMs            = 0;
bool     wifiCsiCalibrating           = true;
uint8_t  wifiCsiCalibCount            = 0;
uint16_t wifiCsiBaselineCount         = 1;
float    wifiCsiCurrentAmp[WIFI_CSI_SUBCARRIERS];
float    wifiCsiBaselineAmp[WIFI_CSI_SUBCARRIERS];
float    wifiCsiCalibAccum[WIFI_CSI_SUBCARRIERS];
float    wifiCsiCalibNoiseAccum       = 0.0f;
float    wifiCsiBaselineNoise         = 4.5f;
float    wifiCsiMotionDelta           = 0.0f;
float    wifiCsiMotionThreshold       = 21.0f;
bool     wifiCsiMotionDetected        = false;
uint8_t  wifiCsiMotionHoldTicks       = 0;
uint16_t wifiCsiMotionEvents          = 0;
uint8_t  wifiCsiHistory[WIFI_CSI_HISTORY_LEN];
WiFiUDP  wifiCsiProbeUdp;

void IRAM_ATTR wifiCsiRxCallback(void* ctx, wifi_csi_info_t* info) {
  (void)ctx;
  if (!info || !info->buf || info->len < 16) return;
  wifiCsiIsrPktCount++;
  // Fast exit without spinlock when previous frame is still unconsumed (prevents 80 MHz Promiscuous starvation)
  if (wifiCsiIsrReady) return;
  if (wifiCsiMode == WIFI_CSI_MODE_PROMISC) {
    int64_t nowUs = esp_timer_get_time();
    if ((nowUs - wifiCsiLastIsrUs) < WIFI_CSI_PROMISC_MIN_ISR_US) return;
    if (!wifiCsiCalibrating && info->rx_ctrl.rssi < -88) return;
    wifiCsiLastIsrUs = nowUs;
  }
  uint16_t copyLen = (info->len > WIFI_CSI_RAW_MAX) ? WIFI_CSI_RAW_MAX : (uint16_t)info->len;
  portENTER_CRITICAL_ISR(&wifiCsiMux);
  memcpy(wifiCsiIsrBuf, info->buf, copyLen);
  wifiCsiIsrLen   = copyLen;
  wifiCsiIsrRssi  = (int8_t)info->rx_ctrl.rssi;
  wifiCsiIsrChan  = (uint8_t)info->rx_ctrl.channel;
  wifiCsiIsrReady = true;
  portEXIT_CRITICAL_ISR(&wifiCsiMux);
}

void wifiCsiComputeSubcarrierAmp(const int8_t* rawBuf, uint16_t rawLen, float* outAmp) {
  uint16_t totalComplex = rawLen / 2;
  if (totalComplex == 0) {
    for (uint8_t i = 0; i < WIFI_CSI_SUBCARRIERS; i++) outAmp[i] = 1.0f;
    return;
  }
  uint8_t outIdx = 0;
  float sum = 0.0f;
  if (totalComplex >= 64) {
    for (uint8_t k = 0; k < 64 && outIdx < WIFI_CSI_SUBCARRIERS; k++) {
      if (k <= 5 || k == 32 || k >= 59) continue;
      float ai = fabsf((float)rawBuf[k * 2]);
      float ar = fabsf((float)rawBuf[k * 2 + 1]);
      // Fast alpha-max-beta-min magnitude approximation (avoids 52 sqrtf calls at 80 MHz)
      float mag = (ai > ar) ? (ai + 0.375f * ar) : (ar + 0.375f * ai);
      outAmp[outIdx++] = mag;
      sum += mag;
    }
  } else {
    for (uint8_t k = 0; k < WIFI_CSI_SUBCARRIERS; k++) {
      uint16_t src = k % totalComplex;
      float ai = fabsf((float)rawBuf[src * 2]);
      float ar = fabsf((float)rawBuf[src * 2 + 1]);
      float mag = (ai > ar) ? (ai + 0.375f * ar) : (ar + 0.375f * ai);
      outAmp[k] = mag;
      sum += mag;
    }
    outIdx = WIFI_CSI_SUBCARRIERS;
  }
  float mean = (outIdx > 0) ? (sum / (float)outIdx) : 0.0f;
  if (mean > 0.001f) {
    float invMean = 1.0f / mean;
    for (uint8_t i = 0; i < WIFI_CSI_SUBCARRIERS; i++) {
      outAmp[i] *= invMean;
    }
  } else {
    for (uint8_t i = 0; i < WIFI_CSI_SUBCARRIERS; i++) {
      outAmp[i] = 1.0f;
    }
  }
}

float wifiCsiComputeDeviation(const float* curAmp, const float* baseAmp) {
  float sumAbs = 0.0f;
  float sumSq  = 0.0f;
  for (uint8_t i = 0; i < WIFI_CSI_SUBCARRIERS; i++) {
    float d = fabsf(curAmp[i] - baseAmp[i]);
    sumAbs += d;
    sumSq  += d * d;
  }
  float l1  = sumAbs / (float)WIFI_CSI_SUBCARRIERS;
  float rms = sqrtf(sumSq / (float)WIFI_CSI_SUBCARRIERS);
  float score = (l1 * 0.55f + rms * 0.45f) * 165.0f;
  if (score < 0.0f) score = 0.0f;
  if (score > 100.0f) score = 100.0f;
  return score;
}

void wifiCsiStartBaselineCalibration() {
  wifiCsiCalibrating     = true;
  wifiCsiCalibCount      = 0;
  wifiCsiCalibStartMs    = millis();
  wifiCsiCalibNoiseAccum = 0.0f;
  wifiCsiBaselineCount++;
  for (uint8_t i = 0; i < WIFI_CSI_SUBCARRIERS; i++) {
    wifiCsiCalibAccum[i] = 0.0f;
  }
  wifiCsiMotionDelta     = 0.0f;
  wifiCsiMotionDetected  = false;
  wifiCsiMotionHoldTicks = 0;
}

void startWifiCsi() {
  if (!settingWifiEnabled) {
    wifiCsiActive = false;
    return;
  }
  if (wifiJamActive) {
    stopWifiJamDetect();
  }
  if (wifiSdrActive) {
    stopWifiSdr();
  }
  releaseBleRadioForWifi();
  wifiBgScanning = false;
  WiFi.scanDelete();

  for (uint8_t i = 0; i < WIFI_CSI_SUBCARRIERS; i++) {
    wifiCsiCurrentAmp[i]  = 1.0f;
    wifiCsiBaselineAmp[i] = 1.0f;
    wifiCsiCalibAccum[i]  = 0.0f;
  }
  memset(wifiCsiHistory, 0, sizeof(wifiCsiHistory));
  wifiCsiCalibrating     = true;
  wifiCsiCalibCount      = 0;
  wifiCsiCalibNoiseAccum = 0.0f;
  wifiCsiBaselineNoise   = 4.5f;
  wifiCsiMotionThreshold = 21.0f;
  wifiCsiMotionDelta     = 0.0f;
  wifiCsiMotionDetected  = false;
  wifiCsiMotionHoldTicks = 0;
  wifiCsiMotionEvents    = 0;
  wifiCsiPktRate         = 0;
  wifiCsiRssiDbm         = -90;

  portENTER_CRITICAL(&wifiCsiMux);
  wifiCsiIsrReady    = false;
  wifiCsiIsrLen      = 0;
  wifiCsiIsrPktCount = 0;
  wifiCsiLastIsrUs   = 0;
  portEXIT_CRITICAL(&wifiCsiMux);

  esp_wifi_set_csi(false);
  esp_wifi_set_csi_rx_cb(nullptr, nullptr);

  if (wifiCsiMode == WIFI_CSI_MODE_PROMISC) {
    wifiCsiWasConnected = (WiFi.status() == WL_CONNECTED);
    // Inherit active AP channel before disconnecting so Promiscuous locks onto traffic immediately
    uint8_t curPrimary = 0;
    wifi_second_chan_t curSecond = WIFI_SECOND_CHAN_NONE;
    if (esp_wifi_get_channel(&curPrimary, &curSecond) == ESP_OK && curPrimary >= 1 && curPrimary <= 13) {
      wifiCsiChannel = curPrimary;
    }
    WiFi.mode(WIFI_STA);
    if (wifiCsiWasConnected) {
      WiFi.disconnect(false);
    }
    wifi_promiscuous_filter_t filt;
    filt.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA;
    esp_wifi_set_promiscuous_filter(&filt);
    // Do NOT register a promiscuous RX callback: CSI callback runs directly without per-frame CPU flood
    esp_wifi_set_promiscuous_rx_cb(nullptr);
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(wifiCsiChannel, WIFI_SECOND_CHAN_NONE);
  } else {
    esp_wifi_set_promiscuous(false);
    esp_wifi_set_promiscuous_rx_cb(nullptr);
    WiFi.mode(WIFI_STA);
    if (WiFi.status() != WL_CONNECTED && savedWifiCount > 0) {
      WiFi.begin(savedWifiList[0].ssid, savedWifiList[0].pass);
    }
    wifiCsiProbeUdp.begin(33334);
  }

  // LLTF-only CSI (128 bytes max) eliminates HT-LTF/STBC overhead while supplying all 52 subcarriers
  wifi_csi_config_t csiCfg;
  memset(&csiCfg, 0, sizeof(csiCfg));
  csiCfg.lltf_en           = true;
  csiCfg.htltf_en          = false;
  csiCfg.stbc_htltf2_en    = false;
  csiCfg.ltf_merge_en      = false;
  csiCfg.channel_filter_en = true;
  csiCfg.manu_scale        = false;
  csiCfg.shift             = 0;

  esp_err_t cfgErr = esp_wifi_set_csi_config(&csiCfg);
  esp_err_t cbErr  = esp_wifi_set_csi_rx_cb(&wifiCsiRxCallback, nullptr);
  esp_err_t enErr  = esp_wifi_set_csi(true);
  wifiCsiHwOk = (cfgErr == ESP_OK && cbErr == ESP_OK && enErr == ESP_OK);

  uint32_t nowMs      = millis();
  wifiCsiLastStepMs   = nowMs;
  wifiCsiLastPktMs    = nowMs;
  wifiCsiLastProbeMs  = nowMs;
  wifiCsiCalibStartMs = nowMs;
  wifiCsiLastDrawMs   = 0;
  wifiCsiActive       = true;
}

void stopWifiCsi() {
  if (!wifiCsiActive) return;
  esp_wifi_set_csi(false);
  esp_wifi_set_csi_rx_cb(nullptr, nullptr);
  esp_wifi_set_promiscuous(false);
  esp_wifi_set_promiscuous_rx_cb(nullptr);
  wifiCsiProbeUdp.stop();
  wifiCsiActive = false;
  if (wifiCsiWasConnected && settingWifiEnabled && WiFi.status() != WL_CONNECTED) {
    WiFi.reconnect();
  }
  wifiCsiWasConnected = false;
}

void wifiCsiToggleMode() {
  bool wasConn = wifiCsiWasConnected || (WiFi.status() == WL_CONNECTED);
  stopWifiCsi();
  wifiCsiMode = (wifiCsiMode == WIFI_CSI_MODE_PROMISC) ? WIFI_CSI_MODE_STA : WIFI_CSI_MODE_PROMISC;
  wifiCsiWasConnected = wasConn;
  startWifiCsi();
}

static void wifiCsiFinalizeCalibration(uint8_t sampleCount) {
  if (sampleCount > 0) {
    float invN = 1.0f / (float)sampleCount;
    for (uint8_t i = 0; i < WIFI_CSI_SUBCARRIERS; i++) {
      wifiCsiBaselineAmp[i] = wifiCsiCalibAccum[i] * invN;
    }
    wifiCsiBaselineNoise = wifiCsiCalibNoiseAccum * invN;
  } else {
    for (uint8_t i = 0; i < WIFI_CSI_SUBCARRIERS; i++) {
      wifiCsiBaselineAmp[i] = 1.0f;
    }
    wifiCsiBaselineNoise = 4.5f;
  }
  if (wifiCsiBaselineNoise < 3.0f) wifiCsiBaselineNoise = 3.0f;
  float thr = wifiCsiBaselineNoise * 2.1f + 11.5f;
  if (thr < 15.0f) thr = 15.0f;
  if (thr > 48.0f) thr = 48.0f;
  wifiCsiMotionThreshold = thr;
  wifiCsiCalibrating = false;
}

void updateWifiCsi() {
  if (!wifiCsiActive || !settingWifiEnabled) return;
  uint32_t now = millis();

  if (wifiCsiMode == WIFI_CSI_MODE_STA && WiFi.status() == WL_CONNECTED &&
      (now - wifiCsiLastProbeMs >= WIFI_CSI_STA_PROBE_MS)) {
    wifiCsiLastProbeMs = now;
    IPAddress gw = WiFi.gatewayIP();
    if ((uint32_t)gw != 0) {
      wifiCsiProbeUdp.beginPacket(gw, 33333);
      uint8_t pingByte = 0x5A;
      wifiCsiProbeUdp.write(&pingByte, 1);
      wifiCsiProbeUdp.endPacket();
    }
  }

  if (now - wifiCsiLastStepMs < WIFI_CSI_STEP_MS) return;
  uint32_t dtMs = now - wifiCsiLastStepMs;
  if (dtMs == 0) dtMs = 1;
  wifiCsiLastStepMs = now;

  int8_t localRaw[WIFI_CSI_RAW_MAX];
  uint16_t localLen = 0;
  int8_t localRssi  = wifiCsiRssiDbm;
  uint8_t localChan = wifiCsiChannel;
  uint32_t pktCnt   = 0;
  bool hasFrame     = false;

  portENTER_CRITICAL(&wifiCsiMux);
  if (wifiCsiIsrReady && wifiCsiIsrLen > 0) {
    localLen = wifiCsiIsrLen;
    memcpy(localRaw, wifiCsiIsrBuf, localLen);
    localRssi = wifiCsiIsrRssi;
    if (wifiCsiIsrChan >= 1 && wifiCsiIsrChan <= 13) localChan = wifiCsiIsrChan;
    wifiCsiIsrReady = false;
    hasFrame = true;
  }
  pktCnt = wifiCsiIsrPktCount;
  wifiCsiIsrPktCount = 0;
  portEXIT_CRITICAL(&wifiCsiMux);

  uint32_t pps = (pktCnt * 1000UL) / dtMs;
  if (pps > 999UL) pps = 999UL;
  wifiCsiPktRate = (uint16_t)pps;

  bool prevCalib  = wifiCsiCalibrating;
  bool prevMotion = wifiCsiMotionDetected;
  uint8_t calibTarget = (wifiCsiMode == WIFI_CSI_MODE_PROMISC)
                          ? WIFI_CSI_PROMISC_CALIB_FRAMES
                          : WIFI_CSI_CALIB_FRAMES;

  if (hasFrame) {
    wifiCsiLastPktMs = now;
    wifiCsiRssiDbm   = localRssi;
    if (wifiCsiMode == WIFI_CSI_MODE_STA && localChan >= 1 && localChan <= 13) {
      wifiCsiChannel = localChan;
    }
    wifiCsiComputeSubcarrierAmp(localRaw, localLen, wifiCsiCurrentAmp);

    if (wifiCsiCalibrating) {
      wifiCsiCalibCount++;
      float interimAvg[WIFI_CSI_SUBCARRIERS];
      float invCnt = 1.0f / (float)wifiCsiCalibCount;
      for (uint8_t i = 0; i < WIFI_CSI_SUBCARRIERS; i++) {
        wifiCsiCalibAccum[i] += wifiCsiCurrentAmp[i];
        interimAvg[i] = wifiCsiCalibAccum[i] * invCnt;
      }
      wifiCsiCalibNoiseAccum += wifiCsiComputeDeviation(wifiCsiCurrentAmp, interimAvg);
      wifiCsiMotionDelta = 0.0f;
      wifiCsiMotionDetected = false;

      if (wifiCsiCalibCount >= calibTarget) {
        wifiCsiFinalizeCalibration(wifiCsiCalibCount);
      }
    } else {
      float rawDelta = wifiCsiComputeDeviation(wifiCsiCurrentAmp, wifiCsiBaselineAmp);
      wifiCsiMotionDelta = wifiCsiMotionDelta * 0.42f + rawDelta * 0.58f;
      float enterThr = wifiCsiMotionThreshold;
      float exitThr  = wifiCsiMotionThreshold * 0.78f;

      if (!wifiCsiMotionDetected && wifiCsiMotionDelta >= enterThr) {
        wifiCsiMotionDetected  = true;
        wifiCsiMotionHoldTicks = 5;
        wifiCsiMotionEvents++;
      } else if (wifiCsiMotionDetected) {
        if (wifiCsiMotionDelta >= exitThr) {
          wifiCsiMotionHoldTicks = 4;
        } else if (wifiCsiMotionHoldTicks > 0) {
          wifiCsiMotionHoldTicks--;
          if (wifiCsiMotionHoldTicks == 0) {
            wifiCsiMotionDetected = false;
          }
        } else {
          wifiCsiMotionDetected = false;
        }
      }
    }
  } else {
    wifiCsiMotionDelta *= 0.88f;
    if (wifiCsiMotionDelta < wifiCsiMotionThreshold * 0.5f && wifiCsiMotionHoldTicks == 0) {
      wifiCsiMotionDetected = false;
    }
    // Fast channel hunt in Promiscuous mode: 750 ms while calibrating, 2000 ms steady-state
    uint32_t huntMs = wifiCsiCalibrating ? WIFI_CSI_PROMISC_HUNT_MS : 2000UL;
    if (wifiCsiMode == WIFI_CSI_MODE_PROMISC && (now - wifiCsiLastPktMs >= huntMs)) {
      static const uint8_t huntCh[11] = {1, 6, 11, 3, 9, 2, 7, 12, 4, 8, 13};
      uint8_t nextIdx = 0;
      for (uint8_t i = 0; i < 11; i++) {
        if (huntCh[i] == wifiCsiChannel) {
          nextIdx = (uint8_t)((i + 1) % 11);
          break;
        }
      }
      wifiCsiLastPktMs = now;
      wifiCsiChannel = huntCh[nextIdx];
      esp_wifi_set_channel(wifiCsiChannel, WIFI_SECOND_CHAN_NONE);
    }
  }

  // Calibration timeout guard: never stay stuck on "Calibrating..." in sparse Promiscuous traffic
  if (wifiCsiCalibrating) {
    uint32_t elapsed = now - wifiCsiCalibStartMs;
    if (wifiCsiCalibCount >= 2 && elapsed >= WIFI_CSI_CALIB_MAX_MS) {
      wifiCsiFinalizeCalibration(wifiCsiCalibCount);
    } else if (elapsed >= 3500UL) {
      wifiCsiFinalizeCalibration(wifiCsiCalibCount);
    }
  }

  memmove(&wifiCsiHistory[0], &wifiCsiHistory[1], WIFI_CSI_HISTORY_LEN - 1);
  uint8_t sampleByte = (uint8_t)constrain((int)(wifiCsiMotionDelta + 0.5f), 0, 100);
  wifiCsiHistory[WIFI_CSI_HISTORY_LEN - 1] = sampleByte;

  if (blState != BL_STATE_OFF) {
    bool stateChanged = (prevCalib != wifiCsiCalibrating) || (prevMotion != wifiCsiMotionDetected);
    uint32_t minDrawMs = (wifiCsiMode == WIFI_CSI_MODE_PROMISC) ? WIFI_CSI_PROMISC_REDRAW_MS : 0UL;
    if (stateChanged || wifiCsiLastDrawMs == 0 || (now - wifiCsiLastDrawMs >= minDrawMs)) {
      wifiCsiLastDrawMs = now;
      renderCurrentScreen();
    }
  }
}

void drawWifiCsiScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  uint8_t curLang = (settingUiLang < UI_LANG_COUNT) ? settingUiLang : UI_LANG_EN;
  bool isEn   = (curLang == UI_LANG_EN);
  bool is16px = uiLangUses16pxGlyphs(curLang);

  char chBuf[8];
  snprintf(chBuf, sizeof(chBuf), "CH%02u", (unsigned)wifiCsiChannel);
  uint16_t chCol = (wifiCsiMode == WIFI_CSI_MODE_PROMISC) ? COLOR_ACCENT : COLOR_SUBTEXT;
  canvas.fillRoundRect(194, 2, 42, 24, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(194, 2, 42, 24, 6, chCol);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(chCol, COLOR_HEX_FILL);
  canvas.drawString(chBuf, 215, 14);

  if (!settingWifiEnabled) {
    canvas.fillRoundRect(12, 74, 216, 86, 8, COLOR_HEX_FILL);
    canvas.drawRoundRect(12, 74, 216, 86, 8, COLOR_WARN);
    if (!isEn) {
      drawUiText(uiStr(UIS_CSI_WIFI_DISABLED), 120, 102, COLOR_WARN, COLOR_HEX_FILL, 1, 1, 1);
      drawUiText(uiStr(UIS_CSI_ENABLE_HINT), 120, 128, COLOR_TEXT, COLOR_HEX_FILL, 1, 1, 1);
    } else {
      canvas.setTextColor(COLOR_WARN, COLOR_HEX_FILL);
      canvas.drawString("Wi-Fi is disabled", 120, 102);
      canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
      canvas.drawString("Enable in Settings -> Wi-Fi power", 120, 126);
    }
    return;
  }

  canvas.fillRoundRect(6, 30, 228, 20, 4, COLOR_TOPBAR);
  uint16_t modeBadgeCol = (wifiCsiMode == WIFI_CSI_MODE_PROMISC) ? COLOR_ACCENT : COLOR_WARN;
  canvas.fillRoundRect(9, 33, 38, 14, 3, COLOR_HEX_FILL);
  canvas.drawRoundRect(9, 33, 38, 14, 3, modeBadgeCol);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(modeBadgeCol, COLOR_HEX_FILL);
  canvas.drawString((wifiCsiMode == WIFI_CSI_MODE_PROMISC) ? "PROM" : "STA", 28, 40);

  char teleBuf[28];
  if (wifiCsiMode == WIFI_CSI_MODE_STA && WiFi.status() != WL_CONNECTED) {
    snprintf(teleBuf, sizeof(teleBuf), "NO AP  %up/s", (unsigned)wifiCsiPktRate);
  } else {
    snprintf(teleBuf, sizeof(teleBuf), "%ddBm %up/s", (int)wifiCsiRssiDbm, (unsigned)wifiCsiPktRate);
  }
  canvas.setTextDatum(middle_left);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString(teleBuf, 52, 40);

  uint16_t stFill = COLOR_HEX_FILL;
  uint16_t stCol  = COLOR_GREEN;
  const char* stTxt = uiStr(UIS_CSI_STILL);
  char calPctBuf[14];
  uint8_t calibTarget = (wifiCsiMode == WIFI_CSI_MODE_PROMISC)
                          ? WIFI_CSI_PROMISC_CALIB_FRAMES
                          : WIFI_CSI_CALIB_FRAMES;
  if (!wifiCsiHwOk) {
    stCol = COLOR_RED;
    stTxt = "NO CSI";
  } else if (wifiCsiCalibrating) {
    stCol = COLOR_WARN;
    uint8_t pct = (uint8_t)min(100U, (unsigned)((wifiCsiCalibCount * 100U) / calibTarget));
    snprintf(calPctBuf, sizeof(calPctBuf), "CAL %u%%", (unsigned)pct);
    stTxt = calPctBuf;
  } else if (wifiCsiMotionDetected) {
    stFill = COLOR_RED;
    stCol  = COLOR_TEXT;
    stTxt  = uiStr(UIS_CSI_MOTION);
  }
  canvas.fillRoundRect(160, 32, 72, 16, 4, stFill);
  canvas.drawRoundRect(160, 32, 72, 16, 4, wifiCsiMotionDetected ? COLOR_RED : stCol);
  if (!isEn && !wifiCsiCalibrating && wifiCsiHwOk) {
    drawUiText(stTxt, 196, 40, stCol, stFill, 1, 1, 1);
  } else {
    canvas.setTextDatum(middle_center);
    canvas.setTextColor(stCol, stFill);
    canvas.drawString(stTxt, 196, 40);
  }

  const int16_t mX = 6, mY = 54, mW = 228, mH = 74;
  uint16_t mBorder = wifiCsiMotionDetected ? COLOR_RED : COLOR_HEX_BORDER;
  canvas.fillRoundRect(mX, mY, mW, mH, 5, 0x0821);
  canvas.drawRoundRect(mX, mY, mW, mH, 5, mBorder);

  if (!isEn) {
    drawUiText(uiStr(UIS_CSI_TITLE), mX + 6, is16px ? (int16_t)(mY + 1) : (int16_t)(mY + 4), COLOR_TEXT, 0x0821, 1, 0, 0);
  } else {
    canvas.setTextDatum(top_left);
    canvas.setTextColor(COLOR_TEXT, 0x0821);
    canvas.drawString("CSI Motion", mX + 6, mY + 4);
  }
  char deltaBuf[28];
  snprintf(deltaBuf, sizeof(deltaBuf), "D:%2u%% Thr:%2u%%",
           (unsigned)((int)(wifiCsiMotionDelta + 0.5f)),
           (unsigned)((int)(wifiCsiMotionThreshold + 0.5f)));
  canvas.setTextDatum(top_right);
  canvas.setTextColor(wifiCsiMotionDetected ? COLOR_RED : COLOR_ACCENT, 0x0821);
  canvas.drawString(deltaBuf, mX + mW - 6, mY + 4);

  const int16_t gX = 10, gY = 68, gW = 220, gH = 56;
  canvas.drawFastHLine(gX, gY + gH / 2, gW, 0x18E3);
  canvas.drawFastHLine(gX, gY + gH - 1, gW, 0x2124);

  int16_t thrPy = gY + gH - 2 - (int16_t)((wifiCsiMotionThreshold / 100.0f) * (float)(gH - 4));
  if (thrPy < gY + 1) thrPy = gY + 1;
  if (thrPy > gY + gH - 2) thrPy = gY + gH - 2;
  for (int16_t dx = gX; dx < gX + gW; dx += 6) {
    canvas.drawFastHLine(dx, thrPy, 3, COLOR_WARN);
  }

  int16_t prevPx = -1, prevPy = -1;
  for (uint8_t i = 0; i < WIFI_CSI_HISTORY_LEN; i++) {
    int16_t px = gX + (int16_t)(((int32_t)i * (gW - 1)) / (WIFI_CSI_HISTORY_LEN - 1));
    uint8_t val = wifiCsiHistory[i];
    int16_t bh = (int16_t)(((int32_t)val * (gH - 4)) / 100);
    int16_t py = gY + gH - 2 - bh;
    bool overThr = ((float)val >= wifiCsiMotionThreshold);
    uint16_t lineCol = overThr ? COLOR_RED : COLOR_GREEN;
    uint16_t fillCol = overThr ? 0x6000 : 0x0A42;
    if (bh > 1) {
      canvas.drawFastVLine(px, py + 1, bh - 1, fillCol);
    }
    if (prevPx >= 0) {
      canvas.drawLine(prevPx, prevPy, px, py, lineCol);
    }
    prevPx = px;
    prevPy = py;
  }

  const int16_t sX = 6, sY = 132, sW = 228, sH = 64;
  canvas.fillRoundRect(sX, sY, sW, sH, 5, 0x0821);
  canvas.drawRoundRect(sX, sY, sW, sH, 5, COLOR_HEX_BORDER);

  if (curLang == UI_LANG_RU) {
    drawUiText("\xCF\xEE\xE4\xED\xE5\xF1\xF3\xF9\xE8\xE5 (52)", sX + 6, sY + 4, COLOR_SUBTEXT, 0x0821, 1, 0, 0);
  } else {
    canvas.setTextDatum(top_left);
    canvas.setTextColor(COLOR_SUBTEXT, 0x0821);
    canvas.drawString("CSI Subcarriers (52)", sX + 6, sY + 4);
  }
  char evBuf[24];
  snprintf(evBuf, sizeof(evBuf), "B#%u Ev:%u", (unsigned)wifiCsiBaselineCount, (unsigned)wifiCsiMotionEvents);
  canvas.setTextDatum(top_right);
  canvas.setTextColor(COLOR_SUBTEXT, 0x0821);
  canvas.drawString(evBuf, sX + sW - 6, sY + 4);

  const int16_t spX = 12, spY = 146, spW = 216, spH = 46;
  int16_t prevBx = -1, prevBy = -1;
  for (uint8_t k = 0; k < WIFI_CSI_SUBCARRIERS; k++) {
    int16_t x0 = spX + (int16_t)(((int32_t)k * spW) / WIFI_CSI_SUBCARRIERS);
    float curNorm  = constrain(wifiCsiCurrentAmp[k] / 2.0f, 0.0f, 1.0f);
    float baseNorm = constrain(wifiCsiBaselineAmp[k] / 2.0f, 0.0f, 1.0f);
    int16_t curH = (int16_t)(curNorm * (float)(spH - 2));
    int16_t curY = spY + spH - 1 - curH;
    int16_t baseY = spY + spH - 1 - (int16_t)(baseNorm * (float)(spH - 2));
    float diff = fabsf(wifiCsiCurrentAmp[k] - wifiCsiBaselineAmp[k]);
    uint16_t barCol = (diff > 0.22f) ? COLOR_RED : COLOR_ACCENT;
    if (curH > 0) {
      canvas.fillRect(x0, curY, 3, curH, barCol);
    }
    if (prevBx >= 0) {
      canvas.drawLine(prevBx, prevBy, x0 + 1, baseY, COLOR_WARN);
    }
    prevBx = x0 + 1;
    prevBy = baseY;
  }

  bool isProm = (wifiCsiMode == WIFI_CSI_MODE_PROMISC);
  uint16_t modeBtnCol = isProm ? COLOR_ACCENT : COLOR_WARN;
  canvas.fillRoundRect(6, 202, 110, 34, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(6, 202, 110, 34, 6, modeBtnCol);
  if (curLang == UI_LANG_RU) {
    drawUiText(isProm ? "\xD0\xE5\xE6\xE8\xEC: PROM" : "\xD0\xE5\xE6\xE8\xEC: STA", 61, 213, modeBtnCol, COLOR_HEX_FILL, 1, 1, 1);
    drawUiText(isProm ? "Promiscuous" : "Station", 61, 226, COLOR_SUBTEXT, COLOR_HEX_FILL, 1, 1, 1);
  } else {
    canvas.setTextDatum(middle_center);
    canvas.setTextColor(modeBtnCol, COLOR_HEX_FILL);
    canvas.drawString(isProm ? "Promiscuous" : "Mode: STA", 61, 214);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
    canvas.drawString(isProm ? "Tap -> STA" : "Tap -> PROM", 61, 227);
  }

  uint16_t baseBtnCol = wifiCsiCalibrating ? COLOR_WARN : COLOR_GREEN;
  canvas.fillRoundRect(124, 202, 110, 34, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(124, 202, 110, 34, 6, baseBtnCol);
  if (curLang == UI_LANG_RU) {
    drawUiText(wifiCsiCalibrating ? "\xCA\xC0\xCB\xC8\xC1\xD0..." : "\xC1\xE0\xE7\xE0", 179, 213, baseBtnCol, COLOR_HEX_FILL, 1, 1, 1);
    drawUiText(wifiCsiCalibrating ? "CSI" : "\xC1\xE0\xE7. \xF3\xF0\xEE\xE2\xE5\xED\xFC", 179, 226, COLOR_SUBTEXT, COLOR_HEX_FILL, 1, 1, 1);
  } else if (!isEn) {
    drawUiText(wifiCsiCalibrating ? "CAL..." : uiStr(UIS_CSI_BASELINE), 179, 219, baseBtnCol, COLOR_HEX_FILL, 1, 1, 1);
  } else {
    canvas.setTextDatum(middle_center);
    canvas.setTextColor(baseBtnCol, COLOR_HEX_FILL);
    canvas.drawString(wifiCsiCalibrating ? "Calibrating..." : "Set Baseline", 179, 214);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
    canvas.drawString("Lock quiet ref", 179, 227);
  }
}

void handleWifiCsiScreenTap(int16_t x, int16_t y) {
  // Top-left X -> stop Wi-Fi CSI capture and return to main menu
  if (x <= 44 && y <= 34) {
    stopWifiCsi();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  if (!settingWifiEnabled) return;
  // Top-right channel pill -> step channel in Promiscuous mode
  if (x >= 190 && y <= 34) {
    if (wifiCsiMode == WIFI_CSI_MODE_PROMISC) {
      wifiCsiChannel = (uint8_t)((wifiCsiChannel % 13) + 1);
      esp_wifi_set_channel(wifiCsiChannel, WIFI_SECOND_CHAN_NONE);
      wifiCsiStartBaselineCalibration();
      renderCurrentScreen();
    }
    return;
  }
  // Bottom controls bar (y = 200..238): Mode toggle (Promiscuous <-> STA) & Set Baseline
  if (y >= 200 && y <= 238) {
    if (x >= 4 && x <= 118) {
      wifiCsiToggleMode();
      renderCurrentScreen();
    } else if (x >= 122 && x <= 236) {
      wifiCsiStartBaselineCalibration();
      renderCurrentScreen();
    }
    return;
  }
}

#endif // APP_WIFI_CSI_H
