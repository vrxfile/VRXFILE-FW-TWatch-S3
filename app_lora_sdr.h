#ifndef APP_LORA_SDR_H
#define APP_LORA_SDR_H

// ============================================================================
// LORA SDR SPECTRUM ANALYZER MODULE (SCREEN_LORA_SDR, SX1262 BARE-METAL SPI)
// Analogous to Wi-Fi SDR: 52-bin sub-GHz RF spectrum, Peak Hold, 48-row Inferno/
// Magma waterfall, cursor tuning, SCAN/LOCK mode, and RSSI audio monitor.
// Launches ONLY when LoRa power (settingPowerLora) is enabled in Settings.
// Frequency span is selected automatically from settingLoraFreqMhz (433/868/915/920).
// ============================================================================

#define LORA_SDR_BINS           52
#define LORA_SDR_WF_ROWS        48
#define LORA_SDR_SWEEP_BATCH    4      // Bins sampled per loop() tick for responsive touch
#define LORA_SDR_LOCK_STEP_MS   80UL

SPIClass loraSdrSpi(HSPI);

bool     loraSdrActive          = false;
bool     loraSdrChipReady       = false;
bool     loraSdrLockMode        = false;
bool     loraSdrAudioDemod      = false;
uint8_t  loraSdrCursorBin       = 26;
uint8_t  loraSdrScanBin         = 0;
uint16_t loraSdrBandMhz         = 868;
uint32_t loraSdrStartHz         = 863000000UL;
uint32_t loraSdrEndHz           = 873000000UL;
int8_t   loraSdrBinDbm[LORA_SDR_BINS];
int8_t   loraSdrPeakDbmArr[LORA_SDR_BINS];
uint8_t  loraSdrSpecBins[LORA_SDR_BINS];
uint8_t  loraSdrPeakBins[LORA_SDR_BINS];
uint8_t  loraSdrWaterfall[LORA_SDR_WF_ROWS][LORA_SDR_BINS];
int8_t   loraSdrNoiseFloorDbm   = -122;
int8_t   loraSdrMaxPeakDbm      = -122;
uint32_t loraSdrLastStepMs      = 0;
uint32_t loraSdrSweepCount      = 0;

// Map settingLoraFreqMhz (433 / 868 / 915 / 920) to sub-GHz scan span & SX1262 CalibrateImage constants
static void loraSdrSelectBandFromSettings(uint8_t& outImgC1, uint8_t& outImgC2) {
  loraSdrBandMhz = sanitizeLoraFreqMhz(settingLoraFreqMhz);
  if (loraSdrBandMhz == 433) {
    loraSdrStartHz = 430000000UL;
    loraSdrEndHz   = 440000000UL;
    outImgC1       = 0x6B;
    outImgC2       = 0x6F;
  } else if (loraSdrBandMhz == 915) {
    loraSdrStartHz = 902000000UL;
    loraSdrEndHz   = 928000000UL;
    outImgC1       = 0xE1;
    outImgC2       = 0xE9;
  } else if (loraSdrBandMhz == 920) {
    loraSdrStartHz = 915000000UL;
    loraSdrEndHz   = 928000000UL;
    outImgC1       = 0xE1;
    outImgC2       = 0xE9;
  } else {
    // Default 868 MHz EU ISM band
    loraSdrBandMhz = 868;
    loraSdrStartHz = 863000000UL;
    loraSdrEndHz   = 873000000UL;
    outImgC1       = 0xD7;
    outImgC2       = 0xDB;
  }
}

static uint32_t loraSdrBinToHz(uint8_t binIdx) {
  if (binIdx >= LORA_SDR_BINS) binIdx = LORA_SDR_BINS - 1;
  uint32_t spanHz = loraSdrEndHz - loraSdrStartHz;
  return loraSdrStartHz + (uint32_t)(((uint64_t)spanHz * (uint64_t)binIdx) / (uint64_t)(LORA_SDR_BINS - 1));
}

static uint8_t loraSdrDbmToBin(int16_t dbm) {
  // Map -124 dBm.. -36 dBm -> 0..255
  int32_t v = ((int32_t)(dbm + 124) * 255) / 88;
  if (v < 0) v = 0;
  if (v > 255) v = 255;
  return (uint8_t)v;
}

static bool sx1262WaitBusy(uint32_t timeoutMs) {
  uint32_t t0 = millis();
  while (digitalRead(LORA_BUSY_PIN) == HIGH) {
    if ((uint32_t)(millis() - t0) >= timeoutMs) {
      return false;
    }
    delayMicroseconds(40);
  }
  return true;
}

static bool sx1262WriteCmd(uint8_t opcode, const uint8_t* params, uint8_t paramLen) {
  if (!sx1262WaitBusy(15)) return false;
  loraSdrSpi.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));
  digitalWrite(LORA_CS_PIN, LOW);
  loraSdrSpi.transfer(opcode);
  for (uint8_t i = 0; i < paramLen; i++) {
    loraSdrSpi.transfer(params[i]);
  }
  digitalWrite(LORA_CS_PIN, HIGH);
  loraSdrSpi.endTransaction();
  return sx1262WaitBusy(15);
}

static bool sx1262WriteReg(uint16_t addr, uint8_t val) {
  uint8_t buf[3] = {(uint8_t)(addr >> 8), (uint8_t)(addr & 0xFF), val};
  return sx1262WriteCmd(0x0D, buf, 3);
}

static bool sx1262SetRfFrequency(uint32_t freqHz) {
  uint32_t rfReg = (uint32_t)(((uint64_t)freqHz << 25) / 32000000ULL);
  uint8_t buf[4] = {
    (uint8_t)((rfReg >> 24) & 0xFF),
    (uint8_t)((rfReg >> 16) & 0xFF),
    (uint8_t)((rfReg >> 8) & 0xFF),
    (uint8_t)(rfReg & 0xFF)
  };
  return sx1262WriteCmd(0x86, buf, 4);
}

// Read SX1262 instantaneous RSSI via GetRssiInst (0x15)
static bool sx1262ReadRssiInst(int8_t& outDbm) {
  if (!sx1262WaitBusy(10)) return false;
  loraSdrSpi.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));
  digitalWrite(LORA_CS_PIN, LOW);
  loraSdrSpi.transfer(0x15);         // GetRssiInst opcode
  (void)loraSdrSpi.transfer(0x00);   // Status byte (NOP)
  uint8_t rssiRaw = loraSdrSpi.transfer(0x00);
  digitalWrite(LORA_CS_PIN, HIGH);
  loraSdrSpi.endTransaction();

  int16_t dbm = -((int16_t)rssiRaw / 2);
  if (dbm < -126) dbm = -126;
  if (dbm > -20)  dbm = -20;
  outDbm = (int8_t)dbm;
  return true;
}

static bool sx1262InitForSdr(uint8_t imgC1, uint8_t imgC2) {
  pinMode(LORA_CS_PIN, OUTPUT);
  digitalWrite(LORA_CS_PIN, HIGH);
  pinMode(LORA_RST_PIN, OUTPUT);
  pinMode(LORA_BUSY_PIN, INPUT);
  pinMode(LORA_DIO1_PIN, INPUT);

  loraSdrSpi.begin(LORA_SCLK_PIN, LORA_MISO_PIN, LORA_MOSI_PIN, LORA_CS_PIN);

  // Hardware reset pulse on SX1262 NRESET (IO8)
  digitalWrite(LORA_RST_PIN, LOW);
  delay(4);
  digitalWrite(LORA_RST_PIN, HIGH);
  delay(10);

  if (!sx1262WaitBusy(50)) return false;

  // 1. Standby RC (0x80, 0x00)
  uint8_t stbyRc = 0x00;
  if (!sx1262WriteCmd(0x80, &stbyRc, 1)) return false;

  // 2. Enable DC-DC regulator (0x96, 0x01)
  uint8_t regMode = 0x01;
  (void)sx1262WriteCmd(0x96, &regMode, 1);

  // 3. Configure DIO3 as TCXO supply 1.8V (0x02), 5 ms delay (0x000140)
  uint8_t tcxoCfg[4] = {0x02, 0x00, 0x01, 0x40};
  (void)sx1262WriteCmd(0x97, tcxoCfg, 4);

  // 4. Configure DIO2 as automatic RF switch control (0x9D, 0x01)
  uint8_t dio2En = 0x01;
  (void)sx1262WriteCmd(0x9D, &dio2En, 1);

  // 5. Full calibration + band-specific image rejection calibration
  uint8_t calAll = 0x7F;
  (void)sx1262WriteCmd(0x89, &calAll, 1);
  delay(8);
  uint8_t calImg[2] = {imgC1, imgC2};
  (void)sx1262WriteCmd(0x98, calImg, 2);
  delay(4);

  // 6. Select GFSK packet type (0x8A, 0x00) for fast wideband RSSI sweeping (~234 kHz RX BW)
  uint8_t pktGfsk = 0x00;
  (void)sx1262WriteCmd(0x8A, &pktGfsk, 1);

  // SetModulationParams (0x8B): BR ~200 kbps, no pulse shaping, RX BW 0x0A (234.3 kHz), fdev ~50 kHz
  uint8_t modParams[8] = {0x00, 0x14, 0x00, 0x00, 0x0A, 0x00, 0xCC, 0xCD};
  (void)sx1262WriteCmd(0x8B, modParams, 8);

  // 7. Enable RX Boosted Gain (reg 0x08AC = 0x96) for maximum sensitivity
  (void)sx1262WriteReg(0x08AC, 0x96);

  // Verify chip responds to GetStatus (0xC0) with non-0x00 / non-0xFF status byte
  if (!sx1262WaitBusy(15)) return false;
  loraSdrSpi.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));
  digitalWrite(LORA_CS_PIN, LOW);
  uint8_t chipStatus = loraSdrSpi.transfer(0xC0);
  (void)loraSdrSpi.transfer(0x00);
  digitalWrite(LORA_CS_PIN, HIGH);
  loraSdrSpi.endTransaction();

  return (chipStatus != 0x00 && chipStatus != 0xFF);
}

static bool sx1262SampleFrequencyDbm(uint32_t freqHz, int8_t& outDbm) {
  uint8_t stbyXosc = 0x01;
  if (!sx1262WriteCmd(0x80, &stbyXosc, 1)) return false;
  if (!sx1262SetRfFrequency(freqHz)) return false;
  uint8_t rxSingle[3] = {0x00, 0x00, 0x00};
  if (!sx1262WriteCmd(0x82, rxSingle, 3)) return false;
  delayMicroseconds(350);
  return sx1262ReadRssiInst(outDbm);
}

static void loraSdrPushWaterfallRow() {
  int8_t minDbm = -20;
  int8_t maxDbm = -126;
  for (uint8_t b = 0; b < LORA_SDR_BINS; b++) {
    int8_t d = loraSdrBinDbm[b];
    if (d < minDbm) minDbm = d;
    if (d > maxDbm) maxDbm = d;
    uint8_t lvl = loraSdrDbmToBin(d);
    loraSdrSpecBins[b] = lvl;
    if (lvl > loraSdrPeakBins[b]) {
      loraSdrPeakBins[b] = lvl;
    }
    if (d > loraSdrPeakDbmArr[b]) {
      loraSdrPeakDbmArr[b] = d;
    }
  }
  loraSdrNoiseFloorDbm = minDbm;
  loraSdrMaxPeakDbm    = maxDbm;

  memmove(&loraSdrWaterfall[1][0], &loraSdrWaterfall[0][0],
          (size_t)(LORA_SDR_WF_ROWS - 1) * LORA_SDR_BINS);
  memcpy(&loraSdrWaterfall[0][0], loraSdrSpecBins, LORA_SDR_BINS);
  loraSdrSweepCount++;

  if (loraSdrAudioDemod) {
    int8_t curDbm = loraSdrBinDbm[loraSdrCursorBin];
    if (curDbm > (loraSdrNoiseFloorDbm + 6)) {
      float pitchHz = 280.0f + (float)(curDbm + 120) * 20.0f;
      if (pitchHz < 260.0f) pitchHz = 260.0f;
      if (pitchHz > 2400.0f) pitchHz = 2400.0f;
      startCwToneAudio(pitchHz, 0.22f);
      cwToneGateOn = true;
    } else {
      cwToneGateOn = false;
    }
  }
}

void resetLoraSdrPeaks() {
  memcpy(loraSdrPeakBins, loraSdrSpecBins, sizeof(loraSdrPeakBins));
  memcpy(loraSdrPeakDbmArr, loraSdrBinDbm, sizeof(loraSdrPeakDbmArr));
}

bool startLoraSdr() {
  if (!settingPowerLora) {
    loraSdrActive = false;
    loraSdrChipReady = false;
    return false;
  }
  uint8_t imgC1 = 0xD7, imgC2 = 0xDB;
  loraSdrSelectBandFromSettings(imgC1, imgC2);

  for (uint8_t i = 0; i < LORA_SDR_BINS; i++) {
    loraSdrBinDbm[i]     = -122;
    loraSdrPeakDbmArr[i] = -122;
  }
  memset(loraSdrSpecBins, 0, sizeof(loraSdrSpecBins));
  memset(loraSdrPeakBins, 0, sizeof(loraSdrPeakBins));
  memset(loraSdrWaterfall, 0, sizeof(loraSdrWaterfall));
  loraSdrLockMode      = false;
  loraSdrAudioDemod    = false;
  loraSdrCursorBin     = LORA_SDR_BINS / 2;
  loraSdrScanBin       = 0;
  loraSdrNoiseFloorDbm = -122;
  loraSdrMaxPeakDbm    = -122;
  loraSdrSweepCount    = 0;
  loraSdrLastStepMs    = millis();

  loraSdrChipReady = sx1262InitForSdr(imgC1, imgC2);
  loraSdrActive    = true;
  return true;
}

void stopLoraSdr() {
  if (loraSdrAudioDemod) {
    loraSdrAudioDemod = false;
    stopCwToneAudio();
  }
  if (!loraSdrActive) return;
  if (loraSdrChipReady) {
    // Put SX1262 into cold sleep (0x84, 0x00) to minimize current
    uint8_t sleepCfg = 0x00;
    (void)sx1262WriteCmd(0x84, &sleepCfg, 1);
  }
  loraSdrSpi.end();
  loraSdrChipReady = false;
  loraSdrActive    = false;
}

void updateLoraSdr() {
  if (!loraSdrActive || !settingPowerLora || !loraSdrChipReady) return;
  uint32_t now = millis();

  if (loraSdrLockMode) {
    if (now - loraSdrLastStepMs < LORA_SDR_LOCK_STEP_MS) return;
    loraSdrLastStepMs = now;

    int8_t measDbm = -122;
    if (sx1262SampleFrequencyDbm(loraSdrBinToHz(loraSdrCursorBin), measDbm)) {
      loraSdrBinDbm[loraSdrCursorBin] = measDbm;
      loraSdrPushWaterfallRow();
      if (blState != BL_STATE_OFF) renderCurrentScreen();
    }
    return;
  }

  // Non-blocking SCAN sweep: sample LORA_SDR_SWEEP_BATCH bins per loop() call
  for (uint8_t k = 0; k < LORA_SDR_SWEEP_BATCH; k++) {
    int8_t measDbm = -122;
    if (sx1262SampleFrequencyDbm(loraSdrBinToHz(loraSdrScanBin), measDbm)) {
      loraSdrBinDbm[loraSdrScanBin] = measDbm;
    }
    loraSdrScanBin++;
    if (loraSdrScanBin >= LORA_SDR_BINS) {
      loraSdrScanBin = 0;
      loraSdrPushWaterfallRow();
      if (blState != BL_STATE_OFF) renderCurrentScreen();
      break;
    }
  }
}

void drawLoraSdrScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right SCAN / LOCK badge
  uint16_t modeCol = loraSdrLockMode ? COLOR_WARN : COLOR_ACCENT;
  canvas.fillRoundRect(200, 2, 36, 24, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(200, 2, 36, 24, 6, modeCol);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(modeCol, COLOR_HEX_FILL);
  canvas.drawString(loraSdrLockMode ? "LOCK" : "SCAN", 218, 14);

  if (!settingPowerLora) {
    canvas.fillRoundRect(10, 82, 220, 76, 8, COLOR_TOPBAR);
    canvas.drawRoundRect(10, 82, 220, 76, 8, COLOR_WARN);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_WARN, COLOR_TOPBAR);
    canvas.drawString("LoRa power OFF", 120, 108);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
    canvas.drawString("Enable in Settings -> Power", 120, 134);
    return;
  }

  // RF Tuner header strip (y = 30..53)
  float curMhz  = (float)loraSdrBinToHz(loraSdrCursorBin) / 1000000.0f;
  int8_t curDbm = loraSdrBinDbm[loraSdrCursorBin];
  canvas.fillRoundRect(6, 30, 228, 23, 5, COLOR_TOPBAR);
  canvas.drawRoundRect(6, 30, 228, 23, 5, COLOR_HEX_BORDER);

  char freqStr[24];
  snprintf(freqStr, sizeof(freqStr), "%.2fMHz (%uM)", curMhz, (unsigned)loraSdrBandMhz);
  canvas.setTextDatum(middle_left);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_ACCENT, COLOR_TOPBAR);
  canvas.drawString(freqStr, 12, 41);

  char rssiStr[22];
  if (loraSdrChipReady) {
    snprintf(rssiStr, sizeof(rssiStr), "%ddBm", (int)curDbm);
  } else {
    snprintf(rssiStr, sizeof(rssiStr), "SX1262 ERR");
  }
  uint16_t rssiCol = !loraSdrChipReady ? COLOR_RED :
                     ((curDbm >= -75) ? COLOR_RED : ((curDbm >= -98) ? COLOR_WARN : COLOR_GREEN));
  canvas.setTextDatum(middle_right);
  canvas.setTextColor(rssiCol, COLOR_TOPBAR);
  canvas.drawString(rssiStr, 228, 41);

  // Spectrum plot (x = 6..234, y = 56..117, width 228, height 61)
  const int16_t spX = 6;
  const int16_t spY = 56;
  const int16_t spW = 228;
  const int16_t spH = 61;
  canvas.fillRect(spX, spY, spW, spH, 0x0022);
  canvas.drawRect(spX, spY, spW, spH, COLOR_HEX_BORDER);

  for (uint8_t g = 1; g <= 3; g++) {
    int16_t gy = spY + (spH * g) / 4;
    canvas.drawFastHLine(spX + 1, gy, spW - 2, 0x10A4);
  }

  int16_t prevPx = -1, prevPy = -1;
  for (uint8_t b = 0; b < LORA_SDR_BINS; b++) {
    int16_t bx = spX + 2 + ((int16_t)b * (spW - 4)) / LORA_SDR_BINS;
    int16_t bw = ((spW - 4) / LORA_SDR_BINS);
    if (bw < 3) bw = 3;

    uint8_t v = loraSdrSpecBins[b];
    int16_t barH = ((int16_t)v * (spH - 4)) / 255;
    if (barH > 0) {
      uint8_t lutIdx = (uint8_t)(v >> 3);
      if (lutIdx > 31) lutIdx = 31;
      canvas.fillRect(bx, spY + spH - 2 - barH, bw, barH, SPEC_COLOR_LUT[lutIdx]);
    }

    uint8_t pk = loraSdrPeakBins[b];
    int16_t py = spY + spH - 2 - (((int16_t)pk * (spH - 4)) / 255);
    int16_t px = bx + bw / 2;
    if (prevPx >= 0) {
      canvas.drawLine(prevPx, prevPy, px, py, COLOR_TEXT);
    }
    prevPx = px;
    prevPy = py;
  }

  // Tuned cursor needle
  int16_t tuneX = spX + 4 + (((int16_t)loraSdrCursorBin * (spW - 8)) / (LORA_SDR_BINS - 1));
  canvas.drawFastVLine(tuneX, spY + 1, spH - 2, COLOR_WARN);

  // Frequency ruler (y = 119..127)
  float fStart = (float)loraSdrStartHz / 1000000.0f;
  float fMid   = (float)(loraSdrStartHz + (loraSdrEndHz - loraSdrStartHz) / 2UL) / 1000000.0f;
  float fEnd   = (float)loraSdrEndHz / 1000000.0f;
  char fBuf[16];
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  snprintf(fBuf, sizeof(fBuf), "%.0f", fStart);
  canvas.setTextDatum(top_left);
  canvas.drawString(fBuf, 8, 119);
  snprintf(fBuf, sizeof(fBuf), "%.1f", fMid);
  canvas.setTextDatum(top_center);
  canvas.drawString(fBuf, 120, 119);
  snprintf(fBuf, sizeof(fBuf), "%.0fMHz", fEnd);
  canvas.setTextDatum(top_right);
  canvas.drawString(fBuf, 234, 119);

  // Scrolling SDR Waterfall spectrogram (x = 6..234, y = 129..187, 48 rows -> 58px)
  const int16_t wfX = 6;
  const int16_t wfY = 129;
  const int16_t wfW = 228;
  const int16_t wfH = 58;
  canvas.fillRect(wfX, wfY, wfW, wfH, 0x0022);
  for (uint8_t r = 0; r < LORA_SDR_WF_ROWS; r++) {
    int16_t ry = wfY + 1 + ((int16_t)r * (wfH - 2)) / LORA_SDR_WF_ROWS;
    int16_t rh = 2;
    if (ry + rh > wfY + wfH - 1) rh = (wfY + wfH - 1) - ry;
    if (rh <= 0) continue;
    for (uint8_t b = 0; b < LORA_SDR_BINS; b++) {
      uint8_t cIdx = (uint8_t)(loraSdrWaterfall[r][b] >> 3);
      if (cIdx > 31) cIdx = 31;
      int16_t bx = wfX + 2 + ((int16_t)b * (wfW - 4)) / LORA_SDR_BINS;
      canvas.fillRect(bx, ry, 5, rh, SPEC_COLOR_LUT[cIdx]);
    }
  }
  canvas.drawRect(wfX, wfY, wfW, wfH, COLOR_HEX_BORDER);
  canvas.drawFastVLine(tuneX, wfY + 1, wfH - 2, COLOR_WARN);

  // Telemetry line (y = 190..204)
  char statBuf[42];
  if (loraSdrChipReady) {
    snprintf(statBuf, sizeof(statBuf), "SX1262 %uM PK:%ddBm NF:%ddBm",
             (unsigned)loraSdrBandMhz, (int)loraSdrMaxPeakDbm, (int)loraSdrNoiseFloorDbm);
  } else {
    snprintf(statBuf, sizeof(statBuf), "SX1262 not responding on SPI");
  }
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(loraSdrChipReady ? COLOR_SUBTEXT : COLOR_RED, COLOR_BG);
  canvas.drawString(statBuf, 120, 197);

  // Bottom control bar (y = 209..236)
  canvas.fillRoundRect(6, 209, 56, 27, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(6, 209, 56, 27, 6, COLOR_ACCENT);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString("< FRQ", 34, 222);

  canvas.fillRoundRect(66, 209, 60, 27, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(66, 209, 60, 27, 6, COLOR_HEX_BORDER);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString("PK RST", 96, 222);

  uint16_t audCol = loraSdrAudioDemod ? COLOR_GREEN : COLOR_SUBTEXT;
  canvas.fillRoundRect(130, 209, 46, 27, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(130, 209, 46, 27, 6, audCol);
  canvas.setTextColor(audCol, COLOR_HEX_FILL);
  canvas.drawString(loraSdrAudioDemod ? "AUD+" : "AUD", 153, 222);

  canvas.fillRoundRect(180, 209, 54, 27, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(180, 209, 54, 27, 6, COLOR_ACCENT);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString("FRQ >", 207, 222);
}

void handleLoraSdrScreenTap(int16_t x, int16_t y) {
  // Top-left X -> put SX1262 to sleep and return to main menu
  if (x <= 44 && y <= 34) {
    stopLoraSdr();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  if (!settingPowerLora) return;

  // Top-right SCAN / LOCK toggle
  if (x >= 196 && y <= 34) {
    loraSdrLockMode = !loraSdrLockMode;
    loraSdrLastStepMs = 0;
    renderCurrentScreen();
    return;
  }

  // Tap directly on spectrum or waterfall to position frequency cursor
  if (x >= 6 && x <= 234 && y >= 56 && y <= 187) {
    int32_t bin = ((int32_t)(x - 6) * (LORA_SDR_BINS - 1) + 114) / 228;
    if (bin < 0) bin = 0;
    if (bin >= LORA_SDR_BINS) bin = LORA_SDR_BINS - 1;
    loraSdrCursorBin = (uint8_t)bin;
    renderCurrentScreen();
    return;
  }

  // Bottom control bar (y = 208..238)
  if (y >= 208 && y <= 238) {
    if (x <= 64) {
      loraSdrCursorBin = (loraSdrCursorBin >= 2) ? (uint8_t)(loraSdrCursorBin - 2) : (LORA_SDR_BINS - 1);
      renderCurrentScreen();
    } else if (x <= 128) {
      resetLoraSdrPeaks();
      renderCurrentScreen();
    } else if (x <= 178) {
      loraSdrAudioDemod = !loraSdrAudioDemod;
      if (!loraSdrAudioDemod) {
        stopCwToneAudio();
      }
      renderCurrentScreen();
    } else {
      loraSdrCursorBin = (uint8_t)((loraSdrCursorBin + 2) % LORA_SDR_BINS);
      renderCurrentScreen();
    }
    return;
  }
}

#endif // APP_LORA_SDR_H
