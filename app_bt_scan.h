#ifndef APP_BT_SCAN_H
#define APP_BT_SCAN_H

// ============================================================================
// BLUETOOTH SCAN MODULE (BLE 5.0 ASYNC SCANNER, DETAIL VIEW & UI)
// ============================================================================

// Decode BLE manufacturer from 16-bit Bluetooth SIG Company Identifier
const char* lookupBleCompanyName(uint16_t companyId) {
  switch (companyId) {
    case 0x004C: return "Apple";
    case 0x0075: return "Samsung";
    case 0x0006: return "Microsoft";
    case 0x00E0: return "Google";
    case 0x038F: return "Xiaomi";
    case 0x0059: return "Nordic Semi";
    case 0x02E5: return "Espressif";
    case 0x0157: return "Huawei";
    case 0x012D: return "Sony";
    case 0x0087: return "Garmin";
    case 0x009E: return "Bose";
    case 0x0057: return "Harman/JBL";
    case 0x00C4: return "LG Electronics";
    case 0x0002: return "Intel";
    case 0x000A: return "Qualcomm";
    case 0x0131: return "Cypress/Inf";
    case 0x00D2: return "Dialog Semi";
    case 0x0171: return "Amazon";
    default:     return "Unknown";
  }
}

// Decode BLE GAP Appearance to human-readable device type
const char* lookupBleAppearance(uint16_t app) {
  uint16_t cat = (uint16_t)(app >> 6);
  switch (cat) {
    case 1:  return "Phone";
    case 2:  return "Computer";
    case 3:  return "Watch";
    case 4:  return "Clock";
    case 13: return "Heart Rate";
    case 15: return "HID Input";
    case 16: return "Running Sens";
    case 18: return "Cycling Sens";
    case 21: return "Audio/Headset";
    case 49: return "Beacon/Tag";
    default: return "BLE Device";
  }
}

// Parse textual MAC "aa:bb:cc:dd:ee:ff" into 6 bytes and uppercase string
void formatBleMacUpper(const char* src, char* outStr, size_t outLen, uint8_t outBytes[6]) {
  memset(outBytes, 0, 6);
  unsigned int b[6] = {0, 0, 0, 0, 0, 0};
  if (sscanf(src, "%x:%x:%x:%x:%x:%x", &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) == 6) {
    for (int i = 0; i < 6; i++) outBytes[i] = (uint8_t)b[i];
    snprintf(outStr, outLen, "%02X:%02X:%02X:%02X:%02X:%02X",
             outBytes[0], outBytes[1], outBytes[2], outBytes[3], outBytes[4], outBytes[5]);
  } else {
    strncpy(outStr, src, outLen - 1);
    outStr[outLen - 1] = '\0';
    for (size_t i = 0; outStr[i] != '\0'; i++) {
      if (outStr[i] >= 'a' && outStr[i] <= 'z') outStr[i] = (char)(outStr[i] - 32);
    }
  }
}

// Shut down BLE scan controller and restore Wi-Fi STA mode cleanly (prevents Wi-Fi scan starvation)
void restoreWifiAfterBleScan() {
  if (!bleHidKbActive && !bleHidMouseActive && BLEDevice::getInitialized()) {
    BLEDevice::deinit(false);
    delay(40);
    bleStackInitialized = false;
  }
  if (btWifiPausedForBle) {
    btWifiPausedForBle = false;
    if (settingWifiEnabled) {
      WiFi.mode(WIFI_STA);
      WiFi.setSleep(false);
      delay(40);
    }
  } else if (btWifiSleepForBle) {
    btWifiSleepForBle = false;
    if (settingWifiEnabled) {
      WiFi.setSleep(false);
    }
  }
}

// Non-blocking Bluedroid completion callback (runs on Core 0 BTC task; only sets flag)
void onBleScanComplete(BLEScanResults scanResults) {
  (void)scanResults;
  btScanDoneFlag = true;
}

// Stop BLE scan, release results buffer, deinit BLE radio, and restore Wi-Fi STA
void stopBluetoothScan() {
  btScanPending  = false;
  btScanRunning  = false;
  btScanDoneFlag = false;
  if (bleStackInitialized && BLEDevice::getInitialized()) {
    BLEScan* pScan = BLEDevice::getScan();
    if (pScan != NULL) {
      pScan->stop();
      pScan->clearResults();
    }
  }
  restoreWifiAfterBleScan();
}

// Prepare and start scanning nearby Bluetooth devices (vibration silenced)
void requestBluetoothScan() {
  stopTouchVibrationNow();
  if (btScanRunning) {
    stopBluetoothScan();
  }
  btDeviceCount  = 0;
  btScrollOffset = 0;
  btSelectedIdx  = -1;
  btView         = BT_VIEW_SCANNING;
  btScanDoneFlag = false;
  btScanPending  = true;
}

// Start non-blocking asynchronous BLE scan with Wi-Fi/BLE coexistence protection
void runBluetoothScanNow() {
  btScanPending = false;
  stopTouchVibrationNow();
  if (currentScreen != SCREEN_BT_SCAN) return;

  // Cancel any active Wi-Fi background scan to avoid 2.4 GHz radio deadlock
  if (wifiBgScanning) {
    WiFi.scanDelete();
    wifiBgScanning = false;
  }

  // Handle ESP32-S3 shared 2.4 GHz Wi-Fi/BLE coexistence cleanly
  if (WiFi.status() == WL_CONNECTED) {
    WiFi.setSleep(true); // Required by ESP-IDF when Wi-Fi and BLE share the radio
    btWifiSleepForBle = true;
  } else {
    WiFi.mode(WIFI_OFF);
    btWifiPausedForBle = true;
    btWifiSleepForBle  = false;
    delay(20);
  }

  if (!BLEDevice::getInitialized()) {
    BLEDevice::init("");
    delay(30);
  }
  bleStackInitialized = BLEDevice::getInitialized();
  if (!bleStackInitialized) {
    restoreWifiAfterBleScan();
    btView = BT_VIEW_LIST;
    renderCurrentScreen();
    return;
  }

  BLEScan* pScan = BLEDevice::getScan();
  if (pScan == NULL) {
    restoreWifiAfterBleScan();
    btView = BT_VIEW_LIST;
    renderCurrentScreen();
    return;
  }

  // Coexistence-safe 50% duty cycle (100 ms interval, 50 ms window) prevents RF starvation
  pScan->stop();
  pScan->clearResults();
  pScan->setActiveScan(true);
  pScan->setInterval(160);
  pScan->setWindow(80);

  btScanDoneFlag = false;
  btScanStartMs  = millis();
  btScanRunning  = true;

  // Asynchronous non-blocking scan (never blocks loopTask on infinite semaphore wait)
  bool started = pScan->start(BT_SCAN_DURATION_SEC, onBleScanComplete, false);
  if (!started) {
    btScanRunning = false;
    pScan->clearResults();
    restoreWifiAfterBleScan();
    btView = BT_VIEW_LIST;
    renderCurrentScreen();
  }
}

// Poll asynchronous BLE scan in loop(), collect results on completion or watchdog timeout
void updateBluetoothScan() {
  if (!btScanRunning) return;

  uint32_t elapsed = millis() - btScanStartMs;
  bool timedOut = (elapsed >= BT_SCAN_TIMEOUT_MS);
  if (!btScanDoneFlag && !timedOut) return;

  btScanRunning = false;
  BLEScan* pScan = (bleStackInitialized && BLEDevice::getInitialized()) ? BLEDevice::getScan() : NULL;
  if (pScan != NULL && timedOut && !btScanDoneFlag) {
    pScan->stop();
    delay(10);
  }
  btScanDoneFlag = false;

  btDeviceCount = 0;
  if (pScan != NULL) {
#if ESP_IDF_VERSION_MAJOR >= 5
    BLEScanResults* scanRes = pScan->getResults();
    int foundCount = (scanRes != NULL) ? scanRes->getCount() : 0;
#else
    BLEScanResults scanResVal = pScan->getResults();
    BLEScanResults* scanRes = &scanResVal;
    int foundCount = scanRes->getCount();
#endif

    for (int i = 0; i < foundCount && btDeviceCount < BT_SCAN_MAX; i++) {
      BLEAdvertisedDevice dev = scanRes->getDevice(i);
      BtDeviceEntry& d = btDevices[btDeviceCount];
      memset(&d, 0, sizeof(BtDeviceEntry));

      formatBleMacUpper(dev.getAddress().toString().c_str(), d.macStr, sizeof(d.macStr), d.mac);

      if (dev.haveName()) {
        strncpy(d.name, dev.getName().c_str(), sizeof(d.name) - 1);
        d.name[sizeof(d.name) - 1] = '\0';
      } else {
        d.name[0] = '\0';
      }

      d.rssi = (int8_t)dev.getRSSI();
      if (dev.haveTXPower()) {
        d.txPower    = dev.getTXPower();
        d.hasTxPower = true;
      } else {
        d.txPower    = -127;
        d.hasTxPower = false;
      }
      d.addrType = (uint8_t)dev.getAddressType();

      if (dev.haveManufacturerData() && dev.getManufacturerData().length() >= 2) {
        const uint8_t* mfg = (const uint8_t*)dev.getManufacturerData().c_str();
        d.companyId    = (uint16_t)((uint16_t)mfg[0] | ((uint16_t)mfg[1] << 8));
        d.hasCompanyId = true;
        strncpy(d.vendor, lookupBleCompanyName(d.companyId), sizeof(d.vendor) - 1);
      } else {
        d.hasCompanyId = false;
        strncpy(d.vendor, lookupOuiVendor(d.mac), sizeof(d.vendor) - 1);
      }

      if (dev.haveAppearance()) {
        d.appearance = dev.getAppearance();
        strncpy(d.devType, lookupBleAppearance(d.appearance), sizeof(d.devType) - 1);
      } else {
        d.appearance = 0;
        strncpy(d.devType, "BLE Device", sizeof(d.devType) - 1);
      }

      if (dev.haveServiceUUID()) {
        strncpy(d.serviceUuid, dev.getServiceUUID().toString().c_str(), sizeof(d.serviceUuid) - 1);
        d.serviceUuid[sizeof(d.serviceUuid) - 1] = '\0';
      } else {
        strncpy(d.serviceUuid, "None", sizeof(d.serviceUuid) - 1);
      }

      btDeviceCount++;
    }

    pScan->clearResults();
  }

  restoreWifiAfterBleScan();

  // Sort by RSSI signal strength (nearest devices at top)
  for (int16_t i = 0; i < btDeviceCount - 1; i++) {
    for (int16_t j = i + 1; j < btDeviceCount; j++) {
      if (btDevices[j].rssi > btDevices[i].rssi) {
        BtDeviceEntry tmp = btDevices[i];
        btDevices[i] = btDevices[j];
        btDevices[j] = tmp;
      }
    }
  }

  btView = BT_VIEW_LIST;
  if (currentScreen == SCREEN_BT_SCAN) {
    renderCurrentScreen();
  }
}

// Draw Bluetooth scan screen
void drawBluetoothScanScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  if (btView == BT_VIEW_SCANNING) {
    canvas.fillRoundRect(10, 56, 220, 148, 8, COLOR_HEX_FILL);
    canvas.drawRoundRect(10, 56, 220, 148, 8, COLOR_ACCENT);

    // Bluetooth icon centered on scanning card
    int16_t cx = 120, cy = 94;
    canvas.drawLine(cx, cy - 14, cx, cy + 14, COLOR_ACCENT);
    canvas.drawLine(cx, cy - 14, cx + 9, cy - 6, COLOR_ACCENT);
    canvas.drawLine(cx + 9, cy - 6, cx - 7, cy + 6, COLOR_ACCENT);
    canvas.drawLine(cx - 7, cy - 6, cx + 9, cy + 6, COLOR_ACCENT);
    canvas.drawLine(cx + 9, cy + 6, cx, cy + 14, COLOR_ACCENT);

    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
    canvas.drawString("Scanning BLE...", 120, 134);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
    canvas.drawString("Searching nearby devices (3s)", 120, 166);
    return;
  }

  if (btView == BT_VIEW_LIST) {
    drawTopRightRescanIcon();

    // Scroll triangle buttons on top-right and bottom-right
    bool canUp = (btScrollOffset > 0);
    uint16_t upCol = canUp ? COLOR_ACCENT : COLOR_HEX_BORDER;
    canvas.fillRoundRect(200, 34, 34, 44, 6, COLOR_HEX_FILL);
    canvas.drawRoundRect(200, 34, 34, 44, 6, upCol);
    canvas.fillTriangle(217, 46, 207, 64, 227, 64, upCol);

    bool canDown = (btScrollOffset + BT_VISIBLE_ROWS < btDeviceCount);
    uint16_t downCol = canDown ? COLOR_ACCENT : COLOR_HEX_BORDER;
    canvas.fillRoundRect(200, 190, 34, 44, 6, COLOR_HEX_FILL);
    canvas.drawRoundRect(200, 190, 34, 44, 6, downCol);
    canvas.fillTriangle(217, 222, 207, 204, 227, 204, downCol);

    char cntBuf[16];
    snprintf(cntBuf, sizeof(cntBuf), "%d/%d",
             (btDeviceCount > 0) ? (int)(btScrollOffset + 1) : 0, (int)btDeviceCount);
    canvas.setFont(&fonts::Font0);
    canvas.setTextDatum(middle_center);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString(cntBuf, 217, 134);

    if (btDeviceCount == 0) {
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
      canvas.drawString("No BLE devices", 100, 134);
      return;
    }

    for (int16_t row = 0; row < BT_VISIBLE_ROWS; row++) {
      int16_t idx = btScrollOffset + row;
      if (idx >= btDeviceCount) break;
      const BtDeviceEntry& d = btDevices[idx];
      int16_t ry = (int16_t)(34 + row * 41);
      bool hasName = (d.name[0] != '\0');
      uint16_t rssiCol = (d.rssi >= -60) ? COLOR_GREEN : ((d.rssi >= -78) ? COLOR_WARN : COLOR_RED);

      canvas.fillRoundRect(6, ry, 188, 37, 5, COLOR_HEX_FILL);
      canvas.drawRoundRect(6, ry, 188, 37, 5, hasName ? COLOR_ACCENT : COLOR_HEX_BORDER);

      char topLine[22];
      if (hasName) {
        strncpy(topLine, d.name, 19);
        topLine[19] = '\0';
      } else {
        strncpy(topLine, d.macStr, 17);
        topLine[17] = '\0';
      }

      canvas.setTextDatum(top_left);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(hasName ? COLOR_TEXT : COLOR_ACCENT, COLOR_HEX_FILL);
      canvas.drawString(topLine, 12, ry + 3);

      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
      canvas.drawString(hasName ? d.macStr : d.vendor, 12, ry + 23);

      char rssiBuf[12];
      snprintf(rssiBuf, sizeof(rssiBuf), "%ddB", (int)d.rssi);
      canvas.setTextDatum(top_right);
      canvas.setTextColor(rssiCol, COLOR_HEX_FILL);
      canvas.drawString(rssiBuf, 188, ry + 23);
    }
    return;
  }

  // BT_VIEW_DETAIL: basic information about selected Bluetooth device
  if (btSelectedIdx >= 0 && btSelectedIdx < btDeviceCount) {
    const BtDeviceEntry& d = btDevices[btSelectedIdx];
    canvas.fillRoundRect(8, 33, 224, 151, 8, COLOR_HEX_FILL);
    canvas.drawRoundRect(8, 33, 224, 151, 8, COLOR_ACCENT);

    canvas.setTextDatum(top_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
    char titleCut[22];
    strncpy(titleCut, (d.name[0] != '\0') ? d.name : "<Unnamed BLE>", 20);
    titleCut[20] = '\0';
    canvas.drawString(titleCut, 120, 39);
    canvas.drawFastHLine(16, 58, 208, COLOR_HEX_BORDER);

    char rssiVal[24];
    const char* sigQual = (d.rssi >= -60) ? "Strong" : ((d.rssi >= -78) ? "Medium" : "Weak");
    snprintf(rssiVal, sizeof(rssiVal), "%d dBm (%s)", (int)d.rssi, sigQual);

    char txVal[16];
    if (d.hasTxPower) snprintf(txVal, sizeof(txVal), "%d dBm", (int)d.txPower);
    else strncpy(txVal, "N/A", sizeof(txVal) - 1);

    const char* addrTypeStr = (d.addrType == 0) ? "Public" : ((d.addrType == 1) ? "Random" : "RPA");
    char typeBuf[28];
    snprintf(typeBuf, sizeof(typeBuf), "%s / %s", addrTypeStr, d.devType);

    char uuidShort[22];
    strncpy(uuidShort, d.serviceUuid, 20);
    uuidShort[20] = '\0';

    const char* labels[6] = { "MAC:", "Vendor:", "RSSI:", "TX Pwr:", "Type:", "UUID:" };
    const char* vals[6]   = { d.macStr, d.vendor, rssiVal, txVal, typeBuf, uuidShort };

    canvas.setFont(&fonts::Font0);
    for (uint8_t r = 0; r < 6; r++) {
      int16_t ly = (int16_t)(66 + r * 19);
      canvas.setTextDatum(top_left);
      canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
      canvas.drawString(labels[r], 16, ly);

      canvas.setTextDatum(top_right);
      uint16_t valCol = (r == 0) ? COLOR_ACCENT : ((r == 2) ? ((d.rssi >= -60) ? COLOR_GREEN : COLOR_WARN) : COLOR_TEXT);
      canvas.setTextColor(valCol, COLOR_HEX_FILL);
      canvas.drawString(vals[r], 224, ly);
    }
  }

  // OK button to return to Bluetooth devices list
  canvas.fillRoundRect(56, 192, 128, 40, 8, COLOR_HEX_ACTIVE);
  canvas.drawRoundRect(56, 192, 128, 40, 8, COLOR_GREEN);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_GREEN, COLOR_HEX_ACTIVE);
  canvas.drawString("OK", 120, 212);
}

// Handle touch tap on Bluetooth scan screen
void handleBluetoothScanScreenTap(int16_t x, int16_t y) {
  // Top-left X -> stop BLE scan and return to main menu
  if (x <= 44 && y <= 34) {
    stopBluetoothScan();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }

  if (btView == BT_VIEW_LIST) {
    // BLE rescan button in top-right corner (vibration silenced)
    if (x >= 196 && y <= 34) {
      stopTouchVibrationNow();
      requestBluetoothScan();
      renderCurrentScreen();
      return;
    }
    // Scroll up (top-right triangle)
    if (x >= 196 && y >= 32 && y <= 94) {
      if (btScrollOffset > 0) {
        btScrollOffset--;
        renderCurrentScreen();
      }
      return;
    }
    // Scroll down (bottom-right triangle)
    if (x >= 196 && y >= 178 && y <= 239) {
      if (btScrollOffset + BT_VISIBLE_ROWS < btDeviceCount) {
        btScrollOffset++;
        renderCurrentScreen();
      }
      return;
    }
    // Select Bluetooth device -> show device details
    if (x >= 4 && x <= 195 && y >= 34 && y < 34 + BT_VISIBLE_ROWS * 41) {
      int16_t row = (int16_t)((y - 34) / 41);
      int16_t idx = (int16_t)(btScrollOffset + row);
      if (idx >= 0 && idx < btDeviceCount) {
        btSelectedIdx = idx;
        btView = BT_VIEW_DETAIL;
        renderCurrentScreen();
      }
      return;
    }
  } else if (btView == BT_VIEW_DETAIL) {
    if (x >= 52 && x <= 188 && y >= 186 && y <= 236) {
      btView = BT_VIEW_LIST;
      btSelectedIdx = -1;
      renderCurrentScreen();
      return;
    }
  }
}

#endif // APP_BT_SCAN_H
