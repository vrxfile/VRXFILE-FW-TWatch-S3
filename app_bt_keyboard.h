#ifndef APP_BT_KEYBOARD_H
#define APP_BT_KEYBOARD_H

// ============================================================================
// BLUETOOTH KEYBOARD MODULE (BLE HID 104-KEY KEYBOARD, 8 PAGES & UI)
// ============================================================================

#define BT_KB_PAGE_COUNT            8
#define BT_KB_MOD_CTRL              0x01
#define BT_KB_MOD_SHIFT             0x02
#define BT_KB_MOD_ALT               0x04
#define BT_KB_MOD_GUI               0x08
#define BLE_HID_APPEARANCE_KEYBOARD 0x03C1

#define BT_KB_FLAG_ALPHA            0x01
#define BT_KB_FLAG_FN               0x02
#define BT_KB_FLAG_NAV              0x04
#define BT_KB_FLAG_LOCK             0x08
#define BT_KB_FLAG_NUM              0x10

// struct BtKbKeyDef is declared in Section 3 before top-level functions for Arduino IDE auto-prototypes

// Page 1 (1/8): QWERTY left block (identical to Wi-Fi connect page 1)
static const BtKbKeyDef BT_KB_PAGE0[12] = {
  {"q", "Q", 0x14, BT_KB_FLAG_ALPHA}, {"w", "W", 0x1A, BT_KB_FLAG_ALPHA},
  {"e", "E", 0x08, BT_KB_FLAG_ALPHA}, {"r", "R", 0x15, BT_KB_FLAG_ALPHA},
  {"a", "A", 0x04, BT_KB_FLAG_ALPHA}, {"s", "S", 0x16, BT_KB_FLAG_ALPHA},
  {"d", "D", 0x07, BT_KB_FLAG_ALPHA}, {"f", "F", 0x09, BT_KB_FLAG_ALPHA},
  {"z", "Z", 0x1D, BT_KB_FLAG_ALPHA}, {"x", "X", 0x1B, BT_KB_FLAG_ALPHA},
  {"c", "C", 0x06, BT_KB_FLAG_ALPHA}, {"v", "V", 0x19, BT_KB_FLAG_ALPHA}
};

// Page 2 (2/8): QWERTY middle block (11 keys, 3 wide keys on row 3 like Wi-Fi connect page 2)
static const BtKbKeyDef BT_KB_PAGE1[11] = {
  {"t", "T", 0x17, BT_KB_FLAG_ALPHA}, {"y", "Y", 0x1C, BT_KB_FLAG_ALPHA},
  {"u", "U", 0x18, BT_KB_FLAG_ALPHA}, {"i", "I", 0x0C, BT_KB_FLAG_ALPHA},
  {"g", "G", 0x0A, BT_KB_FLAG_ALPHA}, {"h", "H", 0x0B, BT_KB_FLAG_ALPHA},
  {"j", "J", 0x0D, BT_KB_FLAG_ALPHA}, {"k", "K", 0x0E, BT_KB_FLAG_ALPHA},
  {"b", "B", 0x05, BT_KB_FLAG_ALPHA}, {"n", "N", 0x11, BT_KB_FLAG_ALPHA},
  {"m", "M", 0x10, BT_KB_FLAG_ALPHA}
};

// Page 3 (3/8): QWERTY right block + full punctuation (including \ and `)
static const BtKbKeyDef BT_KB_PAGE2[12] = {
  {"o", "O", 0x12, BT_KB_FLAG_ALPHA}, {"p", "P", 0x13, BT_KB_FLAG_ALPHA},
  {"[", "{", 0x2F, 0},                {"]", "}", 0x30, 0},
  {"l", "L", 0x0F, BT_KB_FLAG_ALPHA}, {";", ":", 0x33, 0},
  {"'", "\"", 0x34, 0},               {",", "<", 0x36, 0},
  {".", ">", 0x37, 0},                {"/", "?", 0x38, 0},
  {"\\", "|", 0x31, 0},               {"`", "~", 0x35, 0}
};

// Page 4 (4/8): Digits & shifted symbols (identical to Wi-Fi connect page 4)
static const BtKbKeyDef BT_KB_PAGE3[12] = {
  {"1", "!", 0x1E, 0}, {"2", "@", 0x1F, 0}, {"3", "#", 0x20, 0}, {"4", "$", 0x21, 0},
  {"5", "%", 0x22, 0}, {"6", "^", 0x23, 0}, {"7", "&", 0x24, 0}, {"8", "*", 0x25, 0},
  {"9", "(", 0x26, 0}, {"0", ")", 0x27, 0}, {"-", "_", 0x2D, 0}, {"=", "+", 0x2E, 0}
};

// Page 5 (5/8): Function keys F1-F12
static const BtKbKeyDef BT_KB_PAGE4[12] = {
  {"F1",  NULL, 0x3A, BT_KB_FLAG_FN}, {"F2",  NULL, 0x3B, BT_KB_FLAG_FN},
  {"F3",  NULL, 0x3C, BT_KB_FLAG_FN}, {"F4",  NULL, 0x3D, BT_KB_FLAG_FN},
  {"F5",  NULL, 0x3E, BT_KB_FLAG_FN}, {"F6",  NULL, 0x3F, BT_KB_FLAG_FN},
  {"F7",  NULL, 0x40, BT_KB_FLAG_FN}, {"F8",  NULL, 0x41, BT_KB_FLAG_FN},
  {"F9",  NULL, 0x42, BT_KB_FLAG_FN}, {"F10", NULL, 0x43, BT_KB_FLAG_FN},
  {"F11", NULL, 0x44, BT_KB_FLAG_FN}, {"F12", NULL, 0x45, BT_KB_FLAG_FN}
};

// Page 6 (6/8): Navigation, arrows, and editing keys
static const BtKbKeyDef BT_KB_PAGE5[12] = {
  {"Esc",  NULL, 0x29, BT_KB_FLAG_NAV}, {"Tab",  NULL, 0x2B, BT_KB_FLAG_NAV},
  {"Ins",  NULL, 0x49, BT_KB_FLAG_NAV}, {"Del",  NULL, 0x4C, BT_KB_FLAG_NAV},
  {"Home", NULL, 0x4A, BT_KB_FLAG_NAV}, {"Up",   NULL, 0x52, BT_KB_FLAG_NAV},
  {"End",  NULL, 0x4D, BT_KB_FLAG_NAV}, {"PgUp", NULL, 0x4B, BT_KB_FLAG_NAV},
  {"Left", NULL, 0x50, BT_KB_FLAG_NAV}, {"Down", NULL, 0x51, BT_KB_FLAG_NAV},
  {"Right",NULL, 0x4F, BT_KB_FLAG_NAV}, {"PgDn", NULL, 0x4E, BT_KB_FLAG_NAV}
};

// Page 7 (7/8): System keys, Locks, Menu, and Numpad operators
static const BtKbKeyDef BT_KB_PAGE6[12] = {
  {"Caps",  NULL, 0x39, BT_KB_FLAG_LOCK}, {"NumLk", NULL, 0x53, BT_KB_FLAG_LOCK},
  {"ScrLk", NULL, 0x47, BT_KB_FLAG_LOCK}, {"PrtSc", NULL, 0x46, BT_KB_FLAG_LOCK},
  {"Pause", NULL, 0x48, BT_KB_FLAG_LOCK}, {"Menu",  NULL, 0x65, BT_KB_FLAG_LOCK},
  {"KP/",   NULL, 0x54, BT_KB_FLAG_NUM},  {"KP*",   NULL, 0x55, BT_KB_FLAG_NUM},
  {"KP-",   NULL, 0x56, BT_KB_FLAG_NUM},  {"KP+",   NULL, 0x57, BT_KB_FLAG_NUM},
  {"KP.",   NULL, 0x63, BT_KB_FLAG_NUM},  {"KPEnt", NULL, 0x58, BT_KB_FLAG_NUM}
};

// Page 8 (8/8): Full numeric keypad (0-9, ., Enter)
static const BtKbKeyDef BT_KB_PAGE7[12] = {
  {"KP7", NULL, 0x5F, BT_KB_FLAG_NUM}, {"KP8", NULL, 0x60, BT_KB_FLAG_NUM},
  {"KP9", NULL, 0x61, BT_KB_FLAG_NUM}, {"KP0", NULL, 0x62, BT_KB_FLAG_NUM},
  {"KP4", NULL, 0x5C, BT_KB_FLAG_NUM}, {"KP5", NULL, 0x5D, BT_KB_FLAG_NUM},
  {"KP6", NULL, 0x5E, BT_KB_FLAG_NUM}, {"KP.", NULL, 0x63, BT_KB_FLAG_NUM},
  {"KP1", NULL, 0x59, BT_KB_FLAG_NUM}, {"KP2", NULL, 0x5A, BT_KB_FLAG_NUM},
  {"KP3", NULL, 0x5B, BT_KB_FLAG_NUM}, {"KPEnt",NULL, 0x58, BT_KB_FLAG_NUM}
};

// Standard USB HID 1.11 Keyboard Report Descriptor (Report ID 1, raw hex to avoid Arduino macro conflicts)
static const uint8_t BLE_HID_KB_REPORT_MAP[] = {
  0x05, 0x01,       // Usage Page (Generic Desktop)
  0x09, 0x06,       // Usage (Keyboard)
  0xA1, 0x01,       // Collection (Application)
  0x85, 0x01,       //   Report ID (1)
  0x05, 0x07,       //   Usage Page (Key Codes)
  0x19, 0xE0,       //   Usage Minimum (224 - Left Ctrl)
  0x29, 0xE7,       //   Usage Maximum (231 - Right GUI)
  0x15, 0x00,       //   Logical Minimum (0)
  0x25, 0x01,       //   Logical Maximum (1)
  0x75, 0x01,       //   Report Size (1)
  0x95, 0x08,       //   Report Count (8)
  0x81, 0x02,       //   Input (Data, Variable, Absolute) - Modifier byte
  0x95, 0x01,       //   Report Count (1)
  0x75, 0x08,       //   Report Size (8)
  0x81, 0x01,       //   Input (Constant) - Reserved byte
  0x95, 0x05,       //   Report Count (5)
  0x75, 0x01,       //   Report Size (1)
  0x05, 0x08,       //   Usage Page (LEDs)
  0x19, 0x01,       //   Usage Minimum (1 - Num Lock)
  0x29, 0x05,       //   Usage Maximum (5 - Kana)
  0x91, 0x02,       //   Output (Data, Variable, Absolute) - LED report
  0x95, 0x01,       //   Report Count (1)
  0x75, 0x03,       //   Report Size (3)
  0x91, 0x01,       //   Output (Constant) - LED padding
  0x95, 0x06,       //   Report Count (6)
  0x75, 0x08,       //   Report Size (8)
  0x15, 0x00,       //   Logical Minimum (0)
  0x25, 0x65,       //   Logical Maximum (101)
  0x05, 0x07,       //   Usage Page (Key Codes)
  0x19, 0x00,       //   Usage Minimum (0)
  0x29, 0x65,       //   Usage Maximum (101)
  0x81, 0x00,       //   Input (Data, Array) - 6-key rollover array
  0xC0              // End Collection
};

BLEServer* bleHidServer          = NULL;
BLEHIDDevice* bleHidDevice       = NULL;
BLECharacteristic* bleHidKbInput = NULL;
BLECharacteristic* bleHidKbOutput = NULL;
volatile bool bleHidKbConnected  = false;
volatile bool bleHidKbUiDirty    = false;
volatile uint8_t bleHidHostLeds  = 0;
uint8_t btKbPage                 = 0;
uint8_t btKbMods                 = 0;
char btKbLastSent[24]            = "";
bool btKbWifiPaused              = false;
bool btKbWifiWasConnected        = false;

class BleHidKbServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) {
    (void)pServer;
    bleHidKbConnected = true;
#if defined(CONFIG_BLUEDROID_ENABLED)
    if (bleHidKbInput != NULL) {
      BLE2902* desc = (BLE2902*)bleHidKbInput->getDescriptorByUUID(BLEUUID((uint16_t)0x2902));
      if (desc != NULL) {
        desc->setNotifications(true);
      }
    }
#endif
    bleHidKbUiDirty = true;
  }

  void onDisconnect(BLEServer* pServer) {
    bleHidKbConnected = false;
    bleHidKbUiDirty = true;
    if (bleHidKbActive && pServer != NULL) {
      pServer->startAdvertising();
    }
  }
};

class BleHidKbOutputCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pChar) {
    if (pChar != NULL && pChar->getLength() > 0) {
      const uint8_t* data = pChar->getData();
      if (data != NULL) {
        bleHidHostLeds = data[0];
        bleHidKbUiDirty = true;
      }
    }
  }
};

static BleHidKbServerCallbacks bleHidKbServerCb;
static BleHidKbOutputCallbacks bleHidKbOutputCb;
static BLESecurity bleHidKbSecurity;

// Safely disconnect any host, stop BLE advertising, deinit BLE HID, and restore Wi-Fi STA
void stopBleHidKeyboard() {
  bleHidKbStartPending = false;
  bleHidKbActive = false;

  if (bleHidKbConnected && bleHidKbInput != NULL) {
    uint8_t emptyReport[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    bleHidKbInput->setValue(emptyReport, sizeof(emptyReport));
    bleHidKbInput->notify();
    delay(15);
  }

  if (BLEDevice::getInitialized()) {
    BLEDevice::stopAdvertising();
    if (bleHidServer != NULL && bleHidServer->getConnectedCount() > 0) {
      bleHidServer->disconnect(bleHidServer->getConnId());
      delay(60);
    }
  }

  if (bleHidServer != NULL) {
    bleHidServer->setCallbacks(NULL);
  }
  if (bleHidKbOutput != NULL) {
    bleHidKbOutput->setCallbacks(NULL);
  }
  bleHidServer      = NULL;
  bleHidKbInput     = NULL;
  bleHidKbOutput    = NULL;
  bleHidKbConnected = false;
  bleHidKbUiDirty   = false;
  bleHidHostLeds    = 0;
  btKbMods          = 0;

  if (BLEDevice::getInitialized()) {
    BLEDevice::deinit(false);
    delay(80);
  }
  bleStackInitialized = false;

  if (bleHidDevice != NULL) {
    delete bleHidDevice;
    bleHidDevice = NULL;
  }

  if (btKbWifiPaused) {
    btKbWifiPaused = false;
    if (settingWifiEnabled) {
      WiFi.mode(WIFI_STA);
      WiFi.setSleep(false);
      delay(40);
      if (btKbWifiWasConnected) {
        btKbWifiWasConnected = false;
        WiFi.reconnect();
      }
    } else {
      btKbWifiWasConnected = false;
    }
  }
  bleHidPresenterMode = false;
}

// Schedule deferred BLE HID Keyboard bring-up after stopping touch vibration and painting UI
void requestBleHidKeyboardStart() {
  stopTouchVibrationNow();
  bleHidPresenterMode  = false;
  bleHidKbActive       = false;
  bleHidKbConnected    = false;
  bleHidKbUiDirty      = false;
  bleHidHostLeds       = 0;
  btKbPage             = 0;
  btKbMods             = 0;
  btKbLastSent[0]      = '\0';
  bleHidKbStartPending = true;
}

// Start Bluetooth HID Keyboard / Presenter mode (pauses Wi-Fi for DRAM/RF safety, full NULL guards)
void startBleHidKeyboard() {
  bleHidKbStartPending = false;
  stopTouchVibrationNow();
  if (currentScreen != SCREEN_BT_KEYBOARD && currentScreen != SCREEN_BT_PRESENTER) return;

  stopBluetoothScan();
  if (bleHidMouseActive || bleHidMouseStartPending) {
    stopBleHidMouse();
  }
  if (wifiBgScanning) {
    WiFi.scanDelete();
    wifiBgScanning = false;
  }

  // Pause Wi-Fi STA while BLE HID is active: frees ~65 KB internal DRAM and avoids radio/coex aborts
  if (!btKbWifiPaused) {
    btKbWifiWasConnected = (WiFi.status() == WL_CONNECTED);
    WiFi.disconnect(false, false);
    WiFi.mode(WIFI_OFF);
    btKbWifiPaused = true;
    delay(50);
  }

  // Re-initialize BLE with proper HID Keyboard GAP name
  if (BLEDevice::getInitialized()) {
    BLEDevice::stopAdvertising();
    BLEDevice::deinit(false);
    delay(80);
  }

  if (bleHidPresenterMode) {
    BLEDevice::init("T-Watch S3 Pres");
  } else {
    BLEDevice::init("T-Watch S3 KB");
  }
  delay(50);
  bleStackInitialized = BLEDevice::getInitialized();
  if (!bleStackInitialized) {
    stopBleHidKeyboard();
    strncpy(btKbLastSent, "BLE Init Err", sizeof(btKbLastSent) - 1);
    btKbLastSent[sizeof(btKbLastSent) - 1] = '\0';
    if (currentScreen == SCREEN_BT_KEYBOARD || currentScreen == SCREEN_BT_PRESENTER) renderCurrentScreen();
    return;
  }

  // Enable LE Secure Connections + Bonding required by Android 13/14, Windows, iOS, macOS, and Linux HID hosts
#if defined(ESP_LE_AUTH_REQ_SC_BOND)
  bleHidKbSecurity.setAuthenticationMode(ESP_LE_AUTH_REQ_SC_BOND);
#else
  bleHidKbSecurity.setAuthenticationMode(ESP_LE_AUTH_BOND);
#endif
  bleHidKbSecurity.setCapability(ESP_IO_CAP_NONE);
  bleHidKbSecurity.setKeySize(16);
  bleHidKbSecurity.setInitEncryptionKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
  bleHidKbSecurity.setRespEncryptionKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
#if defined(CONFIG_BLUEDROID_ENABLED)
  esp_ble_gap_config_local_icon(BLE_HID_APPEARANCE_KEYBOARD);
#endif

  bleHidServer = BLEDevice::createServer();
  if (bleHidServer == NULL) {
    stopBleHidKeyboard();
    strncpy(btKbLastSent, "BLE Srv Err", sizeof(btKbLastSent) - 1);
    btKbLastSent[sizeof(btKbLastSent) - 1] = '\0';
    if (currentScreen == SCREEN_BT_KEYBOARD || currentScreen == SCREEN_BT_PRESENTER) renderCurrentScreen();
    return;
  }
  bleHidServer->setCallbacks(&bleHidKbServerCb);

  bleHidDevice = new BLEHIDDevice(bleHidServer);
  if (bleHidDevice == NULL) {
    stopBleHidKeyboard();
    strncpy(btKbLastSent, "BLE HID Err", sizeof(btKbLastSent) - 1);
    btKbLastSent[sizeof(btKbLastSent) - 1] = '\0';
    if (currentScreen == SCREEN_BT_KEYBOARD || currentScreen == SCREEN_BT_PRESENTER) renderCurrentScreen();
    return;
  }

  bleHidKbInput  = bleHidDevice->inputReport(1);
  bleHidKbOutput = bleHidDevice->outputReport(1);
  if (bleHidKbInput == NULL) {
    stopBleHidKeyboard();
    strncpy(btKbLastSent, "BLE Rep Err", sizeof(btKbLastSent) - 1);
    btKbLastSent[sizeof(btKbLastSent) - 1] = '\0';
    if (currentScreen == SCREEN_BT_KEYBOARD || currentScreen == SCREEN_BT_PRESENTER) renderCurrentScreen();
    return;
  }
  if (bleHidKbOutput != NULL) {
    bleHidKbOutput->setCallbacks(&bleHidKbOutputCb);
  }

  // Version-agnostic raw buffer setValue avoids Core 2.x std::string vs Core 3.x String conflicts
  BLECharacteristic* pMfg = bleHidDevice->manufacturer();
  if (pMfg != NULL) {
    pMfg->setValue((uint8_t*)"VRXFILE", 7);
  }
  bleHidDevice->pnp(0x02, 0xE502, 0xA111, 0x0210);
  bleHidDevice->hidInfo(0x00, 0x01);
  bleHidDevice->reportMap((uint8_t*)BLE_HID_KB_REPORT_MAP, sizeof(BLE_HID_KB_REPORT_MAP));
  // Set initial battery level BEFORE startServices() to avoid premature notify() during startup
  bleHidDevice->setBatteryLevel((uint8_t)constrain(batteryPercent, 0, 100));
  bleHidDevice->startServices();
  delay(30);

  BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
  BLEService* pHidSvc = bleHidDevice->hidService();
  if (pAdvertising == NULL || pHidSvc == NULL) {
    stopBleHidKeyboard();
    strncpy(btKbLastSent, "BLE Adv Err", sizeof(btKbLastSent) - 1);
    btKbLastSent[sizeof(btKbLastSent) - 1] = '\0';
    if (currentScreen == SCREEN_BT_KEYBOARD || currentScreen == SCREEN_BT_PRESENTER) renderCurrentScreen();
    return;
  }
  pAdvertising->setAppearance(BLE_HID_APPEARANCE_KEYBOARD);
  pAdvertising->addServiceUUID(pHidSvc->getUUID());
  pAdvertising->setScanResponse(true);
#if defined(CONFIG_BLUEDROID_ENABLED)
  pAdvertising->setAdvertisementType(ADV_TYPE_IND);
#endif
  pAdvertising->setMinInterval(0x20);
  pAdvertising->setMaxInterval(0x40);
  pAdvertising->setMinPreferred(0x06);
  pAdvertising->setMaxPreferred(0x12);

  // Explicit <=31-byte Android/iOS-compliant primary ADV (26B KB / 28B Pres) + scan response (23B KB / 25B Pres):
  // Flags(0x06, 3B) + Appearance(0x03C1, 4B) + 16-bit HID UUID(0x1812, 4B) + Name(15B/17B) <= 31B
  BLEAdvertisementData advData;
  advData.setFlags(0x06);
  advData.setAppearance(BLE_HID_APPEARANCE_KEYBOARD);
  advData.setCompleteServices(BLEUUID((uint16_t)0x1812));

  BLEAdvertisementData scanRespData;
  if (bleHidPresenterMode) {
    advData.setName("T-Watch S3 Pres");
    scanRespData.setName("T-Watch S3 Pres");
  } else {
    advData.setName("T-Watch S3 KB");
    scanRespData.setName("T-Watch S3 KB");
  }
  scanRespData.setAppearance(BLE_HID_APPEARANCE_KEYBOARD);
  scanRespData.setCompleteServices(BLEUUID((uint16_t)0x1812));

  pAdvertising->setAdvertisementData(advData);
  pAdvertising->setScanResponseData(scanRespData);
  delay(20);
  pAdvertising->start();

  bleHidKbActive    = true;
  bleHidKbConnected = false;
  bleHidKbUiDirty   = false;
  bleHidHostLeds    = 0;
  btKbPage          = 0;
  btKbMods          = 0;
  btKbLastSent[0]   = '\0';
  if (currentScreen == SCREEN_BT_KEYBOARD || currentScreen == SCREEN_BT_PRESENTER) {
    renderCurrentScreen();
  }
}

// Send one HID keyboard press + release report over BLE GATT notification
void sendBleHidKeyReport(uint8_t mods, uint8_t hidCode, const char* keyLabel) {
  char combo[24];
  combo[0] = '\0';
  if (mods & BT_KB_MOD_CTRL)  strncat(combo, "Ctrl+", sizeof(combo) - strlen(combo) - 1);
  if (mods & BT_KB_MOD_SHIFT) strncat(combo, "Sh+",   sizeof(combo) - strlen(combo) - 1);
  if (mods & BT_KB_MOD_ALT)   strncat(combo, "Alt+",  sizeof(combo) - strlen(combo) - 1);
  if (mods & BT_KB_MOD_GUI)   strncat(combo, "Win+",  sizeof(combo) - strlen(combo) - 1);
  if (keyLabel != NULL && keyLabel[0] != '\0') {
    strncat(combo, keyLabel, sizeof(combo) - strlen(combo) - 1);
  } else if (strlen(combo) > 0 && combo[strlen(combo) - 1] == '+') {
    combo[strlen(combo) - 1] = '\0';
  }
  strncpy(btKbLastSent, combo, sizeof(btKbLastSent) - 1);
  btKbLastSent[sizeof(btKbLastSent) - 1] = '\0';

  if (bleHidKbActive && bleHidKbConnected && bleHidKbInput != NULL) {
    uint8_t pressRep[8]   = { (uint8_t)(mods & 0x0F), 0x00, hidCode, 0x00, 0x00, 0x00, 0x00, 0x00 };
    uint8_t releaseRep[8] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    bleHidKbInput->setValue(pressRep, sizeof(pressRep));
    bleHidKbInput->notify();
    delay(15);
    bleHidKbInput->setValue(releaseRep, sizeof(releaseRep));
    bleHidKbInput->notify();
  }
}

// Lookup key table pointer and key count for current Bluetooth keyboard page (0..7)
const BtKbKeyDef* getBtKbPageKeys(uint8_t page, uint8_t& outCount) {
  outCount = 12;
  switch (page % BT_KB_PAGE_COUNT) {
    case 0: return BT_KB_PAGE0;
    case 1: outCount = 11; return BT_KB_PAGE1;
    case 2: return BT_KB_PAGE2;
    case 3: return BT_KB_PAGE3;
    case 4: return BT_KB_PAGE4;
    case 5: return BT_KB_PAGE5;
    case 6: return BT_KB_PAGE6;
    default: return BT_KB_PAGE7;
  }
}

// Resolve displayed text for a key considering Shift & host Caps Lock LED
const char* getBtKbKeyDisplayLabel(const BtKbKeyDef& key) {
  if (key.shiftLabel == NULL) return key.label;
  bool shiftOn = ((btKbMods & BT_KB_MOD_SHIFT) != 0);
  bool capsOn  = ((bleHidHostLeds & 0x02) != 0);
  bool useUpper = ((key.flags & BT_KB_FLAG_ALPHA) != 0) ? (shiftOn != capsOn) : shiftOn;
  return useUpper ? key.shiftLabel : key.label;
}

// Top-right page badge (1/8..8/8) for Bluetooth keyboard screen
void drawTopRightBtKbPageIcon() {
  uint16_t borderCol = COLOR_ACCENT;
  if (btKbPage == 3) borderCol = COLOR_GREEN;
  else if (btKbPage >= 4) borderCol = COLOR_WARN;

  canvas.fillRoundRect(204, 2, 32, 24, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(204, 2, 32, 24, 6, borderCol);

  char pageBuf[6];
  snprintf(pageBuf, sizeof(pageBuf), "%u/%u", (unsigned)(btKbPage + 1), (unsigned)BT_KB_PAGE_COUNT);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(borderCol, COLOR_HEX_FILL);
  canvas.drawString(pageBuf, 220, 14);
}

// Render Bluetooth HID Keyboard screen (SCREEN_BT_KEYBOARD)
void drawBluetoothKeyboardScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();
  drawTopRightBtKbPageIcon();

  // Header status & sticky modifier bar (y = 31..65, matches Wi-Fi password display box)
  canvas.fillRoundRect(6, 31, 228, 34, 5, COLOR_TOPBAR);
  canvas.drawRoundRect(6, 31, 228, 34, 5, bleHidKbConnected ? COLOR_GREEN : COLOR_HEX_BORDER);

  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(top_left);
  if (bleHidKbConnected) {
    canvas.setTextColor(COLOR_GREEN, COLOR_TOPBAR);
    canvas.drawString("BLE HID: Connected", 11, 34);
  } else if (bleHidKbStartPending) {
    canvas.setTextColor(COLOR_WARN, COLOR_TOPBAR);
    canvas.drawString("BLE HID: Starting...", 11, 34);
  } else if (bleHidKbActive) {
    canvas.setTextColor(COLOR_WARN, COLOR_TOPBAR);
    canvas.drawString("BLE HID: Pairing", 11, 34);
  } else {
    canvas.setTextColor(COLOR_RED, COLOR_TOPBAR);
    canvas.drawString("BLE HID: Error", 11, 34);
  }

  canvas.setTextDatum(top_right);
  if (btKbLastSent[0] != '\0') {
    canvas.setTextColor(COLOR_ACCENT, COLOR_TOPBAR);
    canvas.drawString(btKbLastSent, 229, 34);
  } else {
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
    canvas.drawString("T-Watch S3 KB", 229, 34);
  }

  // 4 sticky modifier chips inside bottom half of header box: Ctrl | Shift | Alt | Win
  const char* modNames[4] = {"Ctrl", "Shift", "Alt", "Win"};
  const uint8_t modBits[4] = {BT_KB_MOD_CTRL, BT_KB_MOD_SHIFT, BT_KB_MOD_ALT, BT_KB_MOD_GUI};
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  for (uint8_t m = 0; m < 4; m++) {
    int16_t mx = (int16_t)(10 + m * 56);
    bool active = ((btKbMods & modBits[m]) != 0);
    uint16_t mFill = active ? COLOR_HEX_ACTIVE : COLOR_BG;
    uint16_t mBord = active ? COLOR_WARN : COLOR_HEX_BORDER;
    uint16_t mTxt  = active ? COLOR_WARN : COLOR_SUBTEXT;
    canvas.fillRoundRect(mx, 46, 52, 16, 3, mFill);
    canvas.drawRoundRect(mx, 46, 52, 16, 3, mBord);
    canvas.setTextColor(mTxt, mFill);
    canvas.drawString(modNames[m], mx + 26, 54);
  }

  // Main key grid (y = 69..192, 3 rows of big 54x38 touch keys matching Wi-Fi connect)
  uint8_t keyCount = 0;
  const BtKbKeyDef* keys = getBtKbPageKeys(btKbPage, keyCount);
  canvas.setTextDatum(middle_center);

  for (uint8_t i = 0; i < keyCount; i++) {
    int16_t bx = 0;
    int16_t by = 0;
    int16_t bw = 54;
    if (btKbPage == 1 && i >= 8) {
      bx = (int16_t)(6 + (i - 8) * 77);
      by = 153;
      bw = 74;
    } else {
      bx = (int16_t)(6 + (i % 4) * 57);
      by = (int16_t)(69 + (i / 4) * 42);
      bw = 54;
    }

    const BtKbKeyDef& k = keys[i];
    const char* dispLbl = getBtKbKeyDisplayLabel(k);

    bool lockLedOn = false;
    if (k.hidCode == 0x39 && (bleHidHostLeds & 0x02)) lockLedOn = true; // Caps Lock LED
    if (k.hidCode == 0x53 && (bleHidHostLeds & 0x01)) lockLedOn = true; // Num Lock LED
    if (k.hidCode == 0x47 && (bleHidHostLeds & 0x04)) lockLedOn = true; // Scroll Lock LED

    uint16_t kFill = lockLedOn ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL;
    uint16_t kBord = COLOR_HEX_BORDER;
    uint16_t kTxt  = COLOR_TEXT;
    if (lockLedOn) {
      kBord = COLOR_GREEN;
      kTxt  = COLOR_GREEN;
    } else if (k.flags & BT_KB_FLAG_FN) {
      kBord = COLOR_ACCENT;
      kTxt  = COLOR_ACCENT;
    } else if (k.flags & BT_KB_FLAG_NAV) {
      kBord = COLOR_WARN;
      kTxt  = COLOR_TEXT;
    } else if (k.flags & BT_KB_FLAG_LOCK) {
      kBord = COLOR_HEX_BORDER;
      kTxt  = COLOR_WARN;
    }

    canvas.fillRoundRect(bx, by, bw, 38, 5, kFill);
    canvas.drawRoundRect(bx, by, bw, 38, 5, kBord);

    if (strlen(dispLbl) >= 4) {
      canvas.setFont(&fonts::Font0);
    } else {
      canvas.setFont(&fonts::Font2);
    }
    canvas.setTextColor(kTxt, kFill);
    canvas.drawString(dispLbl, bx + bw / 2, by + 19);
  }

  // Bottom control row (y = 195..233): Shift | Space | <- | Enter
  bool shiftOn = ((btKbMods & BT_KB_MOD_SHIFT) != 0);
  uint16_t shiftFill = shiftOn ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL;
  uint16_t shiftBord = shiftOn ? COLOR_WARN : COLOR_ACCENT;
  canvas.fillRoundRect(6, 195, 54, 38, 5, shiftFill);
  canvas.drawRoundRect(6, 195, 54, 38, 5, shiftBord);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(shiftOn ? COLOR_WARN : COLOR_TEXT, shiftFill);
  canvas.drawString(shiftOn ? "ABC" : "abc", 33, 214);

  canvas.fillRoundRect(63, 195, 54, 38, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(63, 195, 54, 38, 5, COLOR_HEX_BORDER);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString("Space", 90, 214);

  canvas.fillRoundRect(120, 195, 54, 38, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(120, 195, 54, 38, 5, COLOR_RED);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_RED, COLOR_HEX_FILL);
  canvas.drawString("<-", 147, 214);

  canvas.fillRoundRect(177, 195, 57, 38, 5, COLOR_HEX_ACTIVE);
  canvas.drawRoundRect(177, 195, 57, 38, 5, COLOR_GREEN);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_GREEN, COLOR_HEX_ACTIVE);
  canvas.drawString("Enter", 205, 214);
}

void handleBtKeyboardScreenTap(int16_t x, int16_t y) {
  // Top-left X -> disconnect and disable Bluetooth HID, then return to main menu
  if (x <= 44 && y <= 34) {
    stopBleHidKeyboard();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // Top-right page badge -> cycle 8 keyboard screens (1/8..8/8)
  if (x >= 196 && y <= 34) {
    btKbPage = (uint8_t)((btKbPage + 1U) % BT_KB_PAGE_COUNT);
    renderCurrentScreen();
    return;
  }
  // Sticky modifier chips inside header bar (y = 46..66): Ctrl | Shift | Alt | Win
  if (y >= 46 && y <= 66) {
    if (x >= 8 && x <= 63) {
      btKbMods ^= BT_KB_MOD_CTRL;
    } else if (x >= 64 && x <= 119) {
      btKbMods ^= BT_KB_MOD_SHIFT;
    } else if (x >= 120 && x <= 175) {
      btKbMods ^= BT_KB_MOD_ALT;
    } else if (x >= 176 && x <= 232) {
      if (btKbMods & BT_KB_MOD_GUI) {
        // Second tap on armed Win chip sends standalone Left GUI key (Start / Spotlight)
        sendBleHidKeyReport(BT_KB_MOD_GUI, 0x00, "Win");
        btKbMods = (uint8_t)(btKbMods & ~BT_KB_MOD_GUI);
      } else {
        btKbMods |= BT_KB_MOD_GUI;
      }
    }
    renderCurrentScreen();
    return;
  }
  // Bottom control row (y = 194..236): Shift | Space | <- | Enter
  if (y >= 194 && y <= 236) {
    if (x >= 6 && x <= 60) {
      btKbMods ^= BT_KB_MOD_SHIFT;
      renderCurrentScreen();
      return;
    }
    if (x >= 62 && x <= 117) {
      sendBleHidKeyReport(btKbMods, 0x2C, "Space");
      btKbMods = 0;
      renderCurrentScreen();
      return;
    }
    if (x >= 119 && x <= 174) {
      sendBleHidKeyReport(btKbMods, 0x2A, "Bksp");
      btKbMods = 0;
      renderCurrentScreen();
      return;
    }
    if (x >= 176 && x <= 234) {
      sendBleHidKeyReport(btKbMods, 0x28, "Enter");
      btKbMods = 0;
      renderCurrentScreen();
      return;
    }
  }
  // Main key grid (y = 68..193)
  if (y >= 68 && y < 194) {
    int8_t row = constrain((int8_t)((y - 69) / 42), (int8_t)0, (int8_t)2);
    uint8_t keyCount = 0;
    const BtKbKeyDef* keys = getBtKbPageKeys(btKbPage, keyCount);
    int8_t idx = -1;
    if (btKbPage == 1 && row == 2) {
      int8_t col = constrain((int8_t)((x - 6) / 77), (int8_t)0, (int8_t)2);
      idx = (int8_t)(8 + col);
    } else {
      int8_t col = constrain((int8_t)((x - 6) / 57), (int8_t)0, (int8_t)3);
      idx = (int8_t)(row * 4 + col);
    }
    if (idx >= 0 && idx < (int8_t)keyCount) {
      const BtKbKeyDef& k = keys[idx];
      const char* dispLbl = getBtKbKeyDisplayLabel(k);
      sendBleHidKeyReport(btKbMods, k.hidCode, dispLbl);
      btKbMods = 0;
      renderCurrentScreen();
    }
    return;
  }
}

#endif // APP_BT_KEYBOARD_H
