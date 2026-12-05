#ifndef APP_BT_PRESENTER_H
#define APP_BT_PRESENTER_H

// ============================================================================
// BLUETOOTH PRESENTER MODULE (BLE HID SLIDE CLICKER & UI)
// ============================================================================

#define BT_PRES_BTN_COUNT  9
#define BT_PRES_STYLE_NAV  0
#define BT_PRES_STYLE_NEXT 1
#define BT_PRES_STYLE_PLAY 2
#define BT_PRES_STYLE_ESC  3
#define BT_PRES_STYLE_DIM  4

static const BtPresenterBtn BT_PRESENTER_BTNS[BT_PRES_BTN_COUNT] = {
  {  6,  61, 111, 43, "< Left",     "Left",  0x00,            0x50, BT_PRES_STYLE_NAV  },
  {123,  61, 111, 43, "Right >",    "Right", 0x00,            0x4F, BT_PRES_STYLE_NEXT },
  {  6, 109, 111, 39, "Page Up",    "PgUp",  0x00,            0x4B, BT_PRES_STYLE_NAV  },
  {123, 109, 111, 39, "Page Down",  "PgDn",  0x00,            0x4E, BT_PRES_STYLE_NAV  },
  {  6, 153, 111, 39, "F5",         "F5",    0x00,            0x3E, BT_PRES_STYLE_PLAY },
  {123, 153, 111, 39, "Shift + F5", "F5",    BT_KB_MOD_SHIFT, 0x3E, BT_PRES_STYLE_PLAY },
  {  6, 197,  73, 38, "Esc",        "Esc",   0x00,            0x29, BT_PRES_STYLE_ESC  },
  { 84, 197,  73, 38, "B",          "B",     0x00,            0x05, BT_PRES_STYLE_DIM  },
  {162, 197,  72, 38, ".",          ".",     0x00,            0x37, BT_PRES_STYLE_DIM  }
};

// Render single-screen Bluetooth HID Presenter (SCREEN_BT_PRESENTER)
// Schedule deferred BLE HID Presenter bring-up (uses BLE HID Keyboard profile on a single slide-control screen)
void requestBleHidPresenterStart() {
  stopTouchVibrationNow();
  bleHidPresenterMode  = true;
  bleHidKbActive       = false;
  bleHidKbConnected    = false;
  bleHidKbUiDirty      = false;
  bleHidHostLeds       = 0;
  btKbPage             = 0;
  btKbMods             = 0;
  btKbLastSent[0]      = '\0';
  bleHidKbStartPending = true;
}

void drawBluetoothPresenterScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Status banner (y = 31..56): BLE HID connection state + last sent presenter key
  canvas.fillRoundRect(6, 31, 228, 25, 5, COLOR_TOPBAR);
  canvas.drawRoundRect(6, 31, 228, 25, 5, bleHidKbConnected ? COLOR_GREEN : COLOR_HEX_BORDER);

  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(middle_left);
  if (bleHidKbConnected) {
    canvas.setTextColor(COLOR_GREEN, COLOR_TOPBAR);
    canvas.drawString("BLE HID: Connected", 11, 43);
  } else if (bleHidKbStartPending) {
    canvas.setTextColor(COLOR_WARN, COLOR_TOPBAR);
    canvas.drawString("BLE HID: Starting...", 11, 43);
  } else if (bleHidKbActive) {
    canvas.setTextColor(COLOR_WARN, COLOR_TOPBAR);
    canvas.drawString("BLE HID: Pairing", 11, 43);
  } else {
    canvas.setTextColor(COLOR_RED, COLOR_TOPBAR);
    canvas.drawString("BLE HID: Error", 11, 43);
  }

  canvas.setTextDatum(middle_right);
  if (btKbLastSent[0] != '\0') {
    canvas.setTextColor(COLOR_ACCENT, COLOR_TOPBAR);
    canvas.drawString(btKbLastSent, 229, 43);
  } else {
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
    canvas.drawString("T-Watch S3 Pres", 229, 43);
  }

  // 9 large single-screen presenter buttons (4 ergonomic rows: y = 61..235)
  canvas.setTextDatum(middle_center);
  for (uint8_t i = 0; i < BT_PRES_BTN_COUNT; i++) {
    const BtPresenterBtn& b = BT_PRESENTER_BTNS[i];
    uint16_t bFill = COLOR_HEX_FILL;
    uint16_t bBord = COLOR_ACCENT;
    uint16_t bTxt  = COLOR_TEXT;

    if (b.style == BT_PRES_STYLE_NEXT) {
      bFill = COLOR_HEX_ACTIVE;
      bBord = COLOR_GREEN;
      bTxt  = COLOR_GREEN;
    } else if (b.style == BT_PRES_STYLE_PLAY) {
      bFill = COLOR_HEX_ACTIVE;
      bBord = COLOR_WARN;
      bTxt  = COLOR_WARN;
    } else if (b.style == BT_PRES_STYLE_ESC) {
      bFill = COLOR_HEX_FILL;
      bBord = COLOR_RED;
      bTxt  = COLOR_RED;
    } else if (b.style == BT_PRES_STYLE_DIM) {
      bFill = COLOR_HEX_FILL;
      bBord = COLOR_HEX_BORDER;
      bTxt  = COLOR_TEXT;
    }

    canvas.fillRoundRect(b.x, b.y, b.w, b.h, 6, bFill);
    canvas.drawRoundRect(b.x, b.y, b.w, b.h, 6, bBord);

    if (i == 8) {
      canvas.setFont(&fonts::Font4);
      canvas.setTextColor(bTxt, bFill);
      canvas.drawString(b.label, b.x + b.w / 2, b.y + b.h / 2 - 4);
    } else {
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(bTxt, bFill);
      canvas.drawString(b.label, b.x + b.w / 2, b.y + b.h / 2);
    }
  }
}

void handleBtPresenterScreenTap(int16_t x, int16_t y) {
  // Top-left X -> disconnect and disable Bluetooth HID Presenter, then return to main menu
  if (x <= 44 && y <= 34) {
    stopBleHidKeyboard();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // Check 9 single-screen presenter buttons
  for (uint8_t i = 0; i < BT_PRES_BTN_COUNT; i++) {
    const BtPresenterBtn& b = BT_PRESENTER_BTNS[i];
    if (x >= b.x && x < (b.x + b.w) && y >= b.y && y < (b.y + b.h)) {
      sendBleHidKeyReport(b.mods, b.hidCode, b.sentLabel);
      renderCurrentScreen();
      return;
    }
  }
}

#endif // APP_BT_PRESENTER_H
