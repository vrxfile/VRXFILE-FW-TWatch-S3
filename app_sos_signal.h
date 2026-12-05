#ifndef APP_SOS_SIGNAL_H
#define APP_SOS_SIGNAL_H

// ============================================================================
// SOS SIGNAL MODULE (EMERGENCY BEACON: 2400 HZ AUDIO, STROBE & VIBRATION)
// ============================================================================

// Start continuous emergency SOS beacon (max volume beep, max brightness strobe, DRV2605L vibration)
void startSosSignal() {
  stopMorsePlayback();
  sosActive      = true;
  sosStepIdx     = 0;
  sosStepStartMs = millis();
  sosFlashOn     = (SOS_STEP_ACTIVE[0] != 0);
  blState        = BL_STATE_FULL;
  tft.setBrightness(255); // Maximum display brightness
  startCwToneAudio(2400.0f, 1.0f);
  cwToneGateOn = sosFlashOn;
  setMotorVibrate(sosFlashOn);
}

void stopSosSignal() {
  sosActive    = false;
  sosFlashOn   = false;
  cwToneGateOn = false;
  setMotorVibrate(false);
  stopCwToneAudio();
  tft.setBrightness(getFullBrightnessPwm());
}

void updateSosSignal() {
  if (!sosActive) return;
  uint32_t now = millis();
  uint32_t stepDur = (uint32_t)SOS_STEP_UNITS[sosStepIdx] * SOS_UNIT_MS;
  if (now - sosStepStartMs >= stepDur) {
    sosStepStartMs = now;
    sosStepIdx = (uint8_t)((sosStepIdx + 1) % SOS_STEP_COUNT);
    bool nextOn = (SOS_STEP_ACTIVE[sosStepIdx] != 0);
    if (nextOn != sosFlashOn) {
      sosFlashOn   = nextOn;
      cwToneGateOn = nextOn;
      setMotorVibrate(nextOn);
    }
    tft.setBrightness(255);
    renderCurrentScreen();
  }
}

// Draw SOS signal screen (continuous max-volume beep, max-brightness strobe, motor vibration)
void drawSosScreen() {
  uint16_t bgCol   = sosFlashOn ? 0xFFFF : 0x0000;
  uint16_t sosCol  = sosFlashOn ? COLOR_RED : 0x7800;
  canvas.fillScreen(bgCol);

  // Always-visible top-left close X button to stop SOS and exit to main menu
  canvas.fillRoundRect(4, 4, 34, 24, 6, COLOR_BG);
  canvas.drawRoundRect(4, 4, 34, 24, 6, COLOR_RED);
  canvas.drawLine(15, 10, 27, 22, COLOR_RED);
  canvas.drawLine(27, 10, 15, 22, COLOR_RED);

  // Active status badge top-right
  canvas.fillRoundRect(148, 6, 86, 20, 5, sosFlashOn ? COLOR_RED : COLOR_TOPBAR);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_TEXT, sosFlashOn ? COLOR_RED : COLOR_TOPBAR);
  canvas.drawString(sosFlashOn ? "TX ACTIVE" : "STANDBY", 191, 16);

  // Large SOS beacon text
  canvas.setFont(&fonts::Font4);
  canvas.setTextSize(2);
  canvas.setTextColor(sosCol, bgCol);
  canvas.drawString("SOS", 120, 86);
  canvas.setTextSize(1);

  // 9-element Morse visual bar: ... --- ...
  int8_t curSym = SOS_STEP_SYM[sosStepIdx % SOS_STEP_COUNT];
  int16_t sx = 18;
  int16_t sy = 148;
  for (int8_t e = 0; e < 9; e++) {
    bool isDash = (e >= 3 && e <= 5);
    bool isLit  = (e == curSym && sosFlashOn);
    uint16_t elCol = isLit ? COLOR_RED : (sosFlashOn ? 0xC618 : 0x39E7);
    if (isDash) {
      canvas.fillRoundRect(sx, sy - 5, 20, 10, 3, elCol);
      sx += 25;
    } else {
      canvas.fillCircle(sx + 5, sy, 5, elCol);
      sx += 15;
    }
    if (e == 2 || e == 5) sx += 10; // Inter-letter spacing
  }

  // Hardware telemetry footer card
  canvas.fillRoundRect(12, 182, 216, 46, 8, COLOR_BG);
  canvas.drawRoundRect(12, 182, 216, 46, 8, sosFlashOn ? COLOR_RED : COLOR_HEX_BORDER);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_TEXT, COLOR_BG);
  canvas.drawString("MAX VOL 2400Hz | MAX BRI 100%", 120, 197);
  canvas.setTextColor(sosFlashOn ? COLOR_WARN : COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString(sosFlashOn ? "BUZZ + FLASH: ON  (Tap X to stop)" : "MOTOR + LED: GAP  (Tap X to stop)", 120, 215);
}

void handleSosScreenTap(int16_t x, int16_t y) {
  // Top-left X -> stop SOS audio, strobe, and vibration, exit to main menu
  if (x <= 44 && y <= 34) {
    stopSosSignal();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
}

#endif // APP_SOS_SIGNAL_H
