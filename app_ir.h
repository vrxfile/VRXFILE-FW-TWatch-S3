#ifndef APP_IR_H
#define APP_IR_H

// ============================================================================
// IR REMOTE CONTROL MODULE (SCREEN_IR)
// Extracted from VRXFILE-FW-TWatch-S3.ino: LEDC carrier PWM, NEC/RC-5/RC-6
// transmitters, keypad/settings UI, and touch handlers.
// ============================================================================

// Configure hardware PWM (LEDC) for stable IR carrier (33, 36, or 38 kHz) on GPIO2
// Called strictly AFTER tft.init() so it does not hijack the shared LEDC clock from Light_PWM
void initIrLedc(uint8_t freqKhz) {
  if (freqKhz < 30 || freqKhz > 60) freqKhz = 38;
  if (irLedcInitialized) {
    if (irLedcFreqKhz != freqKhz) {
      ledc_set_freq(IR_LEDC_MODE, IR_LEDC_TIMER, (uint32_t)freqKhz * 1000UL);
      irLedcFreqKhz = freqKhz;
    }
    return;
  }

  ledc_timer_config_t timerCfg = {};
  timerCfg.speed_mode      = IR_LEDC_MODE;
  timerCfg.duty_resolution = IR_LEDC_DUTY_RES;
  timerCfg.timer_num       = IR_LEDC_TIMER;
  timerCfg.freq_hz         = (uint32_t)freqKhz * 1000UL;
  // Prefer APB_CLK (80 MHz), compatible with Light_PWM (12 kHz) on ESP32-S3;
  // if core already locked a different shared LEDC clock, fall back cleanly to LEDC_AUTO_CLK
  timerCfg.clk_cfg         = LEDC_USE_APB_CLK;
  if (ledc_timer_config(&timerCfg) != ESP_OK) {
    timerCfg.clk_cfg       = LEDC_AUTO_CLK;
    ledc_timer_config(&timerCfg);
  }

  ledc_channel_config_t chanCfg = {};
  chanCfg.gpio_num   = IR_SEND_PIN;
  chanCfg.speed_mode = IR_LEDC_MODE;
  chanCfg.channel    = IR_LEDC_CHANNEL;
  chanCfg.intr_type  = LEDC_INTR_DISABLE;
  chanCfg.timer_sel  = IR_LEDC_TIMER;
  chanCfg.duty       = 0;
  chanCfg.hpoint     = 0;
  ledc_channel_config(&chanCfg);

  irLedcInitialized = true;
  irLedcFreqKhz     = freqKhz;
}

// Generate IR burst using hardware PWM (33% duty cycle, exact duration via esp_timer_get_time)
void sendIrMark(uint32_t durationUs) {
  ledc_set_duty(IR_LEDC_MODE, IR_LEDC_CHANNEL, 85);
  ledc_update_duty(IR_LEDC_MODE, IR_LEDC_CHANNEL);
  int64_t endTime = esp_timer_get_time() + (int64_t)durationUs;
  while (esp_timer_get_time() < endTime) {
  }
  ledc_set_duty(IR_LEDC_MODE, IR_LEDC_CHANNEL, 0);
  ledc_update_duty(IR_LEDC_MODE, IR_LEDC_CHANNEL);
}

// Space (IR LED off) for the specified duration in microseconds
void sendIrSpace(uint32_t durationUs) {
  ledc_set_duty(IR_LEDC_MODE, IR_LEDC_CHANNEL, 0);
  ledc_update_duty(IR_LEDC_MODE, IR_LEDC_CHANNEL);
  int64_t endTime = esp_timer_get_time() + (int64_t)durationUs;
  while (esp_timer_get_time() < endTime) {
  }
}

// IR LED test: 5 crisp flashes (150 ms on / 150 ms off) visible on a phone camera
void testIrLedBlink() {
  initIrLedc(irCarrierKhz);
  for (uint8_t i = 0; i < 5; i++) {
    ledc_set_duty(IR_LEDC_MODE, IR_LEDC_CHANNEL, 128);
    ledc_update_duty(IR_LEDC_MODE, IR_LEDC_CHANNEL);
    delay(150);
    ledc_set_duty(IR_LEDC_MODE, IR_LEDC_CHANNEL, 0);
    ledc_update_duty(IR_LEDC_MODE, IR_LEDC_CHANNEL);
    delay(150);
  }
}

// Send 32-bit hex code via NEC protocol over IR LED
void sendIrNecCode(uint32_t code) {
  initIrLedc(irCarrierKhz);
  sendIrMark(9000UL);
  sendIrSpace(4500UL);

  for (int8_t bitIdx = 31; bitIdx >= 0; bitIdx--) {
    sendIrMark(562UL);
    if ((code >> bitIdx) & 1UL) {
      sendIrSpace(1687UL);
    } else {
      sendIrSpace(562UL);
    }
  }

  sendIrMark(562UL);
  sendIrSpace(40000UL);
}

// Send code via RC-5 protocol (Manchester encoding, 14-bit, 889 us half-bit)
void sendIrRc5Code(uint32_t code) {
  initIrLedc(irCarrierKhz);
  uint16_t frame;
  if (code > 0x7FFUL) {
    frame = (uint16_t)(code & 0x3FFFUL);
  } else {
    frame = (uint16_t)(0x3000U | (irToggleBit ? 0x0800U : 0x0000U) | (code & 0x07FFU));
  }
  irToggleBit = !irToggleBit;

  for (int8_t bitIdx = 13; bitIdx >= 0; bitIdx--) {
    if ((frame >> bitIdx) & 1U) {
      sendIrSpace(889UL);
      sendIrMark(889UL);
    } else {
      sendIrMark(889UL);
      sendIrSpace(889UL);
    }
  }
  sendIrSpace(25000UL);
}

// Send code via RC-6 protocol (Mode 0, 444 us base unit)
void sendIrRc6Code(uint32_t code) {
  initIrLedc(irCarrierKhz);
  sendIrMark(2666UL);
  sendIrSpace(889UL);

  sendIrMark(444UL);
  sendIrSpace(444UL);

  for (uint8_t m = 0; m < 3; m++) {
    sendIrSpace(444UL);
    sendIrMark(444UL);
  }

  if (irToggleBit) {
    sendIrMark(889UL);
    sendIrSpace(889UL);
  } else {
    sendIrSpace(889UL);
    sendIrMark(889UL);
  }
  irToggleBit = !irToggleBit;

  int8_t totalBits = 16;
  if (code > 0xFFFFFUL) {
    totalBits = 32;
  } else if (code > 0xFFFFUL) {
    totalBits = 20;
  }

  for (int8_t bitIdx = (int8_t)(totalBits - 1); bitIdx >= 0; bitIdx--) {
    if ((code >> bitIdx) & 1UL) {
      sendIrMark(444UL);
      sendIrSpace(444UL);
    } else {
      sendIrSpace(444UL);
      sendIrMark(444UL);
    }
  }

  sendIrSpace(2666UL);
}

// Button labels for IR screen page 1 (0-9, A-F, CLR, Test LED, Send)
const char* IR_PAD_LABELS[5][4] = {
  {"A",   "B",        "C",    "D"},
  {"7",   "8",        "9",    "E"},
  {"4",   "5",        "6",    "F"},
  {"1",   "2",        "3",    "CLR"},
  {"0",   "Test LED", "Send", ""}
};

// Draw IR transmitter screen (SCREEN_IR: page 1 - code entry, page 2 - settings)
void drawIrScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();
  drawTopRightGearIcon(irSettingsPage);

  if (!irSettingsPage) {
    canvas.fillRoundRect(6, 31, 228, 34, 5, COLOR_TOPBAR);
    canvas.drawRoundRect(6, 31, 228, 34, 5, COLOR_HEX_BORDER);

    canvas.setTextDatum(middle_left);
    canvas.setFont(&fonts::Font2);
    if (irTestNoticeMs != 0 && (millis() - irTestNoticeMs < 1800UL)) {
      canvas.setTextColor(COLOR_WARN, COLOR_TOPBAR);
      canvas.drawString("TEST", 12, 48);
    } else if (irSentNoticeMs != 0 && (millis() - irSentNoticeMs < 1200UL)) {
      canvas.setTextColor(COLOR_GREEN, COLOR_TOPBAR);
      canvas.drawString("SENT", 12, 48);
    } else {
      canvas.setTextColor(COLOR_ACCENT, COLOR_TOPBAR);
      canvas.drawString("0x", 12, 48);
    }

    canvas.setTextDatum(middle_right);
    canvas.setFont(&fonts::Font4);
    canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
    canvas.drawString(irHexStr, 228, 49);

    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);

    for (int8_t r = 0; r < 5; r++) {
      for (int8_t c = 0; c < 4; c++) {
        if (r == 4 && c == 3) continue;

        int16_t bx = 6 + c * 57;
        int16_t by = 69 + r * 34;
        int16_t bw = 54;
        int16_t bh = 31;

        if (r == 4) {
          if (c == 0) {
            bx = 6;
            bw = 54;
          } else if (c == 1) {
            bx = 63;
            bw = 82;
          } else {
            bx = 148;
            bw = 83;
          }
        }

        const char* lbl = IR_PAD_LABELS[r][c];
        uint16_t fillCol = COLOR_HEX_FILL;
        uint16_t bordCol = COLOR_HEX_BORDER;

        if (strcmp(lbl, "Send") == 0) {
          fillCol = COLOR_HEX_ACTIVE;
          bordCol = COLOR_GREEN;
        } else if (strcmp(lbl, "Test LED") == 0) {
          fillCol = COLOR_HEX_ACTIVE;
          bordCol = COLOR_WARN;
        } else if (strcmp(lbl, "CLR") == 0) {
          bordCol = COLOR_RED;
        } else if (lbl[0] >= 'A' && lbl[0] <= 'F') {
          fillCol = COLOR_HEX_ACTIVE;
          bordCol = COLOR_ACCENT;
        }

        canvas.fillRoundRect(bx, by, bw, bh, 5, fillCol);
        canvas.drawRoundRect(bx, by, bw, bh, 5, bordCol);
        canvas.setTextColor(strcmp(lbl, "Test LED") == 0 ? COLOR_WARN : COLOR_TEXT, fillCol);
        canvas.drawString(lbl, bx + bw / 2, by + bh / 2);
      }
    }
  } else {
    canvas.setTextDatum(top_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
    canvas.drawString("IR SETTINGS", 120, 36);

    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString("Protocol:", 120, 62);

    const char* protoLabels[3] = {"NEC", "RC-5", "RC-6"};
    canvas.setTextDatum(middle_center);
    for (int8_t i = 0; i < 3; i++) {
      int16_t bx = 10 + i * 76;
      int16_t by = 82;
      int16_t bw = 68;
      int16_t bh = 40;
      bool sel = ((uint8_t)irProtocol == (uint8_t)i);

      uint16_t fillCol = sel ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL;
      uint16_t bordCol = sel ? COLOR_WARN       : COLOR_HEX_BORDER;
      canvas.fillRoundRect(bx, by, bw, bh, 6, fillCol);
      canvas.drawRoundRect(bx, by, bw, bh, 6, bordCol);
      canvas.setTextColor(sel ? COLOR_WARN : COLOR_TEXT, fillCol);
      canvas.drawString(protoLabels[i], bx + bw / 2, by + bh / 2);
    }

    canvas.setTextDatum(top_center);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString("Frequency:", 120, 134);

    const uint8_t freqVals[3] = {33, 36, 38};
    const char* freqLabels[3] = {"33 kHz", "36 kHz", "38 kHz"};
    canvas.setTextDatum(middle_center);
    for (int8_t i = 0; i < 3; i++) {
      int16_t bx = 10 + i * 76;
      int16_t by = 154;
      int16_t bw = 68;
      int16_t bh = 40;
      bool sel = (irCarrierKhz == freqVals[i]);

      uint16_t fillCol = sel ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL;
      uint16_t bordCol = sel ? COLOR_GREEN      : COLOR_HEX_BORDER;
      canvas.fillRoundRect(bx, by, bw, bh, 6, fillCol);
      canvas.drawRoundRect(bx, by, bw, bh, 6, bordCol);
      canvas.setTextColor(sel ? COLOR_GREEN : COLOR_TEXT, fillCol);
      canvas.drawString(freqLabels[i], bx + bw / 2, by + bh / 2);
    }

    char infoBuf[32];
    snprintf(infoBuf, sizeof(infoBuf), "Active: %s  %u kHz",
             protoLabels[(uint8_t)irProtocol], (uint16_t)irCarrierKhz);
    canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
    canvas.drawString(infoBuf, 120, 216);
  }
}

// Handle button press on IR screen page 1
void handleIrButton(const char* label) {
  if (strcmp(label, "CLR") == 0) {
    snprintf(irHexStr, sizeof(irHexStr), "0");
    irSentNoticeMs = 0;
    irTestNoticeMs = 0;
    return;
  }

  if (strcmp(label, "Test LED") == 0) {
    irSentNoticeMs = 0;
    irTestNoticeMs = millis();
    renderCurrentScreen();
    testIrLedBlink();
    irTestNoticeMs = millis();
    return;
  }

  if (strcmp(label, "Send") == 0) {
    irTestNoticeMs = 0;
    uint32_t code = (uint32_t)strtoul(irHexStr, NULL, 16);
    if (irProtocol == IR_PROTO_NEC) {
      sendIrNecCode(code);
    } else if (irProtocol == IR_PROTO_RC5) {
      sendIrRc5Code(code);
    } else {
      sendIrRc6Code(code);
    }
    irSentNoticeMs = millis();
    return;
  }

  char ch = label[0];
  if ((ch >= '0' && ch <= '9') || (ch >= 'A' && ch <= 'F')) {
    irSentNoticeMs = 0;
    irTestNoticeMs = 0;
    if (strcmp(irHexStr, "0") == 0) {
      irHexStr[0] = ch;
      irHexStr[1] = '\0';
    } else if (strlen(irHexStr) < 8) {
      uint8_t len = (uint8_t)strlen(irHexStr);
      irHexStr[len] = ch;
      irHexStr[len + 1] = '\0';
    }
  }
}

// Handle touch tap on IR remote control screen (SCREEN_IR)
void handleIrScreenTap(int16_t x, int16_t y) {
  if (x <= 44 && y <= 34) {
    irSettingsPage = false;
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }

  if (x >= 196 && y <= 34) {
    irSettingsPage = !irSettingsPage;
    renderCurrentScreen();
    return;
  }

  if (!irSettingsPage) {
    if (y >= 68) {
      int8_t row = (int8_t)((y - 69) / 34);
      row = constrain(row, (int8_t)0, (int8_t)4);
      if (row == 4) {
        if (x < 62) {
          handleIrButton("0");
        } else if (x < 147) {
          handleIrButton("Test LED");
        } else {
          handleIrButton("Send");
        }
      } else {
        int8_t col = (int8_t)((x - 6) / 57);
        col = constrain(col, (int8_t)0, (int8_t)3);
        handleIrButton(IR_PAD_LABELS[row][col]);
      }
      renderCurrentScreen();
    }
  } else {
    if (y >= 80 && y <= 126) {
      if (x >= 10 && x <= 78)        irProtocol = IR_PROTO_NEC;
      else if (x >= 86 && x <= 154)  irProtocol = IR_PROTO_RC5;
      else if (x >= 162 && x <= 230) irProtocol = IR_PROTO_RC6;
      renderCurrentScreen();
    } else if (y >= 152 && y <= 198) {
      if (x >= 10 && x <= 78)        irCarrierKhz = 33;
      else if (x >= 86 && x <= 154)  irCarrierKhz = 36;
      else if (x >= 162 && x <= 230) irCarrierKhz = 38;
      initIrLedc(irCarrierKhz);
      renderCurrentScreen();
    }
  }
}

#endif // APP_IR_H
