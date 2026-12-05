#ifndef APP_ABOUT_FIRMWARE_H
#define APP_ABOUT_FIRMWARE_H

// ============================================================================
// ABOUT FIRMWARE MODULE (VERSION, DEVICE, AUTHOR & CONTACT DETAILS)
// ============================================================================

// Draw "About firmware" screen (name, version, device, author, emails)
void drawAboutFirmwareScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  canvas.setTextDatum(top_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
  canvas.drawString("ABOUT FIRMWARE", 120, 31);

  canvas.fillRoundRect(8, 44, 224, 188, 8, COLOR_TOPBAR);
  canvas.drawRoundRect(8, 44, 224, 188, 8, COLOR_ACCENT);

  // Firmware name
  canvas.setTextDatum(top_left);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString("FIRMWARE:", 16, 52);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_ACCENT, COLOR_TOPBAR);
  canvas.drawString(FW_NAME, 16, 62);

  canvas.drawFastHLine(14, 83, 212, COLOR_HEX_BORDER);

  // Firmware version (3 dot-separated numbers)
  char verBuf[24];
  snprintf(verBuf, sizeof(verBuf), "%u.%u.%u",
           (unsigned)FW_VERSION_MAJOR,
           (unsigned)FW_VERSION_MINOR,
           (unsigned)FW_VERSION_PATCH);
  canvas.setTextDatum(middle_left);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString("VERSION:", 16, 95);
  canvas.setTextDatum(middle_right);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_GREEN, COLOR_TOPBAR);
  canvas.drawString(verBuf, 224, 95);

  // Device name
  canvas.setTextDatum(top_left);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString("DEVICE:", 16, 108);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
  canvas.drawString(DEVICE_NAME, 16, 118);

  canvas.drawFastHLine(14, 139, 212, COLOR_HEX_BORDER);

  // Author
  canvas.setTextDatum(top_left);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString("AUTHOR:", 16, 145);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
  canvas.drawString(FW_AUTHOR, 16, 155);

  canvas.drawFastHLine(14, 176, 212, COLOR_HEX_BORDER);

  // Author and support email addresses
  canvas.setTextDatum(top_left);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString("EMAIL:", 16, 183);
  canvas.setTextColor(COLOR_ACCENT, COLOR_TOPBAR);
  canvas.drawString(FW_AUTHOR_EMAIL, 16, 196);
  canvas.setTextColor(COLOR_WARN, COLOR_TOPBAR);
  canvas.drawString(FW_SUPPORT_EMAIL, 16, 211);
}

void handleAboutFirmwareScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
}

#endif // APP_ABOUT_FIRMWARE_H
