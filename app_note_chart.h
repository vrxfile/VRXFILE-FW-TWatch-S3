#ifndef APP_NOTE_CHART_H
#define APP_NOTE_CHART_H

// ============================================================================
// NOTE CHART MODULE (EQUAL TEMPERAMENT A4=440HZ, TONE PREVIEW & UI)
// ============================================================================

const char* NOTE_CHART_NAMES[12] = {
  "C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"
};
const char* NOTE_CHART_SOLFEGE[12] = {
  "Do", "Do#", "Re", "Re#", "Mi", "Fa", "Fa#", "Sol", "Sol#", "La", "La#", "Si"
};
const bool NOTE_CHART_IS_SHARP[12] = {
  false, true, false, true, false, false, true, false, true, false, true, false
};

uint8_t noteChartOctave       = 4;     // 0..8 (default Octave 4)
uint8_t noteChartSelected     = 9;     // 0..11 (default A4 = 440.00 Hz)
bool noteChartSoundOn         = true;  // Optional tone preview via MAX98357A (DLDO1 gated)
uint32_t noteChartToneEndMs   = 0;     // Auto-stop timestamp for preview tone

double calcNoteChartFreqHz(uint8_t octave, uint8_t semitone) {
  int16_t midi = (int16_t)(octave + 1) * 12 + (int16_t)(semitone % 12);
  return 440.0 * pow(2.0, ((double)midi - 69.0) / 12.0);
}

void playNoteChartTone(uint8_t octave, uint8_t semitone) {
  if (!noteChartSoundOn) return;
  double f = calcNoteChartFreqHz(octave, semitone);
  if (f < 80.0) f = 80.0;
  if (f > 5000.0) f = 5000.0;
  startCwToneAudio((float)f, 0.35f);
  cwToneGateOn = true;
  noteChartToneEndMs = millis() + 320UL;
}

void stopNoteChartTone() {
  if (noteChartToneEndMs != 0) {
    noteChartToneEndMs = 0;
    stopCwToneAudio();
  }
}

void drawNoteChartScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right SND toggle badge (gates MAX98357A preview tone)
  uint16_t sndCol = noteChartSoundOn ? COLOR_GREEN : COLOR_SUBTEXT;
  canvas.fillRoundRect(200, 2, 36, 24, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(200, 2, 36, 24, 6, sndCol);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(sndCol, COLOR_HEX_FILL);
  canvas.drawString(noteChartSoundOn ? "SND" : "MUTE", 218, 14);

  // Selected note summary card (y = 31..69)
  int16_t selMidi = (int16_t)(noteChartOctave + 1) * 12 + (int16_t)noteChartSelected;
  double selFreq  = calcNoteChartFreqHz(noteChartOctave, noteChartSelected);
  double periodMs = (selFreq > 0.0) ? (1000.0 / selFreq) : 0.0;

  canvas.fillRoundRect(6, 31, 228, 38, 6, COLOR_TOPBAR);
  canvas.drawRoundRect(6, 31, 228, 38, 6, COLOR_ACCENT);

  char noteTitle[12];
  snprintf(noteTitle, sizeof(noteTitle), "%s%u", NOTE_CHART_NAMES[noteChartSelected], (unsigned)noteChartOctave);
  canvas.setTextDatum(middle_left);
  canvas.setFont(&fonts::Font4);
  canvas.setTextColor(NOTE_CHART_IS_SHARP[noteChartSelected] ? COLOR_WARN : COLOR_ACCENT, COLOR_TOPBAR);
  canvas.drawString(noteTitle, 14, 50);

  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString(NOTE_CHART_SOLFEGE[noteChartSelected], 72, 50);

  char freqBuf[20];
  if (selFreq >= 1000.0) {
    snprintf(freqBuf, sizeof(freqBuf), "%.1f Hz", selFreq);
  } else {
    snprintf(freqBuf, sizeof(freqBuf), "%.2f Hz", selFreq);
  }
  canvas.setTextDatum(top_right);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_GREEN, COLOR_TOPBAR);
  canvas.drawString(freqBuf, 226, 34);

  char metaBuf[28];
  snprintf(metaBuf, sizeof(metaBuf), "MIDI %d  T:%.2fms", (int)selMidi, periodMs);
  canvas.setTextDatum(bottom_right);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString(metaBuf, 226, 65);

  // Octave selector bar (y = 73..95)
  canvas.fillRoundRect(6, 73, 40, 22, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(6, 73, 40, 22, 5, (noteChartOctave > 0) ? COLOR_ACCENT : COLOR_HEX_BORDER);
  canvas.fillRoundRect(50, 73, 140, 22, 5, COLOR_TOPBAR);
  canvas.drawRoundRect(50, 73, 140, 22, 5, COLOR_HEX_BORDER);
  canvas.fillRoundRect(194, 73, 40, 22, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(194, 73, 40, 22, 5, (noteChartOctave < 8) ? COLOR_ACCENT : COLOR_HEX_BORDER);

  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor((noteChartOctave > 0) ? COLOR_ACCENT : COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString("<", 26, 84);
  canvas.setTextColor((noteChartOctave < 8) ? COLOR_ACCENT : COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString(">", 214, 84);

  char octBuf[28];
  snprintf(octBuf, sizeof(octBuf), "OCTAVE %u (C%u..B%u)",
           (unsigned)noteChartOctave, (unsigned)noteChartOctave, (unsigned)noteChartOctave);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
  canvas.drawString(octBuf, 120, 84);

  // 2x6 chromatic note table grid (y = 99..236)
  for (uint8_t idx = 0; idx < 12; idx++) {
    uint8_t col = idx / 6;
    uint8_t row = idx % 6;
    int16_t cx  = (col == 0) ? 6 : 123;
    int16_t cy  = (int16_t)(99 + row * 23);
    bool isSel  = (idx == noteChartSelected);
    bool sharp  = NOTE_CHART_IS_SHARP[idx];

    uint16_t fillCol = isSel ? COLOR_HEX_ACTIVE : (sharp ? 0x0884 : COLOR_TOPBAR);
    uint16_t bordCol = isSel ? COLOR_ACCENT : (sharp ? 0x39E7 : COLOR_HEX_BORDER);
    canvas.fillRoundRect(cx, cy, 111, 21, 4, fillCol);
    canvas.drawRoundRect(cx, cy, 111, 21, 4, bordCol);

    if (sharp) {
      canvas.fillCircle(cx + 6, cy + 10, 2, COLOR_WARN);
    }

    char nName[8];
    snprintf(nName, sizeof(nName), "%s%u", NOTE_CHART_NAMES[idx], (unsigned)noteChartOctave);
    canvas.setTextDatum(middle_left);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(isSel ? COLOR_TEXT : (sharp ? COLOR_WARN : COLOR_ACCENT), fillCol);
    canvas.drawString(nName, cx + (sharp ? 11 : 6), cy + 10);

    double f = calcNoteChartFreqHz(noteChartOctave, idx);
    char fTxt[14];
    if (f >= 1000.0) {
      snprintf(fTxt, sizeof(fTxt), "%.1fHz", f);
    } else {
      snprintf(fTxt, sizeof(fTxt), "%.2fHz", f);
    }
    canvas.setTextDatum(middle_right);
    canvas.setTextColor(isSel ? COLOR_GREEN : COLOR_TEXT, fillCol);
    canvas.drawString(fTxt, cx + 106, cy + 10);
  }
}

void handleNoteChartScreenTap(int16_t x, int16_t y) {
  // Top-left X -> stop preview tone and return to main menu
  if (x <= 44 && y <= 34) {
    stopNoteChartTone();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // Top-right SND / MUTE toggle
  if (x >= 196 && y <= 34) {
    noteChartSoundOn = !noteChartSoundOn;
    if (!noteChartSoundOn) {
      stopNoteChartTone();
    }
    renderCurrentScreen();
    return;
  }
  // Octave selector (< / >)
  if (y >= 72 && y <= 96) {
    if (x <= 50 && noteChartOctave > 0) {
      noteChartOctave--;
      playNoteChartTone(noteChartOctave, noteChartSelected);
      renderCurrentScreen();
    } else if (x >= 190 && noteChartOctave < 8) {
      noteChartOctave++;
      playNoteChartTone(noteChartOctave, noteChartSelected);
      renderCurrentScreen();
    }
    return;
  }
  // 2x6 chromatic note table grid (y = 99..236)
  if (y >= 99 && y <= 236 && x >= 6 && x <= 234) {
    uint8_t row = (uint8_t)((y - 99) / 23);
    if (row > 5) row = 5;
    uint8_t col = (x < 120) ? 0 : 1;
    noteChartSelected = (uint8_t)(col * 6 + row);
    playNoteChartTone(noteChartOctave, noteChartSelected);
    renderCurrentScreen();
    return;
  }
}

#endif // APP_NOTE_CHART_H
