#ifndef APP_PCB_TRACE_H
#define APP_PCB_TRACE_H

// ============================================================================
// PCB TRACE WIDTH MODULE (IPC-2221 EXTERNAL / INTERNAL CALCULATOR & UI)
// ============================================================================

const int16_t PCB_CUR_MIN_TENTHS = 1;    // 0.1 A
const int16_t PCB_CUR_MAX_TENTHS = 300;  // 30.0 A
const int16_t PCB_CUR_STEPS[4]   = {1, 5, 10, 50};
const char*   PCB_CUR_STEP_LBL[4] = {"0.1A", "0.5A", "1.0A", "5.0A"};
const uint8_t PCB_DT_STEPS[3]    = {1, 5, 10};
const float   PCB_COPPER_OZ[6]   = {0.5f, 1.0f, 1.5f, 2.0f, 3.0f, 4.0f};
const float   PCB_COPPER_UM[6]   = {17.5f, 35.0f, 52.5f, 70.0f, 105.0f, 140.0f};

int16_t pcbCurrentTenthsA = 10;    // 1.0 A
uint8_t pcbCurrentStepIdx = 1;     // 0.5 A
uint8_t pcbTempRiseC      = 10;    // 10 C
uint8_t pcbTempStepIdx    = 1;     // 5 C
uint8_t pcbCopperIdx      = 1;     // 1.0 oz (35 um)
bool    pcbInternalLayer  = false; // false = External (k=0.048), true = Internal (k=0.024)

void drawPcbTraceScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right EXT / INT layer toggle button
  uint16_t layerCol = pcbInternalLayer ? COLOR_WARN : COLOR_ACCENT;
  canvas.fillRoundRect(200, 2, 36, 24, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(200, 2, 36, 24, 6, layerCol);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(layerCol, COLOR_HEX_FILL);
  canvas.drawString(pcbInternalLayer ? "INT" : "EXT", 218, 14);

  // IPC-2221 trace width computation
  double curA     = (double)pcbCurrentTenthsA / 10.0;
  double dT       = (double)pcbTempRiseC;
  double oz       = (double)PCB_COPPER_OZ[pcbCopperIdx];
  double um       = (double)PCB_COPPER_UM[pcbCopperIdx];
  double k        = pcbInternalLayer ? 0.024 : 0.048;
  double areaMil2 = pow(curA / (k * pow(dT, 0.44)), 1.0 / 0.725);
  double widthMil = areaMil2 / (1.378 * oz);
  double widthMm  = widthMil * 0.0254;

  // Copper resistance & voltage drop over 10 cm trace at (25 + dT) C
  double areaM2   = (widthMm * 1e-3) * (um * 1e-6);
  double rhoTemp  = 1.724e-8 * (1.0 + 0.00393 * ((25.0 + dT) - 20.0));
  double r10cm    = (areaM2 > 0.0) ? ((rhoTemp * 0.1) / areaM2) : 0.0;
  double vDrop    = r10cm * curA;

  // Top result card (y = 31..107, height 76)
  canvas.fillRoundRect(6, 31, 228, 76, 6, COLOR_TOPBAR);
  canvas.drawRoundRect(6, 31, 228, 76, 6, COLOR_GREEN);

  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(top_left);
  canvas.setTextColor(layerCol, COLOR_TOPBAR);
  canvas.drawString(pcbInternalLayer ? "IPC-2221 Internal" : "IPC-2221 External", 14, 36);

  char areaBuf[20];
  snprintf(areaBuf, sizeof(areaBuf), "A:%.1f mil2", areaMil2);
  canvas.setTextDatum(top_right);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
  canvas.drawString(areaBuf, 226, 36);

  // Scaled visual copper cross-section bar on left
  int16_t barW = (int16_t)(widthMm * 14.0);
  if (barW < 6)  barW = 6;
  if (barW > 74) barW = 74;
  int16_t barH = (int16_t)(3 + pcbCopperIdx * 2);
  if (barH > 13) barH = 13;
  canvas.fillRect(14, 72, 76, 8, 0x1324); // FR-4 green substrate
  canvas.fillRect(14 + (76 - barW) / 2, 72 - barH, barW, barH, COLOR_WARN); // Copper trace

  // Primary mm & mil width readout on right
  char mmBuf[20];
  char milBuf[20];
  if (widthMm >= 10.0) {
    snprintf(mmBuf, sizeof(mmBuf), "%.1f mm", widthMm);
  } else {
    snprintf(mmBuf, sizeof(mmBuf), "%.2f mm", widthMm);
  }
  snprintf(milBuf, sizeof(milBuf), "%.1f mil", widthMil);

  canvas.setFont(&fonts::Font4);
  canvas.setTextDatum(middle_right);
  canvas.setTextColor(COLOR_GREEN, COLOR_TOPBAR);
  canvas.drawString(mmBuf, 226, 60);

  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(middle_right);
  canvas.setTextColor(COLOR_ACCENT, COLOR_TOPBAR);
  canvas.drawString(milBuf, 226, 81);

  char resBuf[26];
  char vdBuf[22];
  snprintf(resBuf, sizeof(resBuf), "R10cm:%.3f Ohm", r10cm);
  snprintf(vdBuf, sizeof(vdBuf), "dV:%.2fV", vDrop);
  canvas.setTextDatum(bottom_left);
  canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
  canvas.drawString(resBuf, 14, 102);
  canvas.setTextDatum(bottom_right);
  canvas.setTextColor(COLOR_WARN, COLOR_TOPBAR);
  canvas.drawString(vdBuf, 226, 102);

  // 3 SpinBoxes: Current I (y=112), Temp rise dT (y=154), Copper thickness (y=196)
  char iTop[26], iVal[16];
  snprintf(iTop, sizeof(iTop), "Current I  +/-%s", PCB_CUR_STEP_LBL[pcbCurrentStepIdx]);
  snprintf(iVal, sizeof(iVal), "%.1f A", curA);
  drawVdivSpinBox(112, iTop, iVal, COLOR_WARN, COLOR_WARN);

  char dtTop[26], dtVal[16];
  snprintf(dtTop, sizeof(dtTop), "Temp rise  +/-%uC", (unsigned)PCB_DT_STEPS[pcbTempStepIdx]);
  snprintf(dtVal, sizeof(dtVal), "+%u C", (unsigned)pcbTempRiseC);
  drawVdivSpinBox(154, dtTop, dtVal, COLOR_ACCENT, COLOR_ACCENT);

  char cuTop[28], cuVal[20];
  snprintf(cuTop, sizeof(cuTop), "Copper [%s]", pcbInternalLayer ? "INT" : "EXT");
  snprintf(cuVal, sizeof(cuVal), "%.1foz (%.0fum)", PCB_COPPER_OZ[pcbCopperIdx], PCB_COPPER_UM[pcbCopperIdx]);
  drawVdivSpinBox(196, cuTop, cuVal, COLOR_GREEN, COLOR_GREEN);
}

void handlePcbTraceScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // Top-right EXT / INT copper layer toggle
  if (x >= 196 && y <= 34) {
    pcbInternalLayer = !pcbInternalLayer;
    renderCurrentScreen();
    return;
  }
  // 1. Current I SpinBox (y = 110..151)
  if (y >= 110 && y <= 151) {
    int16_t step = PCB_CUR_STEPS[pcbCurrentStepIdx];
    if (x <= 50) {
      pcbCurrentTenthsA -= step;
      if (pcbCurrentTenthsA < PCB_CUR_MIN_TENTHS) pcbCurrentTenthsA = PCB_CUR_MIN_TENTHS;
      renderCurrentScreen();
    } else if (x >= 190) {
      pcbCurrentTenthsA += step;
      if (pcbCurrentTenthsA > PCB_CUR_MAX_TENTHS) pcbCurrentTenthsA = PCB_CUR_MAX_TENTHS;
      renderCurrentScreen();
    } else {
      pcbCurrentStepIdx = (uint8_t)((pcbCurrentStepIdx + 1) % 4);
      renderCurrentScreen();
    }
    return;
  }
  // 2. Temp rise dT SpinBox (y = 152..193)
  if (y >= 152 && y <= 193) {
    int16_t step = (int16_t)PCB_DT_STEPS[pcbTempStepIdx];
    if (x <= 50) {
      int16_t nv = (int16_t)pcbTempRiseC - step;
      pcbTempRiseC = (nv < 5) ? 5 : (uint8_t)nv;
      renderCurrentScreen();
    } else if (x >= 190) {
      int16_t nv = (int16_t)pcbTempRiseC + step;
      pcbTempRiseC = (nv > 100) ? 100 : (uint8_t)nv;
      renderCurrentScreen();
    } else {
      pcbTempStepIdx = (uint8_t)((pcbTempStepIdx + 1) % 3);
      renderCurrentScreen();
    }
    return;
  }
  // 3. Copper thickness oz SpinBox (y = 194..238)
  if (y >= 194 && y <= 238) {
    if (x <= 50) {
      if (pcbCopperIdx > 0) pcbCopperIdx--;
      renderCurrentScreen();
    } else if (x >= 190) {
      if (pcbCopperIdx < 5) pcbCopperIdx++;
      renderCurrentScreen();
    } else {
      pcbInternalLayer = !pcbInternalLayer;
      renderCurrentScreen();
    }
    return;
  }
}

#endif // APP_PCB_TRACE_H
