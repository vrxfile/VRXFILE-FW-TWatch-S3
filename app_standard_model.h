#ifndef APP_STANDARD_MODEL_H
#define APP_STANDARD_MODEL_H

// ============================================================================
// STANDARD MODEL OF ELEMENTARY PARTICLES MODULE (SCREEN_STANDARD_MODEL)
// Interactive 17-particle Standard Model reference modeled after Periodic
// table: Page 1/2 shows the classic 5x4 layout (Quarks, Leptons, Gauge
// Bosons, Higgs Boson), tapping any particle opens its properties dialog
// with an OK button, and Page 2/2 explains fundamental interactions & legend.
// ============================================================================

struct StdModelParticle {
  uint8_t idx;         // 1..17
  uint8_t col;         // 0..4 (Gen I, II, III, Gauge, Scalar)
  uint8_t row;         // 0..3 (Up-Q, Down-Q, Ch-L, Nu-L / Bosons)
  uint8_t cat;         // 0=Quark, 1=Lepton, 2=Gauge Boson, 3=Scalar Boson
  const char* sym;     // Short symbol (u, c, t, d, s, b, e, mu, tau, ve, vmu, vtau, g, gam, Z, W, H)
  const char* name;    // Full English name
  const char* mass;    // Rest mass string
  const char* charge;  // Electric charge string
  const char* spin;    // Spin quantum number
  const char* forces;  // Mediated / coupled interactions
  const char* year;    // Discovery year / experiment
};

static const uint8_t STD_MODEL_COUNT = 17;

static const StdModelParticle STD_MODEL_DATA[STD_MODEL_COUNT] = {
  // Quarks (cat = 0, cols 0..2, rows 0..1)
  { 1, 0, 0, 0, "u",    "Up quark",          "~2.2 MeV/c2",   "+2/3 e", "1/2", "Strong, EM, Weak",  "1968 (SLAC)"},
  { 2, 1, 0, 0, "c",    "Charm quark",       "~1.28 GeV/c2",  "+2/3 e", "1/2", "Strong, EM, Weak",  "1974 (SLAC/BNL)"},
  { 3, 2, 0, 0, "t",    "Top quark",         "172.7 GeV/c2",  "+2/3 e", "1/2", "Strong, EM, Weak",  "1995 (Fermilab)"},
  { 4, 0, 1, 0, "d",    "Down quark",        "~4.7 MeV/c2",   "-1/3 e", "1/2", "Strong, EM, Weak",  "1968 (SLAC)"},
  { 5, 1, 1, 0, "s",    "Strange quark",     "~96 MeV/c2",    "-1/3 e", "1/2", "Strong, EM, Weak",  "1964 / 1968"},
  { 6, 2, 1, 0, "b",    "Bottom quark",      "~4.18 GeV/c2",  "-1/3 e", "1/2", "Strong, EM, Weak",  "1977 (Fermilab)"},
  // Leptons (cat = 1, cols 0..2, rows 2..3)
  { 7, 0, 2, 1, "e",    "Electron",          "0.511 MeV/c2",  "-1 e",   "1/2", "EM, Weak",          "1897 (Thomson)"},
  { 8, 1, 2, 1, "mu",   "Muon",              "105.7 MeV/c2",  "-1 e",   "1/2", "EM, Weak",          "1936 (Anderson)"},
  { 9, 2, 2, 1, "tau",  "Tau",               "1.777 GeV/c2",  "-1 e",   "1/2", "EM, Weak",          "1975 (SLAC)"},
  {10, 0, 3, 1, "ve",   "Electron neutrino", "<0.8 eV/c2",    "0",      "1/2", "Weak",              "1956 (Cowan-Reines)"},
  {11, 1, 3, 1, "vmu",  "Muon neutrino",     "<0.19 MeV/c2",  "0",      "1/2", "Weak",              "1962 (BNL)"},
  {12, 2, 3, 1, "vtau", "Tau neutrino",      "<18.2 MeV/c2",  "0",      "1/2", "Weak",              "2000 (Fermilab)"},
  // Gauge Bosons (cat = 2, col 3, rows 0..3)
  {13, 3, 0, 2, "g",    "Gluon",             "0",             "0",      "1",   "Strong force",      "1979 (DESY)"},
  {14, 3, 1, 2, "gam",  "Photon",            "0",             "0",      "1",   "Electromagnetism",  "1905 (Einstein)"},
  {15, 3, 2, 2, "Z",    "Z boson",           "91.19 GeV/c2",  "0",      "1",   "Weak (neutral)",    "1983 (CERN)"},
  {16, 3, 3, 2, "W",    "W boson",           "80.38 GeV/c2",  "+/-1 e", "1",   "Weak (charged)",    "1983 (CERN)"},
  // Scalar Boson (cat = 3, col 4, row 0)
  {17, 4, 0, 3, "H",    "Higgs boson",       "125.1 GeV/c2",  "0",      "0",   "Mass generation",   "2012 (CERN LHC)"}
};

static const char* const STD_MODEL_CAT_NAMES[4] = {
  "Quark (Fermion)",
  "Lepton (Fermion)",
  "Gauge Boson",
  "Scalar Boson"
};

enum StdModelView : uint8_t {
  STD_MODEL_VIEW_TABLE = 0,
  STD_MODEL_VIEW_DIALOG = 1
};

static const uint8_t STD_MODEL_PAGE_COUNT = 2;
StdModelView stdModelView = STD_MODEL_VIEW_TABLE;
uint8_t stdModelPage = 0;         // 0 = 5x4 Particle Table, 1 = Forces & Legend
int8_t stdModelSelectedIdx = -1;  // 0..16 index into STD_MODEL_DATA

static uint16_t getStdModelCategoryColor(uint8_t cat) {
  switch (cat) {
    case 0: return 0xC9FF;      // Quark: violet-purple
    case 1: return COLOR_GREEN; // Lepton: green
    case 2: return COLOR_RED;   // Gauge boson: red
    case 3: return COLOR_WARN;  // Scalar (Higgs) boson: gold/amber
    default: return COLOR_ACCENT;
  }
}

static int8_t findStdModelParticleAt(uint8_t col, uint8_t row) {
  for (uint8_t i = 0; i < STD_MODEL_COUNT; i++) {
    if (STD_MODEL_DATA[i].col == col && STD_MODEL_DATA[i].row == row) {
      return (int8_t)i;
    }
  }
  return -1;
}

static void drawStdModelPageButton() {
  canvas.fillRoundRect(184, 2, 52, 24, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(184, 2, 52, 24, 6, COLOR_ACCENT);
  char pBuf[8];
  snprintf(pBuf, sizeof(pBuf), "%u/%u", (unsigned)(stdModelPage + 1), (unsigned)STD_MODEL_PAGE_COUNT);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString(pBuf, 210, 14);
}

void drawStandardModelScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();
  if (stdModelView == STD_MODEL_VIEW_TABLE) {
    drawStdModelPageButton();
  }

  // Particle properties dialog (modeled after Periodic table dialog)
  if (stdModelView == STD_MODEL_VIEW_DIALOG &&
      stdModelSelectedIdx >= 0 && stdModelSelectedIdx < (int8_t)STD_MODEL_COUNT) {
    const StdModelParticle& p = STD_MODEL_DATA[stdModelSelectedIdx];
    uint16_t catCol = getStdModelCategoryColor(p.cat);

    canvas.fillRoundRect(8, 32, 224, 152, 8, COLOR_TOPBAR);
    canvas.drawRoundRect(8, 32, 224, 152, 8, catCol);

    // Particle symbol badge
    canvas.fillRoundRect(15, 38, 46, 38, 6, COLOR_HEX_FILL);
    canvas.drawRoundRect(15, 38, 46, 38, 6, catCol);
    canvas.setTextDatum(top_left);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(catCol, COLOR_HEX_FILL);
    char numBuf[8];
    snprintf(numBuf, sizeof(numBuf), "#%u", (unsigned)p.idx);
    canvas.drawString(numBuf, 18, 41);

    canvas.setTextDatum(middle_center);
    if (strlen(p.sym) <= 2) {
      canvas.setFont(&fonts::Font4);
    } else {
      canvas.setFont(&fonts::Font2);
    }
    canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
    canvas.drawString(p.sym, 38, 60);

    // Particle name & category
    canvas.setTextDatum(top_left);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
    canvas.drawString(p.name, 67, 40);

    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(catCol, COLOR_TOPBAR);
    canvas.drawString(STD_MODEL_CAT_NAMES[p.cat < 4 ? p.cat : 0], 67, 60);

    canvas.drawFastHLine(14, 82, 212, COLOR_HEX_BORDER);

    // 5 property rows
    const char* labels[5] = { "Mass:", "Charge:", "Spin:", "Forces:", "Found:" };
    const char* vals[5]   = { p.mass, p.charge, p.spin, p.forces, p.year };
    for (uint8_t r = 0; r < 5; r++) {
      int16_t ry = 88 + (int16_t)r * 18;
      canvas.setTextDatum(top_left);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
      canvas.drawString(labels[r], 16, ry);
      canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
      canvas.drawString(vals[r], 68, ry);
    }

    // Green OK button
    canvas.fillRoundRect(60, 192, 120, 40, 8, COLOR_HEX_ACTIVE);
    canvas.drawRoundRect(60, 192, 120, 40, 8, COLOR_GREEN);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_GREEN, COLOR_HEX_ACTIVE);
    canvas.drawString("OK", 120, 212);
    return;
  }

  // Page 2/2: Fundamental Interactions & Classification Legend
  if (stdModelPage == 1) {
    canvas.setTextDatum(top_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
    canvas.drawString("Forces & Particle Legend", 120, 31);

    // Four fundamental / SM interaction cards
    struct ForceCard {
      const char* title;
      const char* boson;
      const char* desc;
      uint16_t col;
    };
    static const ForceCard CARDS[4] = {
      { "Strong Force",  "g (Gluon)",       "Binds quarks into p/n", 0xC9FF },
      { "Electromag.",   "gam (Photon)",    "Acts on charged matter", COLOR_ACCENT },
      { "Weak Force",    "W+/-, Z bosons",  "Beta decay, flavor chg", COLOR_RED },
      { "Higgs Field",   "H (Higgs boson)", "Gives mass to W,Z,q,l", COLOR_WARN }
    };

    for (uint8_t i = 0; i < 4; i++) {
      int16_t cy = 44 + (int16_t)i * 38;
      canvas.fillRoundRect(8, cy, 224, 34, 6, COLOR_TOPBAR);
      canvas.drawRoundRect(8, cy, 224, 34, 6, CARDS[i].col);

      canvas.setTextDatum(top_left);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(CARDS[i].col, COLOR_TOPBAR);
      canvas.drawString(CARDS[i].title, 14, cy + 5);

      canvas.setTextDatum(top_right);
      canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
      canvas.drawString(CARDS[i].boson, 226, cy + 5);

      canvas.setTextDatum(top_left);
      canvas.setTextColor(COLOR_SUBTEXT, COLOR_TOPBAR);
      canvas.drawString(CARDS[i].desc, 14, cy + 19);
    }

    // Fermions vs Bosons summary card
    canvas.fillRoundRect(8, 198, 224, 36, 6, COLOR_HEX_FILL);
    canvas.drawRoundRect(8, 198, 224, 36, 6, COLOR_HEX_BORDER);
    canvas.setTextDatum(top_left);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_GREEN, COLOR_HEX_FILL);
    canvas.drawString("Fermions (s=1/2): 6 Quarks + 6 Leptons", 14, 204);
    canvas.setTextColor(COLOR_WARN, COLOR_HEX_FILL);
    canvas.drawString("Bosons (s=1,0): 4 Gauge + 1 Higgs", 14, 219);
    return;
  }

  // Page 1/2: Classic 5x4 Standard Model Grid (17 Elementary Particles)
  canvas.setTextDatum(top_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
  canvas.drawString("Standard Model (17)", 120, 31);

  // Column headers: Generations I, II, III | Gauge | Higgs
  static const char* const COL_HDR[5] = { "I", "II", "III", "G", "H" };
  static const uint16_t COL_CLR[5]    = { COLOR_SUBTEXT, COLOR_SUBTEXT, COLOR_SUBTEXT, COLOR_RED, COLOR_WARN };
  for (uint8_t c = 0; c < 5; c++) {
    int16_t cx = 16 + (int16_t)c * 44 + 20;
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COL_CLR[c], COLOR_BG);
    canvas.drawString(COL_HDR[c], cx, 45);
  }

  // Left row group markers (Q for Quarks rows 0..1, L for Leptons rows 2..3)
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(0xC9FF, COLOR_BG);
  canvas.drawString("Q", 7, 92);
  canvas.setTextColor(COLOR_GREEN, COLOR_BG);
  canvas.drawString("L", 7, 176);

  // Draw 17 particle cells in 5x4 layout
  for (uint8_t i = 0; i < STD_MODEL_COUNT; i++) {
    const StdModelParticle& p = STD_MODEL_DATA[i];
    int16_t rx = 16 + (int16_t)p.col * 44;
    int16_t ry = 52 + (int16_t)p.row * 42;
    int16_t rw = 41;
    int16_t rh = 38;
    uint16_t catCol = getStdModelCategoryColor(p.cat);

    canvas.fillRoundRect(rx, ry, rw, rh, 5, COLOR_HEX_FILL);
    canvas.drawRoundRect(rx, ry, rw, rh, 5, catCol);

    // Compact charge tag top-left
    const char* qShort = "0";
    if (p.cat == 0) qShort = (p.row == 0) ? "+2/3" : "-1/3";
    else if (p.cat == 1 && p.row == 2) qShort = "-1";
    else if (p.idx == 16) qShort = "+/-1";

    canvas.setTextDatum(top_left);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(catCol, COLOR_HEX_FILL);
    canvas.drawString(qShort, rx + 3, ry + 3);

    // Particle symbol centered
    canvas.setTextDatum(middle_center);
    if (strlen(p.sym) <= 3) {
      canvas.setFont(&fonts::Font2);
    } else {
      canvas.setFont(&fonts::Font0);
    }
    canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
    canvas.drawString(p.sym, rx + rw / 2, ry + 24);
  }

  // Bottom 4-color legend strip
  canvas.setTextDatum(bottom_left);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(0xC9FF, COLOR_BG);
  canvas.drawString("Q:Quark", 8, 236);
  canvas.setTextColor(COLOR_GREEN, COLOR_BG);
  canvas.drawString("L:Lepton", 62, 236);
  canvas.setTextColor(COLOR_RED, COLOR_BG);
  canvas.drawString("G:Gauge", 122, 236);
  canvas.setTextColor(COLOR_WARN, COLOR_BG);
  canvas.drawString("H:Scalar", 178, 236);
}

void handleStandardModelScreenTap(int16_t x, int16_t y) {
  // Dialog mode: OK button or top-left X closes dialog back to table
  if (stdModelView == STD_MODEL_VIEW_DIALOG) {
    if ((x >= 56 && x <= 184 && y >= 188 && y <= 236) || (x <= 44 && y <= 34)) {
      stdModelView = STD_MODEL_VIEW_TABLE;
      renderCurrentScreen();
    }
    return;
  }

  // Top-left X -> back to Main Menu Page 6
  if (x <= 44 && y <= 34) {
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }

  // Top-right page button (1/2 <-> 2/2)
  if (x >= 180 && y <= 34) {
    stdModelPage = (uint8_t)((stdModelPage + 1) % STD_MODEL_PAGE_COUNT);
    renderCurrentScreen();
    return;
  }

  // Page 1/2 particle grid hit-testing (5 cols x 4 rows)
  if (stdModelPage == 0 && x >= 16 && x < 236 && y >= 52 && y < 220) {
    uint8_t col = (uint8_t)((x - 16) / 44);
    uint8_t row = (uint8_t)((y - 52) / 42);
    if (col < 5 && row < 4) {
      int8_t idx = findStdModelParticleAt(col, row);
      if (idx >= 0) {
        stdModelSelectedIdx = idx;
        stdModelView = STD_MODEL_VIEW_DIALOG;
        renderCurrentScreen();
      }
    }
  }
}

#endif // APP_STANDARD_MODEL_H
