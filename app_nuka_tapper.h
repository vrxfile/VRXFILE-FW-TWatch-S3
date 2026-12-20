#pragma once
// ============================================================================
// NUKA TAPPER APP MODULE (FALLOUT 4/76 PIP-BOY HOLOTAPE EDITION)
// Classic 4-lane Nuka-Cola bartender arcade game with patrons, mugs, and tips
// Extracted into app_nuka_tapper.h (100% pure ASCII)
// ============================================================================

#define NUK_FIELD_X          6
#define NUK_FIELD_Y          48
#define NUK_FIELD_W          228
#define NUK_FIELD_H          138

#define NUK_LANE_COUNT       4
#define NUK_DOOR_X           16.0f
#define NUK_BAR_END_X        190.0f
#define NUK_BARTENDER_X      204

#define NUK_MAX_PATRONS      10
#define NUK_MAX_BOTTLES      8
#define NUK_MAX_MUGS         6
#define NUK_MAX_TIPS         4
#define NUK_TICK_MS          45

// Authentic Fallout Pip-Boy phosphor-green + Nuka-Cola amber palette (RGB565)
#define NUK_COL_BG           0x0101
#define NUK_COL_PANEL        0x0182
#define NUK_COL_GRID         0x0263
#define NUK_COL_DIM          0x0384
#define NUK_COL_MID          0x1E27
#define NUK_COL_BRIGHT       0x4FE8
#define NUK_COL_AMBER        0xFD20
#define NUK_COL_DANGER       0xFB2C
#define NUK_COL_WHITE        0xFFFF

struct NukPatron {
  bool active;
  uint8_t lane;      // 0..3
  uint8_t type;      // 0=Vault Dweller, 1=Ghoul (fast/mugs), 2=Super Mutant (2 HP/tips)
  float x;
  uint8_t hp;
  uint8_t pushTicks; // knocked back briefly when drinking
};

struct NukBottle {
  bool active;
  uint8_t lane;
  float x;           // slides right -> left
};

struct NukMug {
  bool active;
  uint8_t lane;
  float x;           // empty bottle/mug slides left -> right
};

struct NukTip {
  bool active;
  uint8_t lane;
  float x;
  uint8_t ttl;
};

static NukPatron nukPatrons[NUK_MAX_PATRONS];
static NukBottle nukBottles[NUK_MAX_BOTTLES];
static NukMug nukMugs[NUK_MAX_MUGS];
static NukTip nukTips[NUK_MAX_TIPS];

static uint8_t nukPlayerLane = 0;
static uint8_t nukLives = 3;
static uint8_t nukWave = 1;
static uint32_t nukScore = 0;
static uint32_t nukBestScore = 0;
static uint16_t nukServedTotal = 0;
static uint8_t nukWaveRemaining = 6;
static uint8_t nukSpawnCd = 18;
static uint8_t nukPourCd = 0;
static uint8_t nukHitFlash = 0;
static uint32_t nukTickCount = 0;

bool nukPaused = false;
bool nukGameOver = false;
unsigned long nukLastTickMs = 0;

static int16_t nukLaneY(uint8_t lane) {
  static const int16_t LANE_Y[NUK_LANE_COUNT] = { 66, 99, 132, 165 };
  if (lane >= NUK_LANE_COUNT) return LANE_Y[NUK_LANE_COUNT - 1];
  return LANE_Y[lane];
}

static void nukClearEntities() {
  for (uint8_t i = 0; i < NUK_MAX_PATRONS; i++) nukPatrons[i].active = false;
  for (uint8_t i = 0; i < NUK_MAX_BOTTLES; i++) nukBottles[i].active = false;
  for (uint8_t i = 0; i < NUK_MAX_MUGS; i++) nukMugs[i].active = false;
  for (uint8_t i = 0; i < NUK_MAX_TIPS; i++) nukTips[i].active = false;
}

static uint8_t nukCountActivePatrons() {
  uint8_t cnt = 0;
  for (uint8_t i = 0; i < NUK_MAX_PATRONS; i++) {
    if (nukPatrons[i].active) cnt++;
  }
  return cnt;
}

static void nukSpawnPatron(uint8_t lane, uint8_t type) {
  for (uint8_t i = 0; i < NUK_MAX_PATRONS; i++) {
    if (!nukPatrons[i].active) {
      nukPatrons[i].active = true;
      nukPatrons[i].lane = lane % NUK_LANE_COUNT;
      nukPatrons[i].type = type;
      nukPatrons[i].x = NUK_DOOR_X + 6.0f;
      nukPatrons[i].hp = (type == 2) ? 2 : 1;
      nukPatrons[i].pushTicks = 0;
      return;
    }
  }
}

static void nukLoadWave(uint8_t wave) {
  nukClearEntities();
  nukPlayerLane = 0;
  nukWaveRemaining = (uint8_t)(5 + wave * 2);
  if (nukWaveRemaining > 24) nukWaveRemaining = 24;
  nukSpawnCd = 16;
  nukPourCd = 0;

  // Spawn 2 initial patrons so the bar is lively immediately
  nukSpawnPatron(0, 0);
  if (nukWaveRemaining > 0) nukWaveRemaining--;
  nukSpawnPatron(2, (wave >= 2) ? 1 : 0);
  if (nukWaveRemaining > 0) nukWaveRemaining--;
}

void nukaTapperResetGame() {
  nukScore = 0;
  nukWave = 1;
  nukLives = 3;
  nukServedTotal = 0;
  nukHitFlash = 0;
  nukTickCount = 0;
  nukPaused = false;
  nukGameOver = false;
  nukLoadWave(1);
  nukLastTickMs = millis();
}

static bool nukPourBottle() {
  if (nukPourCd > 0) return false;
  for (uint8_t i = 0; i < NUK_MAX_BOTTLES; i++) {
    if (!nukBottles[i].active) {
      nukBottles[i].active = true;
      nukBottles[i].lane = nukPlayerLane;
      nukBottles[i].x = NUK_BAR_END_X - 4.0f;
      nukPourCd = 5;
      playGameSfx(SFX_NUK_POUR);
      return true;
    }
  }
  return false;
}

static void nukSpawnEmptyMug(uint8_t lane, float sx) {
  for (uint8_t i = 0; i < NUK_MAX_MUGS; i++) {
    if (!nukMugs[i].active) {
      nukMugs[i].active = true;
      nukMugs[i].lane = lane;
      nukMugs[i].x = sx;
      return;
    }
  }
}

static void nukSpawnTip(uint8_t lane, float sx) {
  for (uint8_t i = 0; i < NUK_MAX_TIPS; i++) {
    if (!nukTips[i].active) {
      nukTips[i].active = true;
      nukTips[i].lane = lane;
      nukTips[i].x = sx;
      nukTips[i].ttl = 110;
      return;
    }
  }
}

static void nukLoseLife() {
  if (nukGameOver) return;
  nukHitFlash = 8;
  if (nukLives > 0) nukLives--;
  if (nukLives == 0) {
    nukGameOver = true;
    if (nukScore > nukBestScore) nukBestScore = nukScore;
    playGameSfx(SFX_NUK_GAMEOVER);
  } else {
    // Push back all patrons & clear flying glassware for fair recovery
    for (uint8_t i = 0; i < NUK_MAX_PATRONS; i++) {
      if (nukPatrons[i].active) {
        nukPatrons[i].x = NUK_DOOR_X + 10.0f;
        nukPatrons[i].pushTicks = 0;
      }
    }
    for (uint8_t i = 0; i < NUK_MAX_BOTTLES; i++) nukBottles[i].active = false;
    for (uint8_t i = 0; i < NUK_MAX_MUGS; i++) nukMugs[i].active = false;
    playGameSfx(SFX_NUK_MISS);
  }
}

static void drawNukPatronSprite(const NukPatron& p) {
  int16_t px = (int16_t)p.x;
  int16_t py = nukLaneY(p.lane) - 8;
  if (p.type == 0) {
    // Vault Dweller
    canvas.fillCircle(px, py - 5, 3, NUK_COL_BRIGHT);
    canvas.fillRect(px - 3, py - 2, 7, 7, NUK_COL_MID);
    canvas.drawPixel(px + 1, py - 5, NUK_COL_BG);
  } else if (p.type == 1) {
    // Feral Ghoul (hunched amber figure)
    canvas.fillCircle(px + 1, py - 4, 3, NUK_COL_AMBER);
    canvas.fillRect(px - 3, py - 1, 7, 6, NUK_COL_DIM);
    canvas.drawPixel(px + 2, py - 4, NUK_COL_DANGER);
  } else {
    // Super Mutant (broad armored shoulder frame)
    uint16_t col = (p.hp > 1) ? NUK_COL_DANGER : NUK_COL_AMBER;
    canvas.fillRoundRect(px - 5, py - 7, 11, 5, 2, col);
    canvas.fillRect(px - 5, py - 2, 11, 7, NUK_COL_MID);
    canvas.fillRect(px - 2, py - 5, 5, 2, NUK_COL_WHITE);
  }
}

void drawNukaTapperScreen() {
  canvas.fillScreen(NUK_COL_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right RST button
  canvas.fillRoundRect(198, 3, 38, 22, 5, NUK_COL_PANEL);
  canvas.drawRoundRect(198, 3, 38, 22, 5, NUK_COL_MID);
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(middle_center);
  canvas.setTextColor(NUK_COL_BRIGHT, NUK_COL_PANEL);
  canvas.drawString("RST", 217, 14);

  // Pip-Boy HUD strip
  canvas.fillRoundRect(6, 30, 228, 15, 4, NUK_COL_PANEL);
  canvas.drawRoundRect(6, 30, 228, 15, 4, NUK_COL_MID);
  char hudBuf[48];
  snprintf(hudBuf, sizeof(hudBuf), "SCR:%lu  W:%u  LV:%u  L:%u",
           (unsigned long)nukScore, (unsigned)nukWave, (unsigned)nukLives,
           (unsigned)(nukPlayerLane + 1));
  canvas.setTextColor(NUK_COL_BRIGHT, NUK_COL_PANEL);
  canvas.drawString(hudBuf, 120, 38);

  // CRT playfield
  uint16_t borderCol = (nukHitFlash > 0) ? NUK_COL_DANGER : NUK_COL_MID;
  canvas.fillRect(NUK_FIELD_X, NUK_FIELD_Y, NUK_FIELD_W, NUK_FIELD_H, NUK_COL_BG);
  for (int16_t sy = NUK_FIELD_Y + 3; sy < NUK_FIELD_Y + NUK_FIELD_H; sy += 4) {
    canvas.drawFastHLine(NUK_FIELD_X + 1, sy, NUK_FIELD_W - 2, NUK_COL_GRID);
  }
  canvas.drawRect(NUK_FIELD_X, NUK_FIELD_Y, NUK_FIELD_W, NUK_FIELD_H, borderCol);

  // 4 Nuka-Cola bar counters + entrance doors + right tap dispensers
  for (uint8_t lane = 0; lane < NUK_LANE_COUNT; lane++) {
    int16_t ly = nukLaneY(lane);
    bool activeLane = (lane == nukPlayerLane);
    uint16_t barCol = activeLane ? NUK_COL_BRIGHT : NUK_COL_MID;
    // Left entrance door
    canvas.fillRect(8, ly - 15, 7, 16, NUK_COL_PANEL);
    canvas.drawRect(8, ly - 15, 7, 16, NUK_COL_DIM);
    // Horizontal counter surface
    canvas.fillRect(16, ly - 2, 176, 5, NUK_COL_PANEL);
    canvas.drawFastHLine(16, ly - 2, 176, barCol);
    canvas.drawFastHLine(16, ly + 3, 176, NUK_COL_DIM);
    // Right Nuka-Cola tap spout
    canvas.fillRoundRect(214, ly - 14, 15, 16, 3, NUK_COL_PANEL);
    canvas.drawRoundRect(214, ly - 14, 15, 16, 3, activeLane ? NUK_COL_AMBER : NUK_COL_DIM);
    canvas.fillRect(217, ly - 11, 9, 4, activeLane ? NUK_COL_AMBER : NUK_COL_DIM);
    canvas.fillRect(219, ly - 7, 4, 4, NUK_COL_BRIGHT);
  }

  // Bottle cap tips on bar
  for (uint8_t i = 0; i < NUK_MAX_TIPS; i++) {
    if (!nukTips[i].active) continue;
    int16_t tx = (int16_t)nukTips[i].x;
    int16_t ty = nukLaneY(nukTips[i].lane) - 6;
    canvas.fillCircle(tx, ty, 3, NUK_COL_AMBER);
    canvas.drawPixel(tx, ty, NUK_COL_WHITE);
  }

  // Patrons
  for (uint8_t i = 0; i < NUK_MAX_PATRONS; i++) {
    if (!nukPatrons[i].active) continue;
    drawNukPatronSprite(nukPatrons[i]);
  }

  // Full Nuka-Cola bottles sliding right -> left
  for (uint8_t i = 0; i < NUK_MAX_BOTTLES; i++) {
    if (!nukBottles[i].active) continue;
    int16_t bx = (int16_t)nukBottles[i].x;
    int16_t by = nukLaneY(nukBottles[i].lane) - 7;
    canvas.fillRect(bx - 2, by, 5, 5, NUK_COL_AMBER);
    canvas.fillRect(bx - 1, by - 3, 3, 3, NUK_COL_WHITE);
  }

  // Empty returning mugs sliding left -> right
  for (uint8_t i = 0; i < NUK_MAX_MUGS; i++) {
    if (!nukMugs[i].active) continue;
    int16_t mx = (int16_t)nukMugs[i].x;
    int16_t my = nukLaneY(nukMugs[i].lane) - 7;
    canvas.drawRect(mx - 2, my, 5, 5, NUK_COL_DANGER);
    canvas.drawPixel(mx + 3, my + 2, NUK_COL_DANGER);
  }

  // Bartender at active lane
  {
    int16_t by = nukLaneY(nukPlayerLane) - 8;
    uint16_t bCol = (nukHitFlash > 0) ? NUK_COL_DANGER : NUK_COL_BRIGHT;
    canvas.fillCircle(NUK_BARTENDER_X, by - 5, 3, NUK_COL_WHITE);
    canvas.fillRoundRect(NUK_BARTENDER_X - 4, by - 2, 9, 8, 2, bCol);
    // Serving arm reaching to counter
    canvas.drawFastHLine(NUK_BARTENDER_X - 9, by, 6, NUK_COL_AMBER);
  }

  // Bottom control bar (y = 191..235): [UP] [DN] [POUR!] [II]
  const int16_t btnY = 191;
  const int16_t btnH = 44;
  struct NukBtn { int16_t x; int16_t w; const char* lbl; uint16_t col; };
  NukBtn btns[4] = {
    { 6,   52, "UP",    NUK_COL_BRIGHT },
    { 62,  52, "DOWN",  NUK_COL_BRIGHT },
    { 118, 76, "POUR!", NUK_COL_AMBER  },
    { 198, 36, nukPaused ? ">" : "II", NUK_COL_MID }
  };
  for (uint8_t i = 0; i < 4; i++) {
    canvas.fillRoundRect(btns[i].x, btnY, btns[i].w, btnH, 6, NUK_COL_PANEL);
    canvas.drawRoundRect(btns[i].x, btnY, btns[i].w, btnH, 6, btns[i].col);
    canvas.setTextColor(btns[i].col, NUK_COL_PANEL);
    canvas.drawString(btns[i].lbl, btns[i].x + btns[i].w / 2, btnY + btnH / 2);
  }

  // Pause overlay
  if (nukPaused && !nukGameOver) {
    canvas.fillRoundRect(42, 92, 156, 48, 8, NUK_COL_PANEL);
    canvas.drawRoundRect(42, 92, 156, 48, 8, NUK_COL_BRIGHT);
    canvas.setTextColor(NUK_COL_BRIGHT, NUK_COL_PANEL);
    canvas.drawString("NUKA TAPPER PAUSED", 120, 108);
    canvas.setTextColor(NUK_COL_AMBER, NUK_COL_PANEL);
    canvas.drawString("TAP LANE TO RESUME", 120, 126);
  }

  // Game Over overlay
  if (nukGameOver) {
    canvas.fillRoundRect(34, 68, 172, 108, 8, NUK_COL_PANEL);
    canvas.drawRoundRect(34, 68, 172, 108, 8, NUK_COL_DANGER);
    canvas.setTextColor(NUK_COL_DANGER, NUK_COL_PANEL);
    canvas.drawString("BAR CLOSED!", 120, 84);
    char b1[32], b2[32];
    snprintf(b1, sizeof(b1), "SCORE: %lu  W:%u", (unsigned long)nukScore, (unsigned)nukWave);
    snprintf(b2, sizeof(b2), "BEST: %lu  SRV:%u", (unsigned long)nukBestScore, (unsigned)nukServedTotal);
    canvas.setTextColor(NUK_COL_BRIGHT, NUK_COL_PANEL);
    canvas.drawString(b1, 120, 104);
    canvas.setTextColor(NUK_COL_AMBER, NUK_COL_PANEL);
    canvas.drawString(b2, 120, 120);
    canvas.fillRoundRect(56, 136, 128, 30, 6, NUK_COL_BG);
    canvas.drawRoundRect(56, 136, 128, 30, 6, NUK_COL_BRIGHT);
    canvas.setTextColor(NUK_COL_BRIGHT, NUK_COL_BG);
    canvas.drawString("PLAY AGAIN", 120, 151);
  }
}

void updateNukaTapper() {
  unsigned long now = millis();
  if (now - nukLastTickMs < NUK_TICK_MS) return;
  nukLastTickMs = now;
  nukTickCount++;

  if (nukPourCd > 0) nukPourCd--;
  if (nukHitFlash > 0) nukHitFlash--;

  // 1. Spawn new thirsty patrons on schedule
  if (nukWaveRemaining > 0) {
    if (nukSpawnCd > 0) {
      nukSpawnCd--;
    } else if (nukCountActivePatrons() < NUK_MAX_PATRONS) {
      uint8_t lane = (uint8_t)random(0, NUK_LANE_COUNT);
      uint8_t r = (uint8_t)random(0, 100);
      uint8_t ptype = 0;
      if (nukWave >= 3 && r < 22) ptype = 2;
      else if (nukWave >= 2 && r < 55) ptype = 1;
      else if (r < 25) ptype = 1;
      nukSpawnPatron(lane, ptype);
      nukWaveRemaining--;
      int16_t nextCd = (int16_t)(34 - nukWave * 3);
      if (nextCd < 13) nextCd = 13;
      nukSpawnCd = (uint8_t)nextCd;
    }
  }

  // 2. Move full Nuka-Cola bottles (right -> left) and check patron hits
  for (uint8_t i = 0; i < NUK_MAX_BOTTLES; i++) {
    if (!nukBottles[i].active) continue;
    nukBottles[i].x -= 5.2f;

    // Collect tip if bottle passes over one? Tips are collected by bartender or serving lane
    bool hit = false;
    for (uint8_t p = 0; p < NUK_MAX_PATRONS; p++) {
      if (!nukPatrons[p].active || nukPatrons[p].lane != nukBottles[i].lane) continue;
      if (nukBottles[i].x <= nukPatrons[p].x + 8.0f && nukBottles[i].x >= nukPatrons[p].x - 10.0f) {
        nukBottles[i].active = false;
        hit = true;
        if (nukPatrons[p].hp > 1) {
          nukPatrons[p].hp--;
          nukPatrons[p].x -= 36.0f;
          if (nukPatrons[p].x < NUK_DOOR_X + 6.0f) nukPatrons[p].x = NUK_DOOR_X + 6.0f;
          nukPatrons[p].pushTicks = 8;
          nukScore += 75UL;
          playGameSfx(SFX_NUK_SERVE);
        } else {
          float mx = nukPatrons[p].x;
          uint8_t ptype = nukPatrons[p].type;
          uint8_t plane = nukPatrons[p].lane;
          nukPatrons[p].active = false;
          nukServedTotal++;
          uint32_t pts = (ptype == 2) ? 250UL : ((ptype == 1) ? 150UL : 100UL);
          nukScore += pts;
          if (nukScore > nukBestScore) nukBestScore = nukScore;
          // Ghouls and ~45% of served patrons slide back an empty mug
          if (ptype == 1 || (random(0, 100) < 40)) {
            nukSpawnEmptyMug(plane, mx);
          }
          // Super Mutants and occasional patrons leave a Bottle Cap tip
          if (ptype == 2 || (random(0, 100) < 22)) {
            nukSpawnTip(plane, mx);
          }
          playGameSfx(SFX_NUK_SERVE);
        }
        break;
      }
    }
    if (!hit && nukBottles[i].x <= NUK_DOOR_X) {
      // Uncaught full bottle shattered against the wall!
      nukBottles[i].active = false;
      nukLoseLife();
      if (nukGameOver) {
        renderCurrentScreen();
        return;
      }
    }
  }

  // 3. Move returning empty mugs (left -> right) and check bartender catch
  for (uint8_t i = 0; i < NUK_MAX_MUGS; i++) {
    if (!nukMugs[i].active) continue;
    nukMugs[i].x += 2.6f;
    if (nukMugs[i].x >= NUK_BAR_END_X - 4.0f) {
      if (nukMugs[i].lane == nukPlayerLane) {
        nukMugs[i].active = false;
        nukScore += 50UL;
        if (nukScore > nukBestScore) nukBestScore = nukScore;
        playGameSfx(SFX_NUK_CATCH);
      } else if (nukMugs[i].x >= NUK_BAR_END_X + 6.0f) {
        nukMugs[i].active = false;
        nukLoseLife();
        if (nukGameOver) {
          renderCurrentScreen();
          return;
        }
      }
    }
  }

  // 4. Update bottle cap tips (auto-collected when bartender visits that lane)
  for (uint8_t i = 0; i < NUK_MAX_TIPS; i++) {
    if (!nukTips[i].active) continue;
    if (nukTips[i].lane == nukPlayerLane) {
      nukTips[i].active = false;
      nukScore += 150UL;
      if (nukScore > nukBestScore) nukBestScore = nukScore;
      playGameSfx(SFX_NUK_TIP);
      continue;
    }
    if (nukTips[i].ttl > 0) nukTips[i].ttl--;
    else nukTips[i].active = false;
  }

  // 5. Advance patrons left -> right down their bar lanes
  float speedMul = 1.0f + (float)(nukWave - 1) * 0.10f;
  if (speedMul > 1.85f) speedMul = 1.85f;
  for (uint8_t i = 0; i < NUK_MAX_PATRONS; i++) {
    if (!nukPatrons[i].active) continue;
    if (nukPatrons[i].pushTicks > 0) {
      nukPatrons[i].pushTicks--;
      continue;
    }
    float spd = (nukPatrons[i].type == 1) ? 1.15f : ((nukPatrons[i].type == 2) ? 0.72f : 0.88f);
    nukPatrons[i].x += spd * speedMul;
    if (nukPatrons[i].x >= NUK_BAR_END_X - 2.0f) {
      nukLoseLife();
      renderCurrentScreen();
      return;
    }
  }

  // 6. Check wave complete
  if (nukWaveRemaining == 0 && nukCountActivePatrons() == 0) {
    nukScore += 200UL * (uint32_t)nukWave;
    if (nukScore > nukBestScore) nukBestScore = nukScore;
    nukWave++;
    if ((nukWave % 2 == 0) && nukLives < 3) nukLives++;
    nukLoadWave(nukWave);
    playGameSfx(SFX_NUK_WAVE);
  }

  renderCurrentScreen();
}

void handleNukaTapperScreenTap(int16_t x, int16_t y) {
  if (x <= 44 && y <= 34) {
    stopGameSfx();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  if (x >= 194 && y <= 34) {
    nukaTapperResetGame();
    renderCurrentScreen();
    return;
  }
  if (nukGameOver) {
    if (x >= 50 && x <= 190 && y >= 130 && y <= 178) {
      nukaTapperResetGame();
      renderCurrentScreen();
    }
    return;
  }
  if (y >= NUK_FIELD_Y && y <= NUK_FIELD_Y + NUK_FIELD_H) {
    if (nukPaused) {
      nukPaused = false;
      nukLastTickMs = millis();
      renderCurrentScreen();
      return;
    }
    // Tap directly on any of the 4 lanes jumps bartender there & pours a Nuka-Cola
    int16_t relY = y - NUK_FIELD_Y;
    uint8_t lane = (uint8_t)(relY / 35);
    if (lane >= NUK_LANE_COUNT) lane = NUK_LANE_COUNT - 1;
    nukPlayerLane = lane;
    nukPourBottle();
    renderCurrentScreen();
    return;
  }
  if (y >= 190) {
    if (x < 60) {
      nukPaused = false;
      nukPlayerLane = (nukPlayerLane == 0) ? (NUK_LANE_COUNT - 1) : (uint8_t)(nukPlayerLane - 1);
    } else if (x < 116) {
      nukPaused = false;
      nukPlayerLane = (uint8_t)((nukPlayerLane + 1) % NUK_LANE_COUNT);
    } else if (x < 196) {
      nukPaused = false;
      nukPourBottle();
    } else {
      nukPaused = !nukPaused;
      nukLastTickMs = millis();
    }
    renderCurrentScreen();
  }
}
