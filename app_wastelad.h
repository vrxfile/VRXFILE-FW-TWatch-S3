#ifndef APP_WASTELAD_H
#define APP_WASTELAD_H

// ============================================================================
// WASTELAD MODULE (FALLOUT 76 PIP-BOY HOLOTAPE RPG MINIGAME)
// Modeled after app_tetris.h / app_space_invaders.h for LILYGO T-Watch S3 Plus (240x240)
// Overworld exploration (13x7 Pip-Boy CRT map) + Turn-based Wasteland Combat
// ============================================================================

#define WST_COLS          13
#define WST_ROWS          7
#define WST_TILE_SIZE     16
#define WST_MAP_X         16
#define WST_MAP_Y         58
#define WST_FIELD_X       6
#define WST_FIELD_Y       48
#define WST_FIELD_W       228
#define WST_FIELD_H       138
#define WST_MAX_ENEMIES   5
#define WST_TICK_MS       160UL

// Tile types in overworld map
static const uint8_t WST_TILE_EMPTY  = 0;
static const uint8_t WST_TILE_WALL   = 1;
static const uint8_t WST_TILE_RAD    = 2;
static const uint8_t WST_TILE_CRATE  = 3;
static const uint8_t WST_TILE_CAMP   = 4;
static const uint8_t WST_TILE_EXIT   = 5;

// Enemy archetypes (3 distinct behaviors & portraits)
static const uint8_t WST_ENEMY_ROACH  = 0; // Erratic scurrier
static const uint8_t WST_ENEMY_RAIDER = 1; // Line-of-sight hunter
static const uint8_t WST_ENEMY_CLAW   = 2; // Heavy guardian boss with telegraphed charge

// Pip-Boy phosphor green CRT palette (RGB565)
static const uint16_t WST_CRT_BG      = 0x00A1; // Deep phosphor dark green-black
static const uint16_t WST_CRT_PANEL   = 0x0183; // Dark Pip-Boy card fill
static const uint16_t WST_CRT_DIM     = 0x0366; // Dim phosphor grid / walls
static const uint16_t WST_CRT_MID     = 0x0589; // Mid phosphor green
static const uint16_t WST_CRT_BRIGHT  = 0x1FE8; // Bright Pip-Boy phosphor green
static const uint16_t WST_CRT_AMBER   = 0xFEA0; // Radiation / crit / charge alert
static const uint16_t WST_CRT_DANGER  = 0xF9A6; // Danger / low HP highlight

struct WasteladEnemy {
  bool    alive;
  uint8_t type;
  int8_t  x;
  int8_t  y;
  int16_t hp;
  int16_t maxHp;
  int16_t atk;
  uint8_t moveCd;
  bool    charging;
};

static uint8_t       wstMap[WST_ROWS][WST_COLS];
static WasteladEnemy wstEnemies[WST_MAX_ENEMIES];
static int8_t        wstPlayerX = 1;
static int8_t        wstPlayerY = 3;
static int16_t       wstHp = 24;
static int16_t       wstMaxHp = 24;
static int16_t       wstAtk = 5;
static uint16_t      wstXp = 0;
static uint16_t      wstXpNext = 20;
static uint8_t       wstLevel = 1;
static uint8_t       wstArea = 1;
static uint8_t       wstStimpaks = 2;
static uint32_t      wstScore = 0;
static uint32_t      wstBestScore = 0;
static bool          wstInCombat = false;
static int8_t        wstCombatIdx = -1;
static uint8_t       wstVatsCharge = 2; // 2 = READY
static uint8_t       wstFlashTicks = 0;
static bool          wstFlashEnemy = false;
static uint16_t      wstTickCount = 0;
static bool          wstPaused = false;
static bool          wstGameOver = false;
static uint32_t      lastWstTickMs = 0;
static char          wstLogLine[34] = "EXPLORE THE WASTELAND!";

static uint8_t wasteladAliveEnemyCount() {
  uint8_t cnt = 0;
  for (uint8_t i = 0; i < WST_MAX_ENEMIES; i++) {
    if (wstEnemies[i].alive) cnt++;
  }
  return cnt;
}

static const char* wasteladEnemyName(uint8_t type) {
  if (type == WST_ENEMY_ROACH) return "RADROACH";
  if (type == WST_ENEMY_RAIDER) return "RAIDER";
  return "DEATHCLAW";
}

static void wasteladSetLog(const char* msg) {
  snprintf(wstLogLine, sizeof(wstLogLine), "%s", msg);
}

static void wasteladLoadArea(uint8_t area) {
  static const char* MAPS[4][WST_ROWS] = {
    {
      "#############",
      "#..C..#....E#",
      "#.##..#..##.#",
      "#.....R.....#",
      "#.##..#..##.#",
      "#..H..#..C..#",
      "#############"
    },
    {
      "#############",
      "#..#..C..#E.#",
      "#..#.##..#..#",
      "#....R......#",
      "#.##.##..#..#",
      "#C.H....C...#",
      "#############"
    },
    {
      "#############",
      "#C..#...#..E#",
      "#.#.#.R.#.#.#",
      "#...#...#...#",
      "#.#..R.R..#.#",
      "#..H..C.....#",
      "#############"
    },
    {
      "#############",
      "#..C..R..C.E#",
      "#.###.#.###.#",
      "#.....#.....#",
      "#.#.R.#.R.#.#",
      "#H....C.....#",
      "#############"
    }
  };

  uint8_t mIdx = (uint8_t)((area - 1) % 4);
  for (int8_t r = 0; r < WST_ROWS; r++) {
    for (int8_t c = 0; c < WST_COLS; c++) {
      char ch = MAPS[mIdx][r][c];
      uint8_t t = WST_TILE_EMPTY;
      if (ch == '#') t = WST_TILE_WALL;
      else if (ch == 'R') t = WST_TILE_RAD;
      else if (ch == 'C') t = WST_TILE_CRATE;
      else if (ch == 'H') t = WST_TILE_CAMP;
      else if (ch == 'E') t = WST_TILE_EXIT;
      wstMap[r][c] = t;
    }
  }

  wstPlayerX = 1;
  wstPlayerY = 3;
  wstInCombat = false;
  wstCombatIdx = -1;

  for (uint8_t i = 0; i < WST_MAX_ENEMIES; i++) {
    wstEnemies[i].alive = false;
    wstEnemies[i].charging = false;
    wstEnemies[i].moveCd = (uint8_t)(4 + i * 2);
  }

  // Deterministic safe spawns (>= 4 tiles away from player spawn at (1, 3))
  static const int8_t SPAWN_X[4] = { 5, 8, 10, 10 };
  static const int8_t SPAWN_Y[4] = { 1, 5, 3, 1 };
  uint8_t enemyCount = (area == 1) ? 3 : 4;
  if (enemyCount > WST_MAX_ENEMIES) enemyCount = WST_MAX_ENEMIES;

  for (uint8_t i = 0; i < enemyCount; i++) {
    uint8_t eType = WST_ENEMY_ROACH;
    if (i == enemyCount - 1) {
      eType = WST_ENEMY_CLAW; // Sector guardian
    } else if (i >= 1) {
      eType = WST_ENEMY_RAIDER;
    }

    int16_t baseHp = (eType == WST_ENEMY_ROACH) ? 10 : (eType == WST_ENEMY_RAIDER ? 16 : 24);
    int16_t baseAtk = (eType == WST_ENEMY_ROACH) ? 3 : (eType == WST_ENEMY_RAIDER ? 4 : 6);
    int16_t scaleHp = (int16_t)((area - 1) * 4);
    int16_t scaleAtk = (int16_t)((area - 1) / 2);

    wstEnemies[i].alive = true;
    wstEnemies[i].type = eType;
    wstEnemies[i].x = SPAWN_X[i];
    wstEnemies[i].y = SPAWN_Y[i];
    wstEnemies[i].maxHp = (int16_t)(baseHp + scaleHp);
    wstEnemies[i].hp = wstEnemies[i].maxHp;
    wstEnemies[i].atk = (int16_t)(baseAtk + scaleAtk);
    wstEnemies[i].moveCd = (uint8_t)(5 + i * 2);
    wstEnemies[i].charging = false;
  }

  char buf[34];
  snprintf(buf, sizeof(buf), "SECTOR %u: CLEAR & REACH EXIT", (unsigned)area);
  wasteladSetLog(buf);
}

void wasteladResetGame() {
  wstHp = 24;
  wstMaxHp = 24;
  wstAtk = 5;
  wstXp = 0;
  wstXpNext = 20;
  wstLevel = 1;
  wstArea = 1;
  wstStimpaks = 2;
  wstScore = 0;
  wstInCombat = false;
  wstCombatIdx = -1;
  wstVatsCharge = 2;
  wstFlashTicks = 0;
  wstFlashEnemy = false;
  wstTickCount = 0;
  wstPaused = false;
  wstGameOver = false;
  wasteladLoadArea(1);
  lastWstTickMs = millis();
}

static bool wasteladIsWalkable(int8_t x, int8_t y) {
  if (x < 0 || x >= WST_COLS || y < 0 || y >= WST_ROWS) return false;
  uint8_t t = wstMap[y][x];
  return (t != WST_TILE_WALL && t != WST_TILE_RAD);
}

static int8_t wasteladEnemyAt(int8_t x, int8_t y) {
  for (uint8_t i = 0; i < WST_MAX_ENEMIES; i++) {
    if (wstEnemies[i].alive && wstEnemies[i].x == x && wstEnemies[i].y == y) {
      return (int8_t)i;
    }
  }
  return -1;
}

static void wasteladStartCombat(int8_t idx) {
  if (idx < 0 || idx >= WST_MAX_ENEMIES || !wstEnemies[idx].alive) return;
  wstInCombat = true;
  wstCombatIdx = idx;
  wstEnemies[idx].charging = false;
  char buf[34];
  snprintf(buf, sizeof(buf), "%s AMBUSH!", wasteladEnemyName(wstEnemies[idx].type));
  wasteladSetLog(buf);
  playGameSfx(SFX_WST_ATTACK);
}

static void wasteladCheckLevelUp() {
  while (wstXp >= wstXpNext) {
    wstXp = (uint16_t)(wstXp - wstXpNext);
    wstLevel++;
    wstXpNext = (uint16_t)(wstXpNext + 14);
    wstMaxHp = (int16_t)(wstMaxHp + 6);
    wstHp = wstMaxHp;
    wstAtk = (int16_t)(wstAtk + 2);
    wstScore += 100;
    if (wstScore > wstBestScore) wstBestScore = wstScore;
    char buf[34];
    snprintf(buf, sizeof(buf), "LEVEL UP! LVL %u ATK+%d", (unsigned)wstLevel, (int)wstAtk);
    wasteladSetLog(buf);
    playGameSfx(SFX_WST_LEVELUP);
  }
}

static void wasteladMovePlayer(int8_t dx, int8_t dy) {
  if (wstPaused || wstGameOver || wstInCombat) return;
  int8_t nx = (int8_t)(wstPlayerX + dx);
  int8_t ny = (int8_t)(wstPlayerY + dy);
  if (!wasteladIsWalkable(nx, ny)) return;

  int8_t eIdx = wasteladEnemyAt(nx, ny);
  if (eIdx >= 0) {
    wasteladStartCombat(eIdx);
    return;
  }

  wstPlayerX = nx;
  wstPlayerY = ny;
  playGameSfx(SFX_WST_STEP);

  uint8_t tile = wstMap[ny][nx];
  if (tile == WST_TILE_CRATE) {
    wstMap[ny][nx] = WST_TILE_EMPTY;
    wstScore += 50;
    if (wstScore > wstBestScore) wstBestScore = wstScore;
    if ((esp_random() & 1) == 0 && wstStimpaks < 9) {
      wstStimpaks++;
      wasteladSetLog("LOOT: +50 CAPS & STIMPAK!");
    } else {
      wstXp = (uint16_t)(wstXp + 8);
      wasteladSetLog("LOOT: +50 CAPS & +8 XP!");
      wasteladCheckLevelUp();
    }
    playGameSfx(SFX_WST_LOOT);
  } else if (tile == WST_TILE_CAMP) {
    if (wstHp < wstMaxHp) {
      wstHp = wstMaxHp;
      wasteladSetLog("VAULT MEDBAY: HP FULL!");
      playGameSfx(SFX_WST_LOOT);
    } else {
      wasteladSetLog("VAULT MEDBAY: HEALTH OK");
    }
  } else if (tile == WST_TILE_EXIT) {
    if (wasteladAliveEnemyCount() > 0) {
      char buf[34];
      snprintf(buf, sizeof(buf), "CLEAR %u FOES TO UNLOCK", (unsigned)wasteladAliveEnemyCount());
      wasteladSetLog(buf);
    } else {
      wstArea++;
      wstScore += 150;
      if (wstScore > wstBestScore) wstBestScore = wstScore;
      if (wstStimpaks < 9) wstStimpaks++;
      wasteladLoadArea(wstArea);
      playGameSfx(SFX_WST_LEVELUP);
    }
  }
}

static void wasteladUseStimpak() {
  if (wstPaused || wstGameOver) return;
  if (wstStimpaks == 0) {
    wasteladSetLog("NO STIMPAKS LEFT!");
    return;
  }
  if (wstHp >= wstMaxHp) {
    wasteladSetLog("HP ALREADY FULL!");
    return;
  }
  wstStimpaks--;
  int16_t heal = (int16_t)(wstMaxHp / 2 + 4);
  wstHp = (int16_t)(wstHp + heal);
  if (wstHp > wstMaxHp) wstHp = wstMaxHp;
  char buf[34];
  snprintf(buf, sizeof(buf), "STIMPAK USED: +%d HP", (int)heal);
  wasteladSetLog(buf);
  playGameSfx(SFX_WST_LOOT);
}

static void wasteladEnemyCounterAttack() {
  if (!wstInCombat || wstCombatIdx < 0 || wstCombatIdx >= WST_MAX_ENEMIES) return;
  WasteladEnemy &e = wstEnemies[wstCombatIdx];
  if (!e.alive) return;

  // Deathclaw telegraphs a heavy charge every other turn
  if (e.type == WST_ENEMY_CLAW && !e.charging && (esp_random() % 3) == 0) {
    e.charging = true;
    wasteladSetLog("DEATHCLAW CHARGES UP!");
    return;
  }

  int16_t dmg = e.atk;
  if (e.charging) {
    dmg = (int16_t)(dmg + 3);
    e.charging = false;
  }
  if (dmg < 1) dmg = 1;
  wstHp = (int16_t)(wstHp - dmg);
  wstFlashTicks = 3;
  wstFlashEnemy = false;

  if (wstHp <= 0) {
    wstHp = 0;
    wstGameOver = true;
    wstInCombat = false;
    wasteladSetLog("YOU DIED IN THE WASTELAND");
    playGameSfx(SFX_WST_GAMEOVER);
  } else {
    char buf[34];
    snprintf(buf, sizeof(buf), "%s HITS FOR -%d HP!", wasteladEnemyName(e.type), (int)dmg);
    wasteladSetLog(buf);
    playGameSfx(SFX_WST_HIT);
  }
}

static void wasteladCombatAction(uint8_t act) {
  // act: 0=ATK, 1=VATS, 2=STIM, 3=RUN
  if (wstPaused || wstGameOver || !wstInCombat || wstCombatIdx < 0) return;
  WasteladEnemy &e = wstEnemies[wstCombatIdx];
  if (!e.alive) {
    wstInCombat = false;
    wstCombatIdx = -1;
    return;
  }

  if (act == 2) {
    if (wstStimpaks > 0 && wstHp < wstMaxHp) {
      wasteladUseStimpak();
      wasteladEnemyCounterAttack();
    } else {
      wasteladUseStimpak();
    }
    return;
  }

  if (act == 3) {
    if (e.type == WST_ENEMY_CLAW && (esp_random() & 1) == 0) {
      wasteladSetLog("RETREAT BLOCKED!");
      wasteladEnemyCounterAttack();
      return;
    }
    wstInCombat = false;
    wstCombatIdx = -1;
    wasteladSetLog("ESCAPED TO WASTELAND!");
    playGameSfx(SFX_WST_STEP);
    return;
  }

  int16_t dmg = wstAtk;
  if (act == 1) {
    if (wstVatsCharge < 2) {
      wasteladSetLog("VATS CHARGING... USE ATK");
      return;
    }
    wstVatsCharge = 0;
    dmg = (int16_t)(wstAtk * 2 + 2);
  } else {
    if (wstVatsCharge < 2) wstVatsCharge++;
    if ((esp_random() % 5) == 0) {
      dmg = (int16_t)(dmg + 2); // Crit!
    }
  }

  e.hp = (int16_t)(e.hp - dmg);
  wstFlashTicks = 3;
  wstFlashEnemy = true;
  playGameSfx(SFX_WST_ATTACK);

  if (e.hp <= 0) {
    e.hp = 0;
    e.alive = false;
    wstInCombat = false;
    wstCombatIdx = -1;
    uint16_t xpGain = (e.type == WST_ENEMY_ROACH) ? 10 : (e.type == WST_ENEMY_RAIDER ? 16 : 28);
    uint32_t capGain = (e.type == WST_ENEMY_ROACH) ? 40 : (e.type == WST_ENEMY_RAIDER ? 80 : 160);
    wstXp = (uint16_t)(wstXp + xpGain);
    wstScore += capGain;
    if (wstScore > wstBestScore) wstBestScore = wstScore;
    if (e.type == WST_ENEMY_CLAW && wstStimpaks < 9) {
      wstStimpaks++;
    }
    char buf[34];
    snprintf(buf, sizeof(buf), "DEFEATED! +%u XP +%lu CAPS", (unsigned)xpGain, (unsigned long)capGain);
    wasteladSetLog(buf);
    playGameSfx(SFX_WST_LOOT);
    wasteladCheckLevelUp();
    return;
  }

  // Enemy counter-attacks
  wasteladEnemyCounterAttack();
}

static void wasteladStepEnemies() {
  static const int8_t DX[4] = { 1, -1, 0, 0 };
  static const int8_t DY[4] = { 0, 0, 1, -1 };

  for (uint8_t i = 0; i < WST_MAX_ENEMIES; i++) {
    WasteladEnemy &e = wstEnemies[i];
    if (!e.alive) continue;
    if (e.moveCd > 0) {
      e.moveCd--;
      continue;
    }

    int8_t ddx = (int8_t)(wstPlayerX - e.x);
    int8_t ddy = (int8_t)(wstPlayerY - e.y);
    int8_t dist = (int8_t)(abs(ddx) + abs(ddy));

    int8_t nx = e.x;
    int8_t ny = e.y;

    if (e.type == WST_ENEMY_ROACH) {
      // Archetype 1: Erratic scurrier (random walk)
      uint8_t dir = (uint8_t)(esp_random() & 3);
      nx = (int8_t)(e.x + DX[dir]);
      ny = (int8_t)(e.y + DY[dir]);
      e.moveCd = 6;
    } else if (e.type == WST_ENEMY_RAIDER) {
      // Archetype 2: Line-of-sight chaser within 4 tiles, patrol otherwise
      if (dist <= 4) {
        if (abs(ddx) >= abs(ddy)) nx = (int8_t)(e.x + (ddx > 0 ? 1 : -1));
        else ny = (int8_t)(e.y + (ddy > 0 ? 1 : -1));
      } else {
        uint8_t dir = (uint8_t)(esp_random() & 3);
        nx = (int8_t)(e.x + DX[dir]);
        ny = (int8_t)(e.y + DY[dir]);
      }
      e.moveCd = 8;
    } else {
      // Archetype 3: Deathclaw guards right side near exit, stalks when close (dist <= 3)
      if (dist <= 3) {
        if (abs(ddx) >= abs(ddy)) nx = (int8_t)(e.x + (ddx > 0 ? 1 : -1));
        else ny = (int8_t)(e.y + (ddy > 0 ? 1 : -1));
      } else {
        // Patrol near exit column x >= 9
        int8_t stepY = (e.y <= 2) ? 1 : -1;
        ny = (int8_t)(e.y + stepY);
      }
      e.moveCd = 10;
    }

    if (nx == wstPlayerX && ny == wstPlayerY) {
      wasteladStartCombat((int8_t)i);
      return;
    }

    if (wasteladIsWalkable(nx, ny) && wstMap[ny][nx] != WST_TILE_EXIT && wasteladEnemyAt(nx, ny) < 0) {
      e.x = nx;
      e.y = ny;
    }
  }
}

void updateWasteladGame() {
  if (wstPaused || wstGameOver) return;
  uint32_t now = millis();
  if (now - lastWstTickMs < WST_TICK_MS) return;
  lastWstTickMs = now;
  wstTickCount++;

  if (wstFlashTicks > 0) {
    wstFlashTicks--;
  }
  if (!wstInCombat) {
    wasteladStepEnemies();
  }
  renderCurrentScreen();
}

static void drawWasteladEnemyPortrait(uint8_t type, int16_t cx, int16_t cy, bool flash) {
  uint16_t fg = flash ? 0xFFFF : WST_CRT_BRIGHT;
  uint16_t mid = flash ? WST_CRT_AMBER : WST_CRT_MID;
  if (type == WST_ENEMY_ROACH) {
    // Radroach pixel sprite
    canvas.fillRoundRect(cx - 18, cy - 10, 36, 20, 8, mid);
    canvas.drawRoundRect(cx - 18, cy - 10, 36, 20, 8, fg);
    canvas.fillCircle(cx - 18, cy, 6, fg);
    canvas.drawLine(cx - 22, cy - 4, cx - 30, cy - 12, fg);
    canvas.drawLine(cx - 22, cy + 4, cx - 30, cy + 12, fg);
    for (int8_t l = -1; l <= 1; l++) {
      canvas.drawLine(cx + l * 10, cy - 10, cx + l * 12, cy - 18, fg);
      canvas.drawLine(cx + l * 10, cy + 10, cx + l * 12, cy + 18, fg);
    }
    canvas.fillCircle(cx - 19, cy - 2, 1, WST_CRT_BG);
    canvas.fillCircle(cx - 19, cy + 2, 1, WST_CRT_BG);
  } else if (type == WST_ENEMY_RAIDER) {
    // Wasteland Raider silhouette with mohawk & visor
    canvas.fillTriangle(cx - 6, cy - 18, cx, cy - 28, cx + 6, cy - 18, WST_CRT_AMBER);
    canvas.fillCircle(cx, cy - 12, 9, fg);
    canvas.fillRect(cx - 6, cy - 15, 12, 4, WST_CRT_BG);
    canvas.fillRect(cx - 4, cy - 14, 3, 2, WST_CRT_AMBER);
    canvas.fillRect(cx + 1, cy - 14, 3, 2, WST_CRT_AMBER);
    canvas.fillRoundRect(cx - 14, cy - 2, 28, 22, 4, mid);
    canvas.drawRoundRect(cx - 14, cy - 2, 28, 22, 4, fg);
    canvas.drawLine(cx - 14, cy + 2, cx + 14, cy + 14, fg);
    canvas.fillRect(cx + 15, cy - 10, 4, 24, fg); // Club/rifle
  } else {
    // Deathclaw horned silhouette
    canvas.fillTriangle(cx - 10, cy - 16, cx - 22, cy - 26, cx - 4, cy - 20, WST_CRT_AMBER);
    canvas.fillTriangle(cx + 10, cy - 16, cx + 22, cy - 26, cx + 4, cy - 20, WST_CRT_AMBER);
    canvas.fillRoundRect(cx - 12, cy - 20, 24, 16, 4, fg);
    canvas.fillRect(cx - 7, cy - 15, 4, 3, WST_CRT_BG);
    canvas.fillRect(cx + 3, cy - 15, 4, 3, WST_CRT_BG);
    canvas.fillRect(cx - 6, cy - 14, 2, 2, WST_CRT_DANGER);
    canvas.fillRect(cx + 4, cy - 14, 2, 2, WST_CRT_DANGER);
    canvas.fillRoundRect(cx - 18, cy - 3, 36, 23, 5, mid);
    canvas.drawRoundRect(cx - 18, cy - 3, 36, 23, 5, fg);
    // Claws
    canvas.drawLine(cx - 18, cy + 4, cx - 26, cy + 14, WST_CRT_AMBER);
    canvas.drawLine(cx + 18, cy + 4, cx + 26, cy + 14, WST_CRT_AMBER);
  }
}

void drawWasteladScreen() {
  canvas.fillScreen(WST_CRT_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right Restart button
  canvas.fillRoundRect(198, 4, 38, 22, 5, WST_CRT_PANEL);
  canvas.drawRoundRect(198, 4, 38, 22, 5, WST_CRT_BRIGHT);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(WST_CRT_BRIGHT, WST_CRT_PANEL);
  canvas.drawString("RST", 217, 15);

  // Compact Pip-Boy HUD bar (y=29..46)
  canvas.fillRoundRect(6, 29, 228, 17, 4, WST_CRT_PANEL);
  canvas.drawRoundRect(6, 29, 228, 17, 4, WST_CRT_MID);
  char hudBuf[44];
  snprintf(hudBuf, sizeof(hudBuf), "HP:%d/%d L%u A%u S:%u CAP:%lu",
           (int)wstHp, (int)wstMaxHp, (unsigned)wstLevel,
           (unsigned)wstArea, (unsigned)wstStimpaks, (unsigned long)wstScore);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor((wstHp * 4 <= wstMaxHp) ? WST_CRT_DANGER : WST_CRT_BRIGHT, WST_CRT_PANEL);
  canvas.drawString(hudBuf, 120, 38);

  // CRT Viewport frame (x=6..234, y=48..186)
  canvas.fillRect(WST_FIELD_X, WST_FIELD_Y, WST_FIELD_W, WST_FIELD_H, WST_CRT_BG);
  canvas.drawRect(WST_FIELD_X, WST_FIELD_Y, WST_FIELD_W, WST_FIELD_H, WST_CRT_BRIGHT);

  if (!wstInCombat) {
    // Draw 13x7 Wasteland overworld map
    bool exitOpen = (wasteladAliveEnemyCount() == 0);
    for (int8_t r = 0; r < WST_ROWS; r++) {
      for (int8_t c = 0; c < WST_COLS; c++) {
        int16_t tx = (int16_t)(WST_MAP_X + c * WST_TILE_SIZE);
        int16_t ty = (int16_t)(WST_MAP_Y + r * WST_TILE_SIZE);
        uint8_t t = wstMap[r][c];
        if (t == WST_TILE_WALL) {
          canvas.fillRect(tx + 1, ty + 1, WST_TILE_SIZE - 2, WST_TILE_SIZE - 2, WST_CRT_DIM);
          canvas.drawRect(tx + 1, ty + 1, WST_TILE_SIZE - 2, WST_TILE_SIZE - 2, WST_CRT_MID);
        } else if (t == WST_TILE_RAD) {
          canvas.fillRect(tx + 2, ty + 2, WST_TILE_SIZE - 4, WST_TILE_SIZE - 4, 0x2260);
          canvas.drawPixel(tx + 6, ty + 6, WST_CRT_AMBER);
          canvas.drawPixel(tx + 10, ty + 9, WST_CRT_AMBER);
        } else if (t == WST_TILE_CRATE) {
          canvas.drawRect(tx + 3, ty + 3, 10, 10, WST_CRT_AMBER);
          canvas.drawLine(tx + 3, ty + 3, tx + 12, ty + 12, WST_CRT_AMBER);
        } else if (t == WST_TILE_CAMP) {
          canvas.fillRect(tx + 6, ty + 3, 4, 10, WST_CRT_BRIGHT);
          canvas.fillRect(tx + 3, ty + 6, 10, 4, WST_CRT_BRIGHT);
        } else if (t == WST_TILE_EXIT) {
          uint16_t eCol = exitOpen ? WST_CRT_BRIGHT : WST_CRT_DIM;
          canvas.drawRect(tx + 2, ty + 2, 12, 12, eCol);
          canvas.fillTriangle(tx + 6, ty + 5, tx + 11, ty + 8, tx + 6, ty + 11, eCol);
        }
      }
    }

    // Draw roaming wasteland enemies
    for (uint8_t i = 0; i < WST_MAX_ENEMIES; i++) {
      if (!wstEnemies[i].alive) continue;
      int16_t ex = (int16_t)(WST_MAP_X + wstEnemies[i].x * WST_TILE_SIZE + 8);
      int16_t ey = (int16_t)(WST_MAP_Y + wstEnemies[i].y * WST_TILE_SIZE + 8);
      uint16_t eCol = (wstEnemies[i].type == WST_ENEMY_CLAW) ? WST_CRT_DANGER
                    : (wstEnemies[i].type == WST_ENEMY_RAIDER ? WST_CRT_AMBER : WST_CRT_BRIGHT);
      if (wstEnemies[i].type == WST_ENEMY_ROACH) {
        canvas.fillCircle(ex, ey, 4, eCol);
        canvas.drawLine(ex - 5, ey - 3, ex + 5, ey + 3, eCol);
      } else if (wstEnemies[i].type == WST_ENEMY_RAIDER) {
        canvas.fillTriangle(ex, ey - 5, ex - 5, ey + 5, ex + 5, ey + 5, eCol);
      } else {
        canvas.fillRect(ex - 5, ey - 4, 10, 9, eCol);
        canvas.drawLine(ex - 6, ey - 6, ex - 2, ey - 4, WST_CRT_AMBER);
        canvas.drawLine(ex + 6, ey - 6, ex + 2, ey - 4, WST_CRT_AMBER);
      }
    }

    // Draw Wastelad hero sprite
    int16_t px = (int16_t)(WST_MAP_X + wstPlayerX * WST_TILE_SIZE + 8);
    int16_t py = (int16_t)(WST_MAP_Y + wstPlayerY * WST_TILE_SIZE + 8);
    canvas.fillCircle(px, py - 3, 3, WST_CRT_BRIGHT);
    canvas.fillRect(px - 3, py, 6, 6, WST_CRT_BRIGHT);
    canvas.drawPixel(px + 4, py + 1, WST_CRT_AMBER); // Blaster/sword glint

    // Status message ticker at bottom of CRT viewport
    canvas.fillRect(WST_FIELD_X + 2, 171, WST_FIELD_W - 4, 13, WST_CRT_PANEL);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(WST_CRT_BRIGHT, WST_CRT_PANEL);
    canvas.drawString(wstLogLine, 120, 178);
  } else if (wstCombatIdx >= 0 && wstCombatIdx < WST_MAX_ENEMIES) {
    // Turn-Based Pip-Boy Combat Viewport
    const WasteladEnemy &e = wstEnemies[wstCombatIdx];

    // Enemy header + HP bar
    canvas.setTextDatum(top_left);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(e.charging ? WST_CRT_AMBER : WST_CRT_BRIGHT, WST_CRT_BG);
    canvas.drawString(wasteladEnemyName(e.type), 14, 52);

    char eHpBuf[20];
    snprintf(eHpBuf, sizeof(eHpBuf), "HP %d/%d", (int)e.hp, (int)e.maxHp);
    canvas.setTextDatum(top_right);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(WST_CRT_AMBER, WST_CRT_BG);
    canvas.drawString(eHpBuf, 226, 56);

    // Enemy HP bar
    int16_t barW = 212;
    int16_t fillW = (e.maxHp > 0) ? (int16_t)((e.hp * barW) / e.maxHp) : 0;
    if (fillW < 0) fillW = 0;
    canvas.drawRect(14, 70, barW, 8, WST_CRT_MID);
    if (fillW > 0) {
      canvas.fillRect(15, 71, fillW - 2 > 0 ? fillW - 2 : 1, 6, e.charging ? WST_CRT_AMBER : WST_CRT_BRIGHT);
    }

    // Center enemy portrait
    bool flashE = (wstFlashTicks > 0 && wstFlashEnemy);
    drawWasteladEnemyPortrait(e.type, 120, 114, flashE);

    if (e.charging) {
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(WST_CRT_AMBER, WST_CRT_BG);
      canvas.drawString("! CHARGING HEAVY HIT !", 120, 146);
    } else {
      char vatsBuf[24];
      snprintf(vatsBuf, sizeof(vatsBuf), "ATK:%d  VATS:%s",
               (int)wstAtk, (wstVatsCharge >= 2) ? "READY" : "WAIT");
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(WST_CRT_MID, WST_CRT_BG);
      canvas.drawString(vatsBuf, 120, 146);
    }

    // Combat log line
    uint16_t logBg = (wstFlashTicks > 0 && !wstFlashEnemy) ? 0x4000 : WST_CRT_PANEL;
    canvas.fillRect(WST_FIELD_X + 2, 166, WST_FIELD_W - 4, 18, logBg);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(WST_CRT_BRIGHT, logBg);
    canvas.drawString(wstLogLine, 120, 175);
  }

  // Bottom touch controls (y=192..236)
  canvas.setTextDatum(middle_center);
  if (!wstInCombat) {
    // Overworld deck: <  ^  v  >  HEAL
    const char* labels[5] = { "<", "^", "v", ">", "HEAL" };
    for (int8_t i = 0; i < 5; i++) {
      int16_t bx = (int16_t)(6 + i * 46);
      uint16_t bd = (i == 4) ? WST_CRT_AMBER : WST_CRT_BRIGHT;
      canvas.fillRoundRect(bx, 192, 43, 44, 6, WST_CRT_PANEL);
      canvas.drawRoundRect(bx, 192, 43, 44, 6, bd);
      if (i == 4) {
        canvas.setFont(&fonts::Font0);
      } else {
        canvas.setFont(&fonts::Font2);
      }
      canvas.setTextColor(bd, WST_CRT_PANEL);
      canvas.drawString(labels[i], (int16_t)(bx + 21), 214);
    }
  } else {
    // Combat deck: ATK  VATS  STIM  RUN
    const char* labels[4] = { "ATK", "VATS", "STIM", "RUN" };
    for (int8_t i = 0; i < 4; i++) {
      int16_t bx = (int16_t)(6 + i * 58);
      uint16_t bd = (i == 0) ? WST_CRT_BRIGHT
                  : (i == 1) ? ((wstVatsCharge >= 2) ? WST_CRT_AMBER : WST_CRT_DIM)
                  : (i == 2) ? ((wstStimpaks > 0) ? WST_CRT_BRIGHT : WST_CRT_DIM)
                  : WST_CRT_MID;
      canvas.fillRoundRect(bx, 192, 54, 44, 6, WST_CRT_PANEL);
      canvas.drawRoundRect(bx, 192, 54, 44, 6, bd);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(bd, WST_CRT_PANEL);
      canvas.drawString(labels[i], (int16_t)(bx + 27), 214);
    }
  }

  // Pause overlay
  if (wstPaused && !wstGameOver) {
    canvas.fillRoundRect(46, 86, 148, 66, 8, WST_CRT_PANEL);
    canvas.drawRoundRect(46, 86, 148, 66, 8, WST_CRT_AMBER);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font4);
    canvas.setTextColor(WST_CRT_AMBER, WST_CRT_PANEL);
    canvas.drawString("PAUSED", 120, 110);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(WST_CRT_BRIGHT, WST_CRT_PANEL);
    canvas.drawString("TAP FIELD TO RESUME", 120, 134);
  }

  // Game Over modal dialog
  if (wstGameOver) {
    canvas.fillRoundRect(28, 62, 184, 118, 10, WST_CRT_PANEL);
    canvas.drawRoundRect(28, 62, 184, 118, 10, WST_CRT_DANGER);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font4);
    canvas.setTextColor(WST_CRT_DANGER, WST_CRT_PANEL);
    canvas.drawString("Game over", 120, 86);
    char goBuf[36];
    snprintf(goBuf, sizeof(goBuf), "Caps:%lu  Lvl:%u", (unsigned long)wstScore, (unsigned)wstLevel);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(WST_CRT_BRIGHT, WST_CRT_PANEL);
    canvas.drawString(goBuf, 120, 112);

    canvas.fillRoundRect(64, 132, 112, 36, 8, WST_CRT_BRIGHT);
    canvas.drawRoundRect(64, 132, 112, 36, 8, WST_CRT_BG);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(WST_CRT_BG, WST_CRT_BRIGHT);
    canvas.drawString("OK", 120, 150);
  }
}

void handleWasteladScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    stopGameSfx();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // Top-right RST -> restart
  if (x >= 194 && y <= 34) {
    stopGameSfx();
    wasteladResetGame();
    renderCurrentScreen();
    return;
  }
  // Game Over modal OK -> restart
  if (wstGameOver) {
    if (x >= 50 && x <= 190 && y >= 124 && y <= 178) {
      wasteladResetGame();
      renderCurrentScreen();
    }
    return;
  }

  // Tap playfield to toggle pause when paused, or directional step relative to player
  if (y >= WST_FIELD_Y && y <= WST_FIELD_Y + WST_FIELD_H) {
    if (wstPaused) {
      wstPaused = false;
      lastWstTickMs = millis();
      renderCurrentScreen();
      return;
    }
    if (!wstInCombat) {
      int16_t px = (int16_t)(WST_MAP_X + wstPlayerX * WST_TILE_SIZE + 8);
      int16_t py = (int16_t)(WST_MAP_Y + wstPlayerY * WST_TILE_SIZE + 8);
      int16_t ddx = (int16_t)(x - px);
      int16_t ddy = (int16_t)(y - py);
      if (abs(ddx) <= 10 && abs(ddy) <= 10) {
        wstPaused = true;
      } else if (abs(ddx) >= abs(ddy)) {
        wasteladMovePlayer((ddx > 0) ? 1 : -1, 0);
      } else {
        wasteladMovePlayer(0, (ddy > 0) ? 1 : -1);
      }
      renderCurrentScreen();
      return;
    }
  }

  // Bottom control deck (y >= 190)
  if (y >= 190) {
    if (wstPaused) {
      wstPaused = false;
      lastWstTickMs = millis();
      renderCurrentScreen();
      return;
    }
    if (!wstInCombat) {
      if (x < 50) wasteladMovePlayer(-1, 0);
      else if (x < 96) wasteladMovePlayer(0, -1);
      else if (x < 142) wasteladMovePlayer(0, 1);
      else if (x < 188) wasteladMovePlayer(1, 0);
      else wasteladUseStimpak();
    } else {
      if (x < 62) wasteladCombatAction(0);
      else if (x < 120) wasteladCombatAction(1);
      else if (x < 178) wasteladCombatAction(2);
      else wasteladCombatAction(3);
    }
    renderCurrentScreen();
  }
}

#endif // APP_WASTELAD_H
