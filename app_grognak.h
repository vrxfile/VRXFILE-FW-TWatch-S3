#pragma once
// ============================================================================
// GROGNAK & THE RUBY RUINS APP MODULE (FALLOUT 76 PIP-BOY HOLOTAPE EDITION)
// Extracted into app_grognak.h (100% pure ASCII)
// ============================================================================

#define GRG_COLS             13
#define GRG_ROWS             7
#define GRG_TILE_SIZE        16
#define GRG_MAP_X            16
#define GRG_MAP_Y            58
#define GRG_FIELD_X          6
#define GRG_FIELD_Y          48
#define GRG_FIELD_W          228
#define GRG_FIELD_H          138

#define GRG_TILE_EMPTY       0
#define GRG_TILE_WALL        1
#define GRG_TILE_LAVA        2
#define GRG_TILE_CHEST       3
#define GRG_TILE_SHRINE      4
#define GRG_TILE_STAIRS      5

#define GRG_MAX_ENEMIES      5
#define GRG_ENEMY_GOBLIN     0
#define GRG_ENEMY_SKELETON   1
#define GRG_ENEMY_DRAGON     2

#define GRG_TICK_MS          160

// Authentic Fallout Pip-Boy phosphor-green CRT palette + Ruby accent (RGB565)
#define GRG_COL_BG           0x0101
#define GRG_COL_PANEL        0x0182
#define GRG_COL_GRID         0x0263
#define GRG_COL_DIM          0x0384
#define GRG_COL_MID          0x1E27
#define GRG_COL_BRIGHT       0x4FE8
#define GRG_COL_AMBER        0xFD20
#define GRG_COL_RUBY         0xFB2C
#define GRG_COL_WHITE        0xFFFF

struct GrgEnemy {
  bool alive;
  uint8_t type; // 0=Goblin, 1=Skeleton, 2=Ruby Dragon
  int8_t x;
  int8_t y;
  int16_t hp;
  int16_t maxHp;
  int16_t atk;
  uint8_t moveCd;
  bool inhaling; // Ruby Dragon fire breath telegraph
};

static uint8_t grgMap[GRG_ROWS][GRG_COLS];
static GrgEnemy grgEnemies[GRG_MAX_ENEMIES];

static int8_t grgPlayerX = 1;
static int8_t grgPlayerY = 3;
static int16_t grgHp = 28;
static int16_t grgMaxHp = 28;
static int16_t grgAtk = 6;
static uint16_t grgXp = 0;
static uint16_t grgXpNext = 22;
static uint8_t grgLevel = 1;
static uint8_t grgFloor = 1;
static uint8_t grgPotions = 2;
static uint32_t grgRubies = 0;
static uint32_t grgBestRubies = 0;

static bool grgInCombat = false;
static int8_t grgCombatIdx = -1;
static uint8_t grgRage = 2; // 0..2; at 2, CLEAVE heavy strike is ready
static uint8_t grgFlashTicks = 0;
static bool grgFlashEnemy = false;
static uint32_t grgTickCount = 0;
static char grgLogLine[34] = "FLOOR 1: SLAY GUARDIANS";

bool grgPaused = false;
bool grgGameOver = false;
unsigned long grgLastTickMs = 0;

static const char* GRG_MAPS[4][GRG_ROWS] = {
  {
    "#############",
    "#..T..#....E#",
    "#.##..L..##.#",
    "#...........#",
    "#.##..L..##.#",
    "#..H..#..T..#",
    "#############"
  },
  {
    "#############",
    "#T..#..T.#.E#",
    "#..##.##.#..#",
    "#.....L.....#",
    "#.##.##..#..#",
    "#..H....T...#",
    "#############"
  },
  {
    "#############",
    "#..T.#...#.E#",
    "#.#..#.L.#..#",
    "#....#...#..#",
    "#.#..L...#..#",
    "#..H..T.....#",
    "#############"
  },
  {
    "#############",
    "#..T..L..T.E#",
    "#.###.#.###.#",
    "#.....#.....#",
    "#.#.L.#.L.#.#",
    "#H....T.....#",
    "#############"
  }
};

static const char* grgEnemyName(uint8_t type) {
  if (type == GRG_ENEMY_GOBLIN) return "GOBLIN";
  if (type == GRG_ENEMY_SKELETON) return "SKELETON";
  return "RUBY DRAGON";
}

static uint8_t grgAliveEnemyCount() {
  uint8_t cnt = 0;
  for (uint8_t i = 0; i < GRG_MAX_ENEMIES; i++) {
    if (grgEnemies[i].alive) cnt++;
  }
  return cnt;
}

static bool grgIsWalkable(int8_t x, int8_t y) {
  if (x < 0 || x >= GRG_COLS || y < 0 || y >= GRG_ROWS) return false;
  uint8_t t = grgMap[y][x];
  return (t != GRG_TILE_WALL && t != GRG_TILE_LAVA);
}

static int8_t grgFindEnemyAt(int8_t x, int8_t y) {
  for (uint8_t i = 0; i < GRG_MAX_ENEMIES; i++) {
    if (grgEnemies[i].alive && grgEnemies[i].x == x && grgEnemies[i].y == y) {
      return (int8_t)i;
    }
  }
  return -1;
}

static void grgLoadFloor(uint8_t floorNum) {
  uint8_t mIdx = (uint8_t)((floorNum - 1) % 4);
  for (uint8_t r = 0; r < GRG_ROWS; r++) {
    for (uint8_t c = 0; c < GRG_COLS; c++) {
      char ch = GRG_MAPS[mIdx][r][c];
      uint8_t t = GRG_TILE_EMPTY;
      if (ch == '#') t = GRG_TILE_WALL;
      else if (ch == 'L') t = GRG_TILE_LAVA;
      else if (ch == 'T') t = GRG_TILE_CHEST;
      else if (ch == 'H') t = GRG_TILE_SHRINE;
      else if (ch == 'E') t = GRG_TILE_STAIRS;
      grgMap[r][c] = t;
    }
  }

  grgPlayerX = 1;
  grgPlayerY = 3;
  grgInCombat = false;
  grgCombatIdx = -1;

  static const int8_t SPAWN_X[4] = { 5, 8, 10, 10 };
  static const int8_t SPAWN_Y[4] = { 1, 5, 3, 1 };
  uint8_t count = (floorNum == 1) ? 3 : 4;
  if (count > GRG_MAX_ENEMIES) count = GRG_MAX_ENEMIES;

  for (uint8_t i = 0; i < GRG_MAX_ENEMIES; i++) {
    if (i >= count) {
      grgEnemies[i].alive = false;
      continue;
    }
    uint8_t eType = (i == count - 1) ? GRG_ENEMY_DRAGON
                  : ((i >= 1) ? GRG_ENEMY_SKELETON : GRG_ENEMY_GOBLIN);
    int16_t baseHp = (eType == GRG_ENEMY_GOBLIN) ? 11 : ((eType == GRG_ENEMY_SKELETON) ? 18 : 28);
    int16_t baseAtk = (eType == GRG_ENEMY_GOBLIN) ? 3 : ((eType == GRG_ENEMY_SKELETON) ? 5 : 7);
    int16_t maxHp = (int16_t)(baseHp + (floorNum - 1) * 4);
    grgEnemies[i].alive = true;
    grgEnemies[i].type = eType;
    grgEnemies[i].x = SPAWN_X[i];
    grgEnemies[i].y = SPAWN_Y[i];
    grgEnemies[i].hp = maxHp;
    grgEnemies[i].maxHp = maxHp;
    grgEnemies[i].atk = (int16_t)(baseAtk + ((floorNum - 1) / 2));
    grgEnemies[i].moveCd = (uint8_t)(5 + i * 2);
    grgEnemies[i].inhaling = false;
  }

  snprintf(grgLogLine, sizeof(grgLogLine), "FLOOR %u: SLAY GUARDIANS", (unsigned)floorNum);
}

void grognakResetGame() {
  stopGameSfx();
  grgHp = 28;
  grgMaxHp = 28;
  grgAtk = 6;
  grgXp = 0;
  grgXpNext = 22;
  grgLevel = 1;
  grgFloor = 1;
  grgPotions = 2;
  grgRubies = 0;
  grgRage = 2;
  grgFlashTicks = 0;
  grgFlashEnemy = false;
  grgTickCount = 0;
  grgPaused = false;
  grgGameOver = false;
  grgLoadFloor(1);
  grgLastTickMs = millis();
}

static void grgCheckLevelUp() {
  while (grgXp >= grgXpNext) {
    grgXp = (uint16_t)(grgXp - grgXpNext);
    grgLevel++;
    grgXpNext = (uint16_t)(grgXpNext + 16);
    grgMaxHp = (int16_t)(grgMaxHp + 6);
    grgHp = grgMaxHp;
    grgAtk = (int16_t)(grgAtk + 2);
    grgRubies += 120;
    if (grgRubies > grgBestRubies) grgBestRubies = grgRubies;
    snprintf(grgLogLine, sizeof(grgLogLine), "LEVEL UP! LVL %u AXE+%d", (unsigned)grgLevel, (int)grgAtk);
    playGameSfx(SFX_GRG_LEVELUP);
  }
}

static void grgStartCombat(int8_t idx) {
  if (idx < 0 || idx >= GRG_MAX_ENEMIES || !grgEnemies[idx].alive) return;
  grgInCombat = true;
  grgCombatIdx = idx;
  grgEnemies[idx].inhaling = false;
  snprintf(grgLogLine, sizeof(grgLogLine), "%s AMBUSH!", grgEnemyName(grgEnemies[idx].type));
  playGameSfx(SFX_GRG_ATTACK);
}

static bool grgUsePotion() {
  if (grgPotions == 0) {
    snprintf(grgLogLine, sizeof(grgLogLine), "NO ELIXIRS LEFT!");
    return false;
  }
  if (grgHp >= grgMaxHp) {
    snprintf(grgLogLine, sizeof(grgLogLine), "HP ALREADY FULL!");
    return false;
  }
  grgPotions--;
  int16_t heal = (int16_t)(grgMaxHp / 2 + 5);
  grgHp = (int16_t)(grgHp + heal);
  if (grgHp > grgMaxHp) grgHp = grgMaxHp;
  snprintf(grgLogLine, sizeof(grgLogLine), "ELIXIR DRUNK: +%d HP", (int)heal);
  playGameSfx(SFX_GRG_LOOT);
  return true;
}

static void grgEnemyCounterAttack() {
  if (!grgInCombat || grgCombatIdx < 0 || grgCombatIdx >= GRG_MAX_ENEMIES) return;
  GrgEnemy &e = grgEnemies[grgCombatIdx];
  if (!e.alive) return;

  if (e.type == GRG_ENEMY_DRAGON && !e.inhaling && (esp_random() % 3) == 0) {
    e.inhaling = true;
    snprintf(grgLogLine, sizeof(grgLogLine), "DRAGON INHALES FIRE!");
    return;
  }

  int16_t dmg = e.atk;
  if (e.inhaling) {
    dmg = (int16_t)(dmg + 4);
    e.inhaling = false;
  }
  if (dmg < 1) dmg = 1;
  grgHp = (int16_t)(grgHp - dmg);
  grgFlashTicks = 3;
  grgFlashEnemy = false;

  if (grgHp <= 0) {
    grgHp = 0;
    grgGameOver = true;
    grgInCombat = false;
    snprintf(grgLogLine, sizeof(grgLogLine), "GROGNAK FELL IN RUINS");
    playGameSfx(SFX_GRG_GAMEOVER);
  } else {
    snprintf(grgLogLine, sizeof(grgLogLine), "%s HITS -%d HP!", grgEnemyName(e.type), (int)dmg);
    playGameSfx(SFX_GRG_HIT);
  }
}

static void grgMovePlayer(int8_t dx, int8_t dy) {
  if (grgPaused || grgGameOver || grgInCombat) return;
  int8_t nx = (int8_t)(grgPlayerX + dx);
  int8_t ny = (int8_t)(grgPlayerY + dy);
  if (!grgIsWalkable(nx, ny)) return;

  int8_t eIdx = grgFindEnemyAt(nx, ny);
  if (eIdx >= 0) {
    grgStartCombat(eIdx);
    return;
  }

  grgPlayerX = nx;
  grgPlayerY = ny;
  playGameSfx(SFX_GRG_STEP);

  uint8_t tile = grgMap[ny][nx];
  if (tile == GRG_TILE_CHEST) {
    grgMap[ny][nx] = GRG_TILE_EMPTY;
    grgRubies += 60;
    if (grgRubies > grgBestRubies) grgBestRubies = grgRubies;
    if ((esp_random() & 1) == 0 && grgPotions < 9) {
      grgPotions++;
      snprintf(grgLogLine, sizeof(grgLogLine), "CHEST: +60 RUBY & ELIXIR");
      playGameSfx(SFX_GRG_LOOT);
    } else {
      grgXp = (uint16_t)(grgXp + 10);
      snprintf(grgLogLine, sizeof(grgLogLine), "CHEST: +60 RUBY & +10 XP");
      playGameSfx(SFX_GRG_LOOT);
      grgCheckLevelUp();
    }
  } else if (tile == GRG_TILE_SHRINE) {
    grgRage = 2;
    if (grgHp < grgMaxHp) {
      grgHp = grgMaxHp;
      snprintf(grgLogLine, sizeof(grgLogLine), "RUBY SHRINE: HP FULL!");
      playGameSfx(SFX_GRG_LOOT);
    } else {
      snprintf(grgLogLine, sizeof(grgLogLine), "RUBY SHRINE: RAGE FULL");
    }
  } else if (tile == GRG_TILE_STAIRS) {
    uint8_t alive = grgAliveEnemyCount();
    if (alive > 0) {
      snprintf(grgLogLine, sizeof(grgLogLine), "SLAY %u FOES TO DESCEND", (unsigned)alive);
    } else {
      grgFloor++;
      grgRubies += 180;
      if (grgRubies > grgBestRubies) grgBestRubies = grgRubies;
      if (grgPotions < 9) grgPotions++;
      grgLoadFloor(grgFloor);
      playGameSfx(SFX_GRG_LEVELUP);
    }
  }
}

static void grgCombatAction(uint8_t act) {
  // 0=AXE, 1=CLV (Cleave), 2=POT, 3=FLEE
  if (grgPaused || grgGameOver || !grgInCombat || grgCombatIdx < 0) return;
  GrgEnemy &e = grgEnemies[grgCombatIdx];
  if (!e.alive) {
    grgInCombat = false;
    grgCombatIdx = -1;
    return;
  }

  if (act == 2) {
    if (grgUsePotion()) {
      grgEnemyCounterAttack();
    }
    return;
  }

  if (act == 3) {
    if (e.type == GRG_ENEMY_DRAGON && (esp_random() & 1) == 0) {
      snprintf(grgLogLine, sizeof(grgLogLine), "DRAGON BLOCKS ESCAPE!");
      grgEnemyCounterAttack();
      return;
    }
    grgInCombat = false;
    grgCombatIdx = -1;
    snprintf(grgLogLine, sizeof(grgLogLine), "FLED TO DUNGEON!");
    playGameSfx(SFX_GRG_STEP);
    return;
  }

  int16_t dmg = grgAtk;
  if (act == 1) {
    if (grgRage < 2) {
      snprintf(grgLogLine, sizeof(grgLogLine), "BUILD RAGE WITH AXE!");
      return;
    }
    grgRage = 0;
    dmg = (int16_t)(grgAtk * 2 + 3);
  } else {
    if (grgRage < 2) grgRage++;
    if ((esp_random() % 5) == 0) dmg = (int16_t)(dmg + 2);
  }

  e.hp = (int16_t)(e.hp - dmg);
  grgFlashTicks = 3;
  grgFlashEnemy = true;
  playGameSfx(SFX_GRG_ATTACK);

  if (e.hp <= 0) {
    e.hp = 0;
    e.alive = false;
    grgInCombat = false;
    grgCombatIdx = -1;
    uint16_t xpGain = (e.type == GRG_ENEMY_GOBLIN) ? 10 : ((e.type == GRG_ENEMY_SKELETON) ? 18 : 30);
    uint32_t rubyGain = (e.type == GRG_ENEMY_GOBLIN) ? 50 : ((e.type == GRG_ENEMY_SKELETON) ? 90 : 200);
    grgXp = (uint16_t)(grgXp + xpGain);
    grgRubies += rubyGain;
    if (grgRubies > grgBestRubies) grgBestRubies = grgRubies;
    if (e.type == GRG_ENEMY_DRAGON && grgPotions < 9) grgPotions++;
    snprintf(grgLogLine, sizeof(grgLogLine), "SLAIN! +%uXP +%lu RUBY",
             (unsigned)xpGain, (unsigned long)rubyGain);
    playGameSfx(SFX_GRG_LOOT);
    grgCheckLevelUp();
    return;
  }

  grgEnemyCounterAttack();
}

static void drawGrgEnemyPortrait(uint8_t type, int16_t cx, int16_t cy, bool flash) {
  uint16_t fg = flash ? GRG_COL_WHITE : GRG_COL_BRIGHT;
  uint16_t mid = flash ? GRG_COL_AMBER : GRG_COL_MID;

  if (type == GRG_ENEMY_GOBLIN) {
    // Pointy-eared Goblin scout with dagger
    canvas.fillTriangle(cx - 10, cy - 6, cx - 22, cy - 14, cx - 8, cy + 2, mid);
    canvas.fillTriangle(cx + 10, cy - 6, cx + 22, cy - 14, cx + 8, cy + 2, mid);
    canvas.fillRoundRect(cx - 12, cy - 12, 24, 20, 6, fg);
    canvas.fillRect(cx - 7, cy - 6, 4, 3, GRG_COL_BG);
    canvas.fillRect(cx + 3, cy - 6, 4, 3, GRG_COL_BG);
    canvas.fillRect(cx - 6, cy - 5, 2, 2, GRG_COL_RUBY);
    canvas.fillRect(cx + 4, cy - 5, 2, 2, GRG_COL_RUBY);
    canvas.drawFastHLine(cx - 5, cy + 2, 10, GRG_COL_BG);
    canvas.drawPixel(cx - 3, cy + 3, GRG_COL_WHITE);
    canvas.drawPixel(cx + 3, cy + 3, GRG_COL_WHITE);
    // Dagger
    canvas.drawLine(cx + 15, cy + 12, cx + 25, cy - 2, GRG_COL_AMBER);
    canvas.drawLine(cx + 13, cy + 6, cx + 21, cy + 10, GRG_COL_AMBER);
  } else if (type == GRG_ENEMY_SKELETON) {
    // Skeleton warrior skull + ribcage + round shield
    canvas.fillCircle(cx, cy - 10, 10, fg);
    canvas.fillRect(cx - 6, cy - 3, 12, 6, fg);
    canvas.fillRect(cx - 5, cy - 13, 3, 4, GRG_COL_BG);
    canvas.fillRect(cx + 2, cy - 13, 3, 4, GRG_COL_BG);
    canvas.fillRect(cx - 1, cy - 8, 2, 3, GRG_COL_BG);
    canvas.drawFastHLine(cx - 4, cy, 8, GRG_COL_BG);
    // Ribcage
    canvas.drawFastVLine(cx, cy + 4, 14, mid);
    canvas.drawFastHLine(cx - 8, cy + 7, 16, fg);
    canvas.drawFastHLine(cx - 7, cy + 11, 14, fg);
    canvas.drawFastHLine(cx - 5, cy + 15, 10, fg);
    // Shield
    canvas.drawCircle(cx - 18, cy + 8, 8, GRG_COL_AMBER);
    canvas.fillCircle(cx - 18, cy + 8, 3, GRG_COL_RUBY);
  } else {
    // Ruby Dragon boss (wings, twin horns, snout, glowing ruby core)
    canvas.fillTriangle(cx - 12, cy - 2, cx - 32, cy - 18, cx - 22, cy + 12, mid);
    canvas.fillTriangle(cx + 12, cy - 2, cx + 32, cy - 18, cx + 22, cy + 12, mid);
    canvas.fillTriangle(cx - 8, cy - 14, cx - 16, cy - 26, cx - 3, cy - 18, GRG_COL_AMBER);
    canvas.fillTriangle(cx + 8, cy - 14, cx + 16, cy - 26, cx + 3, cy - 18, GRG_COL_AMBER);
    canvas.fillRoundRect(cx - 12, cy - 18, 24, 18, 5, fg);
    canvas.fillRect(cx - 7, cy - 12, 4, 3, GRG_COL_BG);
    canvas.fillRect(cx + 3, cy - 12, 4, 3, GRG_COL_BG);
    canvas.fillRect(cx - 6, cy - 11, 2, 2, GRG_COL_RUBY);
    canvas.fillRect(cx + 4, cy - 11, 2, 2, GRG_COL_RUBY);
    canvas.fillRoundRect(cx - 14, cy + 1, 28, 17, 5, mid);
    canvas.fillTriangle(cx, cy + 3, cx - 5, cy + 10, cx + 5, cy + 10, GRG_COL_RUBY);
    canvas.fillTriangle(cx, cy + 16, cx - 5, cy + 10, cx + 5, cy + 10, GRG_COL_RUBY);
  }
}

void drawGrognakScreen() {
  canvas.fillScreen(GRG_COL_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right RST button
  canvas.fillRoundRect(198, 3, 38, 22, 5, GRG_COL_PANEL);
  canvas.drawRoundRect(198, 3, 38, 22, 5, GRG_COL_MID);
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(middle_center);
  canvas.setTextColor(GRG_COL_BRIGHT, GRG_COL_PANEL);
  canvas.drawString("RST", 217, 14);

  // HUD strip
  canvas.fillRoundRect(6, 30, 228, 15, 4, GRG_COL_PANEL);
  canvas.drawRoundRect(6, 30, 228, 15, 4, GRG_COL_MID);
  char hudBuf[48];
  snprintf(hudBuf, sizeof(hudBuf), "HP:%d/%d L%u F%u P:%u R:%lu",
           (int)grgHp, (int)grgMaxHp, (unsigned)grgLevel, (unsigned)grgFloor,
           (unsigned)grgPotions, (unsigned long)grgRubies);
  canvas.setTextColor((grgHp <= grgMaxHp / 3) ? GRG_COL_RUBY : GRG_COL_BRIGHT, GRG_COL_PANEL);
  canvas.drawString(hudBuf, 120, 38);

  // CRT playfield
  uint16_t borderCol = (grgFlashTicks > 0 && !grgFlashEnemy) ? GRG_COL_RUBY : GRG_COL_MID;
  canvas.fillRect(GRG_FIELD_X, GRG_FIELD_Y, GRG_FIELD_W, GRG_FIELD_H, GRG_COL_BG);
  for (int16_t sy = GRG_FIELD_Y + 2; sy < GRG_FIELD_Y + GRG_FIELD_H; sy += 4) {
    canvas.drawFastHLine(GRG_FIELD_X + 1, sy, GRG_FIELD_W - 2, GRG_COL_GRID);
  }
  canvas.drawRect(GRG_FIELD_X, GRG_FIELD_Y, GRG_FIELD_W, GRG_FIELD_H, borderCol);

  if (!grgInCombat) {
    // Overworld Ruby Ruins dungeon map (13x7 tiles)
    uint8_t aliveFoes = grgAliveEnemyCount();
    for (uint8_t r = 0; r < GRG_ROWS; r++) {
      for (uint8_t c = 0; c < GRG_COLS; c++) {
        int16_t tx = GRG_MAP_X + c * GRG_TILE_SIZE;
        int16_t ty = GRG_MAP_Y + r * GRG_TILE_SIZE;
        uint8_t t = grgMap[r][c];
        if (t == GRG_TILE_WALL) {
          canvas.fillRect(tx + 1, ty + 1, GRG_TILE_SIZE - 2, GRG_TILE_SIZE - 2, GRG_COL_DIM);
          canvas.drawRect(tx + 1, ty + 1, GRG_TILE_SIZE - 2, GRG_TILE_SIZE - 2, GRG_COL_MID);
        } else if (t == GRG_TILE_LAVA) {
          canvas.fillRect(tx + 2, ty + 2, GRG_TILE_SIZE - 4, GRG_TILE_SIZE - 4, 0x3804);
          canvas.drawPixel(tx + 5, ty + 6, GRG_COL_RUBY);
          canvas.drawPixel(tx + 10, ty + 10, GRG_COL_AMBER);
        } else if (t == GRG_TILE_CHEST) {
          canvas.drawRect(tx + 3, ty + 4, 10, 8, GRG_COL_AMBER);
          canvas.drawFastHLine(tx + 3, ty + 7, 10, GRG_COL_AMBER);
          canvas.fillRect(tx + 7, ty + 6, 2, 3, GRG_COL_RUBY);
        } else if (t == GRG_TILE_SHRINE) {
          // Glowing Ruby Shrine diamond
          canvas.fillTriangle(tx + 8, ty + 2, tx + 3, ty + 8, tx + 13, ty + 8, GRG_COL_RUBY);
          canvas.fillTriangle(tx + 8, ty + 14, tx + 3, ty + 8, tx + 13, ty + 8, GRG_COL_AMBER);
        } else if (t == GRG_TILE_STAIRS) {
          uint16_t ec = (aliveFoes == 0) ? GRG_COL_BRIGHT : GRG_COL_DIM;
          canvas.drawRect(tx + 2, ty + 2, 12, 12, ec);
          canvas.drawFastHLine(tx + 4, ty + 5, 8, ec);
          canvas.drawFastHLine(tx + 4, ty + 8, 6, ec);
          canvas.drawFastHLine(tx + 4, ty + 11, 4, ec);
        }
      }
    }

    // Monsters on dungeon map
    for (uint8_t i = 0; i < GRG_MAX_ENEMIES; i++) {
      if (!grgEnemies[i].alive) continue;
      int16_t ex = GRG_MAP_X + grgEnemies[i].x * GRG_TILE_SIZE + 8;
      int16_t ey = GRG_MAP_Y + grgEnemies[i].y * GRG_TILE_SIZE + 8;
      if (grgEnemies[i].type == GRG_ENEMY_GOBLIN) {
        canvas.fillCircle(ex, ey, 4, GRG_COL_BRIGHT);
        canvas.drawPixel(ex - 5, ey - 2, GRG_COL_BRIGHT);
        canvas.drawPixel(ex + 5, ey - 2, GRG_COL_BRIGHT);
      } else if (grgEnemies[i].type == GRG_ENEMY_SKELETON) {
        canvas.fillCircle(ex, ey - 2, 4, GRG_COL_AMBER);
        canvas.fillRect(ex - 2, ey + 2, 5, 4, GRG_COL_AMBER);
      } else {
        canvas.fillRoundRect(ex - 5, ey - 4, 10, 9, 2, GRG_COL_RUBY);
        canvas.drawLine(ex - 6, ey - 6, ex - 2, ey - 3, GRG_COL_AMBER);
        canvas.drawLine(ex + 6, ey - 6, ex + 2, ey - 3, GRG_COL_AMBER);
      }
    }

    // Grognak hero (horned barbarian + battle axe)
    int16_t px = GRG_MAP_X + grgPlayerX * GRG_TILE_SIZE + 8;
    int16_t py = GRG_MAP_Y + grgPlayerY * GRG_TILE_SIZE + 8;
    canvas.fillCircle(px, py - 3, 3, GRG_COL_BRIGHT);
    canvas.drawPixel(px - 3, py - 6, GRG_COL_AMBER);
    canvas.drawPixel(px + 3, py - 6, GRG_COL_AMBER);
    canvas.fillRect(px - 3, py, 6, 6, GRG_COL_BRIGHT);
    canvas.drawLine(px + 4, py - 4, px + 4, py + 5, GRG_COL_AMBER);
    canvas.fillRect(px + 5, py - 4, 2, 4, GRG_COL_RUBY);

    // Status strip
    canvas.fillRect(GRG_FIELD_X + 2, 171, GRG_FIELD_W - 4, 13, GRG_COL_PANEL);
    canvas.setTextColor(GRG_COL_BRIGHT, GRG_COL_PANEL);
    canvas.drawString(grgLogLine, 120, 178);

    // Bottom D-pad + POT button
    const char* btns[5] = { "<", "^", "v", ">", "POT" };
    for (uint8_t b = 0; b < 5; b++) {
      int16_t bx = 6 + b * 46;
      int16_t bw = (b == 4) ? 44 : 42;
      uint16_t bc = (b == 4) ? GRG_COL_AMBER : GRG_COL_MID;
      uint16_t tc = (b == 4) ? GRG_COL_AMBER : GRG_COL_BRIGHT;
      canvas.fillRoundRect(bx, 192, bw, 42, 7, GRG_COL_PANEL);
      canvas.drawRoundRect(bx, 192, bw, 42, 7, bc);
      if (b == 4) {
        canvas.setFont(&fonts::Font0);
      } else {
        canvas.setFont(&fonts::Font2);
      }
      canvas.setTextColor(tc, GRG_COL_PANEL);
      canvas.drawString(btns[b], bx + bw / 2, 213);
    }
  } else {
    // Turn-based Ruby Ruins RPG combat arena
    GrgEnemy &e = grgEnemies[grgCombatIdx];
    canvas.setFont(&fonts::Font2);
    canvas.setTextDatum(middle_left);
    canvas.setTextColor(GRG_COL_BRIGHT, GRG_COL_BG);
    canvas.drawString(grgEnemyName(e.type), 14, 59);

    char ehpBuf[20];
    snprintf(ehpBuf, sizeof(ehpBuf), "HP %d/%d", (int)e.hp, (int)e.maxHp);
    canvas.setFont(&fonts::Font0);
    canvas.setTextDatum(middle_right);
    canvas.setTextColor(GRG_COL_AMBER, GRG_COL_BG);
    canvas.drawString(ehpBuf, 226, 59);

    // Enemy HP bar
    canvas.drawRect(14, 69, 212, 9, GRG_COL_MID);
    int16_t fillW = (e.maxHp > 0) ? (int16_t)((int32_t)e.hp * 210 / e.maxHp) : 0;
    if (fillW < 0) fillW = 0;
    if (fillW > 210) fillW = 210;
    uint16_t barCol = (e.hp <= e.maxHp / 3) ? GRG_COL_RUBY : GRG_COL_BRIGHT;
    if (fillW > 0) canvas.fillRect(15, 70, fillW, 7, barCol);

    // Monster portrait
    drawGrgEnemyPortrait(e.type, 120, 114, grgFlashTicks > 0 && grgFlashEnemy);

    // Grognak stats line
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    char statBuf[40];
    if (grgRage >= 2) {
      snprintf(statBuf, sizeof(statBuf), "AXE:%d   CLEAVE:READY", (int)grgAtk);
    } else {
      snprintf(statBuf, sizeof(statBuf), "AXE:%d   RAGE:%u/2", (int)grgAtk, (unsigned)grgRage);
    }
    canvas.setTextColor((grgRage >= 2) ? GRG_COL_AMBER : GRG_COL_BRIGHT, GRG_COL_BG);
    canvas.drawString(statBuf, 120, 154);

    // Combat log strip
    canvas.fillRect(GRG_FIELD_X + 2, 169, GRG_FIELD_W - 4, 15, GRG_COL_PANEL);
    canvas.setTextColor(GRG_COL_BRIGHT, GRG_COL_PANEL);
    canvas.drawString(grgLogLine, 120, 177);

    // Combat action buttons (AXE, CLV, POT, FLEE)
    const char* cBtns[4] = { "AXE", "CLV", "POT", "FLEE" };
    for (uint8_t b = 0; b < 4; b++) {
      int16_t bx = 6 + b * 58;
      int16_t bw = 54;
      bool clvReady = (b == 1 && grgRage >= 2);
      uint16_t bc = clvReady ? GRG_COL_AMBER : GRG_COL_MID;
      uint16_t tc = clvReady ? GRG_COL_AMBER : GRG_COL_BRIGHT;
      canvas.fillRoundRect(bx, 192, bw, 42, 7, GRG_COL_PANEL);
      canvas.drawRoundRect(bx, 192, bw, 42, 7, bc);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(tc, GRG_COL_PANEL);
      canvas.drawString(cBtns[b], bx + bw / 2, 213);
    }
  }

  if (grgPaused && !grgGameOver) {
    canvas.fillRoundRect(58, 96, 124, 42, 8, GRG_COL_PANEL);
    canvas.drawRoundRect(58, 96, 124, 42, 8, GRG_COL_AMBER);
    canvas.setFont(&fonts::Font2);
    canvas.setTextDatum(middle_center);
    canvas.setTextColor(GRG_COL_AMBER, GRG_COL_PANEL);
    canvas.drawString("PAUSED", 120, 117);
  }

  if (grgGameOver) {
    canvas.fillRoundRect(34, 80, 172, 98, 9, GRG_COL_PANEL);
    canvas.drawRoundRect(34, 80, 172, 98, 9, GRG_COL_RUBY);
    canvas.setFont(&fonts::Font2);
    canvas.setTextDatum(middle_center);
    canvas.setTextColor(GRG_COL_RUBY, GRG_COL_PANEL);
    canvas.drawString("GROGNAK FALLEN", 120, 98);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(GRG_COL_BRIGHT, GRG_COL_PANEL);
    char sBuf[40];
    snprintf(sBuf, sizeof(sBuf), "RUBY:%lu  BEST:%lu",
             (unsigned long)grgRubies, (unsigned long)grgBestRubies);
    canvas.drawString(sBuf, 120, 118);
    snprintf(sBuf, sizeof(sBuf), "FLOOR:%u  LVL:%u", (unsigned)grgFloor, (unsigned)grgLevel);
    canvas.drawString(sBuf, 120, 130);

    canvas.fillRoundRect(68, 144, 104, 24, 6, GRG_COL_MID);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(GRG_COL_BG, GRG_COL_MID);
    canvas.drawString("RETRY", 120, 156);
  }

}

void updateGrognak() {
  if (grgPaused || grgGameOver) return;
  unsigned long now = millis();
  if (now - grgLastTickMs < GRG_TICK_MS) return;
  grgLastTickMs = now;
  grgTickCount++;

  bool dirty = false;
  if (grgFlashTicks > 0) {
    grgFlashTicks--;
    dirty = true;
  }

  if (!grgInCombat) {
    static const int8_t DX[4] = { 1, -1, 0, 0 };
    static const int8_t DY[4] = { 0, 0, 1, -1 };
    for (uint8_t i = 0; i < GRG_MAX_ENEMIES; i++) {
      GrgEnemy &e = grgEnemies[i];
      if (!e.alive) continue;
      if (e.moveCd > 0) {
        e.moveCd--;
        continue;
      }
      int8_t ddx = (int8_t)(grgPlayerX - e.x);
      int8_t ddy = (int8_t)(grgPlayerY - e.y);
      int8_t dist = (int8_t)(abs(ddx) + abs(ddy));
      int8_t nx = e.x;
      int8_t ny = e.y;

      if (e.type == GRG_ENEMY_GOBLIN) {
        uint8_t dir = (uint8_t)(esp_random() & 3);
        nx = (int8_t)(e.x + DX[dir]);
        ny = (int8_t)(e.y + DY[dir]);
        e.moveCd = 6;
      } else if (e.type == GRG_ENEMY_SKELETON) {
        if (dist <= 4) {
          if (abs(ddx) >= abs(ddy)) nx = (int8_t)(e.x + ((ddx > 0) ? 1 : -1));
          else ny = (int8_t)(e.y + ((ddy > 0) ? 1 : -1));
        } else {
          uint8_t dir = (uint8_t)(esp_random() & 3);
          nx = (int8_t)(e.x + DX[dir]);
          ny = (int8_t)(e.y + DY[dir]);
        }
        e.moveCd = 8;
      } else {
        if (dist <= 3) {
          if (abs(ddx) >= abs(ddy)) nx = (int8_t)(e.x + ((ddx > 0) ? 1 : -1));
          else ny = (int8_t)(e.y + ((ddy > 0) ? 1 : -1));
        } else {
          ny = (int8_t)(e.y + ((e.y <= 2) ? 1 : -1));
        }
        e.moveCd = 10;
      }

      if (nx == grgPlayerX && ny == grgPlayerY) {
        grgStartCombat((int8_t)i);
        dirty = true;
        break;
      }
      if (grgIsWalkable(nx, ny) && grgMap[ny][nx] != GRG_TILE_STAIRS && grgFindEnemyAt(nx, ny) < 0) {
        e.x = nx;
        e.y = ny;
        dirty = true;
      }
    }
  }

  if (dirty) {
    renderCurrentScreen();
  }
}

void handleGrognakScreenTap(int16_t x, int16_t y) {
  if (x <= 44 && y <= 34) {
    stopGameSfx();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  if (x >= 194 && y <= 34) {
    grognakResetGame();
    renderCurrentScreen();
    return;
  }
  if (grgGameOver) {
    if (x >= 50 && x <= 190 && y >= 130 && y <= 178) {
      grognakResetGame();
      renderCurrentScreen();
    }
    return;
  }
  if (y >= GRG_FIELD_Y && y <= GRG_FIELD_Y + GRG_FIELD_H) {
    if (grgPaused) {
      grgPaused = false;
      grgLastTickMs = millis();
      renderCurrentScreen();
      return;
    }
    if (!grgInCombat) {
      int16_t px = GRG_MAP_X + grgPlayerX * GRG_TILE_SIZE + 8;
      int16_t py = GRG_MAP_Y + grgPlayerY * GRG_TILE_SIZE + 8;
      int16_t ddx = (int16_t)(x - px);
      int16_t ddy = (int16_t)(y - py);
      if (abs(ddx) <= 10 && abs(ddy) <= 10) {
        grgPaused = !grgPaused;
        grgLastTickMs = millis();
      } else if (abs(ddx) >= abs(ddy)) {
        grgMovePlayer((ddx > 0) ? 1 : -1, 0);
      } else {
        grgMovePlayer(0, (ddy > 0) ? 1 : -1);
      }
      renderCurrentScreen();
    }
    return;
  }
  if (y >= 190) {
    if (grgPaused) {
      grgPaused = false;
      grgLastTickMs = millis();
      renderCurrentScreen();
      return;
    }
    if (!grgInCombat) {
      if (x < 50) grgMovePlayer(-1, 0);
      else if (x < 96) grgMovePlayer(0, -1);
      else if (x < 142) grgMovePlayer(0, 1);
      else if (x < 188) grgMovePlayer(1, 0);
      else grgUsePotion();
    } else {
      if (x < 62) grgCombatAction(0);
      else if (x < 120) grgCombatAction(1);
      else if (x < 178) grgCombatAction(2);
      else grgCombatAction(3);
    }
    renderCurrentScreen();
  }
}
