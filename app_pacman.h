#ifndef APP_PACMAN_H
#define APP_PACMAN_H

// ============================================================================
// PAC-MAN MODULE (15x15 MAZE, 4 GHOSTS, POWER PELLETS, SCORE & TOUCH UI)
// Modeled after app_tetris.h for LILYGO T-Watch S3 Plus (240x240)
// ============================================================================

#define PAC_COLS       15
#define PAC_ROWS       15
#define PAC_GHOSTS     4

// Cell types
#define PAC_CELL_EMPTY  0
#define PAC_CELL_WALL   1
#define PAC_CELL_DOT    2
#define PAC_CELL_POWER  3
#define PAC_CELL_GATE   4

// Directions: 0=Right, 1=Down, 2=Left, 3=Up
static const int8_t PAC_DX[4] = { 1, 0, -1,  0 };
static const int8_t PAC_DY[4] = { 0, 1,  0, -1 };

// Classic 15x15 symmetrical arcade maze
// '#' = wall, '.' = pellet, 'o' = power pellet, '-' = ghost house gate, ' ' = open
static const char* PAC_MAZE_TEMPLATE[PAC_ROWS] = {
  "###############",
  "#o.....#.....o#",
  "#.###.#.#.###.#",
  "#.............#",
  "#.###.###.###.#",
  "#.....#.#.....#",
  "###.#.#-#.#.###",
  "   .#.   .#.   ",
  "###.#.###.#.###",
  "#.............#",
  "#.###.#.#.###.#",
  "#...#.#.#.#...#",
  "###.#.....#.###",
  "#o...........o#",
  "###############"
};

struct PacGhost {
  int8_t  x;
  int8_t  y;
  int8_t  dir;
  int8_t  homeX;
  int8_t  homeY;
  uint16_t color;
  bool    inHouse;
  uint8_t releaseDelay;
};

static uint8_t  pacGrid[PAC_ROWS][PAC_COLS];
static int8_t   pacX = 7;
static int8_t   pacY = 11;
static int8_t   pacDir = 0;
static int8_t   pacNextDir = 0;
static bool     pacMouthOpen = true;
static uint32_t pacScore = 0;
static uint32_t pacBestScore = 0;
static uint16_t pacDotsLeft = 0;
static uint8_t  pacLevel = 1;
static uint8_t  pacLives = 3;
static uint16_t pacFrightTicks = 0;
static uint8_t  pacEatCombo = 0;
static uint16_t pacTickCount = 0;
static bool     pacPaused = false;
static bool     pacGameOver = false;
static uint32_t lastPacTickMs = 0;
static PacGhost pacGhosts[PAC_GHOSTS];

static uint32_t pacmanTickIntervalMs() {
  int32_t ms = 225 - (int32_t)(pacLevel - 1) * 16;
  return (uint32_t)((ms < 120) ? 120 : ms);
}

static bool pacmanCellWalkableForPac(int8_t x, int8_t y) {
  if (y == 7 && (x < 0 || x >= PAC_COLS)) return true; // warp tunnel
  if (x < 0 || x >= PAC_COLS || y < 0 || y >= PAC_ROWS) return false;
  uint8_t cell = pacGrid[y][x];
  return (cell != PAC_CELL_WALL && cell != PAC_CELL_GATE);
}

static bool pacmanCellWalkableForGhost(int8_t x, int8_t y, bool canUseGate) {
  if (y == 7 && (x < 0 || x >= PAC_COLS)) return true;
  if (x < 0 || x >= PAC_COLS || y < 0 || y >= PAC_ROWS) return false;
  uint8_t cell = pacGrid[y][x];
  if (cell == PAC_CELL_WALL) return false;
  if (cell == PAC_CELL_GATE && !canUseGate) return false;
  return true;
}

static void pacmanResetActors() {
  pacX = 7;
  pacY = 12;
  pacDir = 0;
  pacNextDir = 0;
  pacMouthOpen = true;
  pacFrightTicks = 0;
  pacEatCombo = 0;
  pacTickCount = 0;

  // 4 ghosts: Blinky (red), Pinky (pink), Inky (cyan), Clyde (orange)
  static const int8_t GX[PAC_GHOSTS] = { 7, 6, 7, 8 };
  static const int8_t GY[PAC_GHOSTS] = { 5, 7, 7, 7 };
  static const uint16_t GCOL[PAC_GHOSTS] = { 0xF800, 0xFB56, 0x07FF, 0xFD20 };
  static const uint8_t GREL[PAC_GHOSTS] = { 0, 6, 14, 22 };
  for (uint8_t i = 0; i < PAC_GHOSTS; i++) {
    pacGhosts[i].x = GX[i];
    pacGhosts[i].y = GY[i];
    pacGhosts[i].homeX = (i == 0) ? 7 : GX[i];
    pacGhosts[i].homeY = 7;
    pacGhosts[i].dir = (i % 2 == 0) ? 2 : 0;
    pacGhosts[i].color = GCOL[i];
    pacGhosts[i].inHouse = (i > 0);
    pacGhosts[i].releaseDelay = GREL[i];
  }
}

static void pacmanLoadMaze() {
  pacDotsLeft = 0;
  for (int8_t r = 0; r < PAC_ROWS; r++) {
    for (int8_t c = 0; c < PAC_COLS; c++) {
      char ch = PAC_MAZE_TEMPLATE[r][c];
      if (ch == '#') {
        pacGrid[r][c] = PAC_CELL_WALL;
      } else if (ch == '.') {
        pacGrid[r][c] = PAC_CELL_DOT;
        pacDotsLeft++;
      } else if (ch == 'o') {
        pacGrid[r][c] = PAC_CELL_POWER;
        pacDotsLeft++;
      } else if (ch == '-') {
        pacGrid[r][c] = PAC_CELL_GATE;
      } else {
        pacGrid[r][c] = PAC_CELL_EMPTY;
      }
    }
  }
  // Clear starting cell under Pac-Man if it held a pellet
  if (pacGrid[12][7] == PAC_CELL_DOT) {
    pacGrid[12][7] = PAC_CELL_EMPTY;
    if (pacDotsLeft > 0) pacDotsLeft--;
  }
  pacmanResetActors();
}

void pacmanResetGame() {
  pacScore = 0;
  pacLevel = 1;
  pacLives = 3;
  pacPaused = false;
  pacGameOver = false;
  pacmanLoadMaze();
  lastPacTickMs = millis();
}

static void pacmanCheckCollisions() {
  for (uint8_t i = 0; i < PAC_GHOSTS; i++) {
    if (pacGhosts[i].x == pacX && pacGhosts[i].y == pacY) {
      if (pacFrightTicks > 0) {
        pacEatCombo++;
        uint32_t bonus = 200UL << (pacEatCombo > 4 ? 3 : (pacEatCombo - 1));
        pacScore += bonus;
        if (pacScore > pacBestScore) pacBestScore = pacScore;
        pacGhosts[i].x = pacGhosts[i].homeX;
        pacGhosts[i].y = pacGhosts[i].homeY;
        pacGhosts[i].inHouse = true;
        pacGhosts[i].releaseDelay = 8;
        playGameSfx(SFX_PAC_GHOST);
      } else {
        playGameSfx(SFX_PAC_DEATH);
        if (pacLives > 1) {
          pacLives--;
          pacmanResetActors();
        } else {
          pacLives = 0;
          pacGameOver = true;
        }
        return;
      }
    }
  }
}

static void pacmanMoveGhosts() {
  // Frightened ghosts move at half speed
  if (pacFrightTicks > 0 && (pacTickCount & 1) == 1) return;

  for (uint8_t i = 0; i < PAC_GHOSTS; i++) {
    PacGhost& g = pacGhosts[i];
    if (g.inHouse) {
      if (g.releaseDelay > 0) {
        g.releaseDelay--;
        continue;
      }
      // Step toward exit gate (7, 6) then out to (7, 5)
      if (g.x < 7) {
        g.x++;
      } else if (g.x > 7) {
        g.x--;
      } else if (g.y > 5) {
        g.y--;
      } else {
        g.inHouse = false;
        g.dir = (i & 1) ? 0 : 2;
      }
      continue;
    }

    int8_t oppDir = (int8_t)((g.dir + 2) & 3);
    int8_t targetX = pacX;
    int8_t targetY = pacY;
    if (i == 1) {
      // Pinky ambushes 3 cells ahead
      targetX = (int8_t)(pacX + PAC_DX[pacDir] * 3);
      targetY = (int8_t)(pacY + PAC_DY[pacDir] * 3);
    } else if (i == 2) {
      // Inky flanks opposite corner
      targetX = (int8_t)(pacX - PAC_DX[pacDir] * 2);
      targetY = (int8_t)(pacY - PAC_DY[pacDir] * 2);
    } else if (i == 3) {
      // Clyde scatters when close
      int16_t d = (int16_t)abs(g.x - pacX) + (int16_t)abs(g.y - pacY);
      if (d < 4) {
        targetX = 1;
        targetY = 13;
      }
    }

    int8_t bestDir = -1;
    int32_t bestScore = (pacFrightTicks > 0) ? -100000L : 100000L;
    uint8_t candCount = 0;
    int8_t cands[4];

    for (int8_t d = 0; d < 4; d++) {
      if (d == oppDir) continue;
      int8_t nx = (int8_t)(g.x + PAC_DX[d]);
      int8_t ny = (int8_t)(g.y + PAC_DY[d]);
      if (!pacmanCellWalkableForGhost(nx, ny, false)) continue;
      cands[candCount++] = d;
      if (nx < 0) nx = PAC_COLS - 1;
      if (nx >= PAC_COLS) nx = 0;
      int32_t dist2 = (int32_t)(nx - targetX) * (nx - targetX) + (int32_t)(ny - targetY) * (ny - targetY);
      if (pacFrightTicks > 0) {
        if (dist2 > bestScore) {
          bestScore = dist2;
          bestDir = d;
        }
      } else {
        if (dist2 < bestScore) {
          bestScore = dist2;
          bestDir = d;
        }
      }
    }

    // Add slight arcade unpredictability on Clyde or frightened mode
    if (candCount > 1 && (pacFrightTicks > 0 || (i == 3 && (pacTickCount % 5 == 0)))) {
      if ((esp_random() % 3) == 0) {
        bestDir = cands[esp_random() % candCount];
      }
    }
    if (bestDir < 0) {
      if (pacmanCellWalkableForGhost((int8_t)(g.x + PAC_DX[oppDir]), (int8_t)(g.y + PAC_DY[oppDir]), false)) {
        bestDir = oppDir;
      } else {
        continue;
      }
    }

    g.dir = bestDir;
    g.x = (int8_t)(g.x + PAC_DX[bestDir]);
    g.y = (int8_t)(g.y + PAC_DY[bestDir]);
    if (g.y == 7) {
      if (g.x < 0) g.x = PAC_COLS - 1;
      else if (g.x >= PAC_COLS) g.x = 0;
    }
  }
}

static void pacmanStepTick() {
  if (pacPaused || pacGameOver) return;
  pacTickCount++;
  pacMouthOpen = !pacMouthOpen;

  // Try queued turn first
  int8_t qx = (int8_t)(pacX + PAC_DX[pacNextDir]);
  int8_t qy = (int8_t)(pacY + PAC_DY[pacNextDir]);
  if (pacmanCellWalkableForPac(qx, qy)) {
    pacDir = pacNextDir;
  }

  // Advance Pac-Man
  int8_t nx = (int8_t)(pacX + PAC_DX[pacDir]);
  int8_t ny = (int8_t)(pacY + PAC_DY[pacDir]);
  if (pacmanCellWalkableForPac(nx, ny)) {
    if (ny == 7) {
      if (nx < 0) nx = PAC_COLS - 1;
      else if (nx >= PAC_COLS) nx = 0;
    }
    pacX = nx;
    pacY = ny;
  }

  // Eat pellet / power pellet
  uint8_t cell = pacGrid[pacY][pacX];
  if (cell == PAC_CELL_DOT) {
    pacGrid[pacY][pacX] = PAC_CELL_EMPTY;
    pacScore += 10;
    if (pacDotsLeft > 0) pacDotsLeft--;
    playGameSfx(SFX_PAC_DOT);
  } else if (cell == PAC_CELL_POWER) {
    pacGrid[pacY][pacX] = PAC_CELL_EMPTY;
    pacScore += 50;
    if (pacDotsLeft > 0) pacDotsLeft--;
    pacFrightTicks = (pacLevel <= 3) ? (uint16_t)(32 - pacLevel * 3) : 20;
    pacEatCombo = 0;
    playGameSfx(SFX_PAC_POWER);
  }
  if (pacScore > pacBestScore) pacBestScore = pacScore;

  // Check collision after Pac-Man move
  pacmanCheckCollisions();
  if (pacGameOver) return;

  // Level clear?
  if (pacDotsLeft == 0) {
    pacScore += 500UL;
    if (pacScore > pacBestScore) pacBestScore = pacScore;
    if (pacLevel < 99) pacLevel++;
    playGameSfx(SFX_PAC_WIN);
    pacmanLoadMaze();
    return;
  }

  // Move ghosts & re-check collisions
  pacmanMoveGhosts();
  pacmanCheckCollisions();

  if (pacFrightTicks > 0) pacFrightTicks--;
}

void updatePacmanGame() {
  if (pacPaused || pacGameOver) return;
  uint32_t now = millis();
  if (now - lastPacTickMs >= pacmanTickIntervalMs()) {
    lastPacTickMs = now;
    pacmanStepTick();
    renderCurrentScreen();
  }
}

static void drawPacmanSprite(int16_t cx, int16_t cy, int8_t dir, bool mouthOpen) {
  canvas.fillCircle(cx, cy, 4, 0xFFE0);
  if (!mouthOpen) return;
  // Carve mouth wedge facing dir
  if (dir == 0) {
    canvas.fillTriangle(cx, cy, cx + 5, cy - 3, cx + 5, cy + 3, 0x0000);
  } else if (dir == 2) {
    canvas.fillTriangle(cx, cy, cx - 5, cy - 3, cx - 5, cy + 3, 0x0000);
  } else if (dir == 3) {
    canvas.fillTriangle(cx, cy, cx - 3, cy - 5, cx + 3, cy - 5, 0x0000);
  } else {
    canvas.fillTriangle(cx, cy, cx - 3, cy + 5, cx + 3, cy + 5, 0x0000);
  }
}

static void drawPacGhostSprite(int16_t cx, int16_t cy, uint16_t bodyCol, bool frightened, bool blinkWhite) {
  uint16_t col = bodyCol;
  if (frightened) {
    col = blinkWhite ? 0xFFFF : 0x18DF;
  }
  canvas.fillCircle(cx, cy - 1, 4, col);
  canvas.fillRect(cx - 4, cy - 1, 9, 5, col);
  // Eyes
  if (frightened) {
    uint16_t eyeCol = blinkWhite ? 0xF800 : 0xFFE0;
    canvas.fillRect(cx - 2, cy - 2, 2, 2, eyeCol);
    canvas.fillRect(cx + 1, cy - 2, 2, 2, eyeCol);
    canvas.drawFastHLine(cx - 2, cy + 2, 5, eyeCol);
  } else {
    canvas.fillRect(cx - 3, cy - 2, 2, 2, 0xFFFF);
    canvas.fillRect(cx + 1, cy - 2, 2, 2, 0xFFFF);
    canvas.drawPixel(cx - 2, cy - 1, 0x001F);
    canvas.drawPixel(cx + 2, cy - 1, 0x001F);
  }
}

void drawPacmanScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right Restart button (exact Tetris coordinates)
  canvas.fillRoundRect(198, 4, 38, 22, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(198, 4, 38, 22, 5, COLOR_ACCENT);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString("RST", 217, 15);

  // 15x15 Maze viewport (bx=8, by=32, cs=10 -> 150x150 px, y=32..182)
  const int16_t bx = 8;
  const int16_t by = 32;
  const int16_t cs = 10;
  canvas.fillRect(bx - 1, by - 1, PAC_COLS * cs + 2, PAC_ROWS * cs + 2, 0x0000);
  canvas.drawRect(bx - 2, by - 2, PAC_COLS * cs + 4, PAC_ROWS * cs + 4, COLOR_HEX_BORDER);

  bool pulseOn = ((pacTickCount & 1) == 0);
  for (int8_t r = 0; r < PAC_ROWS; r++) {
    for (int8_t c = 0; c < PAC_COLS; c++) {
      int16_t px = bx + c * cs;
      int16_t py = by + r * cs;
      uint8_t cell = pacGrid[r][c];
      if (cell == PAC_CELL_WALL) {
        canvas.fillRect(px + 1, py + 1, cs - 2, cs - 2, 0x0846);
        canvas.drawRect(px + 1, py + 1, cs - 2, cs - 2, 0x19BF);
      } else if (cell == PAC_CELL_DOT) {
        canvas.fillRect(px + 4, py + 4, 2, 2, 0xFED6);
      } else if (cell == PAC_CELL_POWER) {
        canvas.fillCircle(px + 5, py + 5, pulseOn ? 3 : 2, 0xFDA0);
      } else if (cell == PAC_CELL_GATE) {
        canvas.fillRect(px, py + 4, cs, 2, 0xFB56);
      }
    }
  }

  // Draw Pac-Man
  drawPacmanSprite(bx + pacX * cs + 5, by + pacY * cs + 5, pacDir, pacMouthOpen);

  // Draw 4 ghosts
  bool blinkWhite = (pacFrightTicks > 0 && pacFrightTicks <= 8 && (pacTickCount & 1) == 1);
  for (uint8_t i = 0; i < PAC_GHOSTS; i++) {
    int16_t gx = bx + pacGhosts[i].x * cs + 5;
    int16_t gy = by + pacGhosts[i].y * cs + 5;
    drawPacGhostSprite(gx, gy, pacGhosts[i].color, pacFrightTicks > 0, blinkWhite);
  }

  // Right HUD panel (x=163..234): SCORE, LVL/DOTS, LIVES/STATUS
  // SCORE card (y=32..75)
  canvas.fillRoundRect(163, 32, 71, 43, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(163, 32, 71, 43, 6, COLOR_HEX_BORDER);
  canvas.setTextDatum(top_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString("SCORE", 198, 37);
  char sBuf[16];
  snprintf(sBuf, sizeof(sBuf), "%lu", (unsigned long)pacScore);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString(sBuf, 198, 50);

  // LVL & DOTS card (y=80..126)
  canvas.fillRoundRect(163, 80, 71, 46, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(163, 80, 71, 46, 6, COLOR_HEX_BORDER);
  canvas.setTextDatum(middle_left);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  snprintf(sBuf, sizeof(sBuf), "LV:  %u", (unsigned)pacLevel);
  canvas.drawString(sBuf, 170, 95);
  snprintf(sBuf, sizeof(sBuf), "DOT: %u", (unsigned)pacDotsLeft);
  canvas.drawString(sBuf, 170, 111);

  // LIVES & STATE card (y=131..182)
  uint16_t stBorder = COLOR_HEX_BORDER;
  if (pacPaused) stBorder = COLOR_WARN;
  else if (pacFrightTicks > 0) stBorder = 0x19BF;
  canvas.fillRoundRect(163, 131, 71, 51, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(163, 131, 71, 51, 6, stBorder);
  canvas.setTextDatum(top_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString("LIVES", 198, 135);
  for (uint8_t l = 0; l < 3; l++) {
    int16_t lx = 178 + l * 20;
    int16_t ly = 154;
    if (l < pacLives) {
      drawPacmanSprite(lx, ly, 0, true);
    } else {
      canvas.drawCircle(lx, ly, 4, COLOR_HEX_BORDER);
    }
  }
  canvas.setTextDatum(middle_center);
  if (pacPaused) {
    canvas.setTextColor(COLOR_WARN, COLOR_HEX_FILL);
    canvas.drawString("PAUSED", 198, 172);
  } else if (pacFrightTicks > 0) {
    canvas.setTextColor(0x07FF, COLOR_HEX_FILL);
    canvas.drawString("POWER!", 198, 172);
  } else {
    canvas.setTextColor(COLOR_GREEN, COLOR_HEX_FILL);
    canvas.drawString("PLAY", 198, 172);
  }

  // Bottom 5 control buttons (y=194..236): Left, Right, Up, Down, Pause
  const int16_t btnY = 194;
  const int16_t btnH = 42;
  for (uint8_t b = 0; b < 5; b++) {
    int16_t bxBtn = 4 + b * 47;
    int16_t bwBtn = 44;
    bool isPauseActive = (b == 4 && pacPaused);
    bool isDirActive =
      (b == 0 && pacNextDir == 2) ||
      (b == 1 && pacNextDir == 0) ||
      (b == 2 && pacNextDir == 3) ||
      (b == 3 && pacNextDir == 1);
    uint16_t bgCol = isPauseActive ? COLOR_WARN : COLOR_HEX_FILL;
    uint16_t bdCol = isPauseActive ? COLOR_WARN : (isDirActive ? 0xFFE0 : COLOR_HEX_BORDER);
    uint16_t fgCol = isPauseActive ? COLOR_BG : (isDirActive ? 0xFFE0 : COLOR_TEXT);
    canvas.fillRoundRect(bxBtn, btnY, bwBtn, btnH, 6, bgCol);
    canvas.drawRoundRect(bxBtn, btnY, bwBtn, btnH, 6, bdCol);
    int16_t cx = bxBtn + bwBtn / 2;
    int16_t cy = btnY + btnH / 2;
    if (b == 0) {
      canvas.fillTriangle(cx - 8, cy, cx + 6, cy - 8, cx + 6, cy + 8, fgCol);
    } else if (b == 1) {
      canvas.fillTriangle(cx + 8, cy, cx - 6, cy - 8, cx - 6, cy + 8, fgCol);
    } else if (b == 2) {
      canvas.fillTriangle(cx, cy - 8, cx - 8, cy + 6, cx + 8, cy + 6, fgCol);
    } else if (b == 3) {
      canvas.fillTriangle(cx, cy + 8, cx - 8, cy - 6, cx + 8, cy - 6, fgCol);
    } else {
      if (pacPaused) {
        canvas.fillTriangle(cx + 7, cy, cx - 5, cy - 7, cx - 5, cy + 7, fgCol);
      } else {
        canvas.fillRect(cx - 6, cy - 7, 4, 14, fgCol);
        canvas.fillRect(cx + 2, cy - 7, 4, 14, fgCol);
      }
    }
  }

  // Game Over modal dialog (exact Tetris pattern)
  if (pacGameOver) {
    canvas.fillRoundRect(28, 62, 184, 118, 10, COLOR_TOPBAR);
    canvas.drawRoundRect(28, 62, 184, 118, 10, COLOR_RED);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font4);
    canvas.setTextColor(COLOR_RED, COLOR_TOPBAR);
    canvas.drawString("Game over", 120, 86);
    char goBuf[28];
    snprintf(goBuf, sizeof(goBuf), "Score: %lu", (unsigned long)pacScore);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
    canvas.drawString(goBuf, 120, 112);

    canvas.fillRoundRect(64, 132, 112, 36, 8, COLOR_GREEN);
    canvas.drawRoundRect(64, 132, 112, 36, 8, COLOR_TEXT);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_BG, COLOR_GREEN);
    canvas.drawString("OK", 120, 150);
  }
}

void handlePacmanScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    stopGameSfx();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // Top-right Restart button
  if (x >= 194 && y <= 34) {
    pacmanResetGame();
    renderCurrentScreen();
    return;
  }
  // Game Over dialog OK button
  if (pacGameOver) {
    if (x >= 50 && x <= 190 && y >= 124 && y <= 178) {
      pacmanResetGame();
      renderCurrentScreen();
    }
    return;
  }
  // Bottom 5 buttons (y >= 190): Left, Right, Up, Down, Pause
  if (y >= 190) {
    if (x < 48) {
      pacNextDir = 2;
    } else if (x < 96) {
      pacNextDir = 0;
    } else if (x < 144) {
      pacNextDir = 3;
    } else if (x < 192) {
      pacNextDir = 1;
    } else {
      pacPaused = !pacPaused;
      lastPacTickMs = millis();
    }
    renderCurrentScreen();
    return;
  }
  // Tapping directly on maze steers relative to Pac-Man
  if (x >= 6 && x <= 160 && y >= 32 && y <= 184) {
    int16_t px = 8 + pacX * 10 + 5;
    int16_t py = 32 + pacY * 10 + 5;
    int16_t dx = x - px;
    int16_t dy = y - py;
    if (abs(dx) >= abs(dy)) {
      pacNextDir = (dx >= 0) ? 0 : 2;
    } else {
      pacNextDir = (dy >= 0) ? 1 : 3;
    }
    renderCurrentScreen();
  }
}

#endif // APP_PACMAN_H
