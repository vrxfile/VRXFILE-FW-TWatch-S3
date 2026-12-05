#ifndef APP_EARTH_SAT_H
#define APP_EARTH_SAT_H

// ============================================================================
// EARTH / SATELLITES MODULE (SCREEN_EARTH)
// Extracted from VRXFILE-FW-TWatch-S3.ino:
//   - 3D Earth lighting, continent bitmap sampler, projection & atmosphere halo
//   - UTC Julian Date & GMST sidereal time
//   - Kinosputnik & ISS (NORAD 25544) J2 orbital propagators & miniature icons
//   - Top-right "S" satellite toggle icon, screen renderer, tap/drag handlers
// ============================================================================

// Letter S icon in top-right corner of Earth screen to toggle satellite orbits
void drawTopRightSatIcon(bool active) {
  uint16_t borderCol = active ? COLOR_WARN : COLOR_ACCENT;
  uint16_t textCol   = active ? COLOR_WARN : COLOR_TEXT;

  canvas.fillRoundRect(204, 2, 32, 24, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(204, 2, 32, 24, 6, borderCol);

  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(textCol, COLOR_HEX_FILL);
  canvas.drawString("S", 220, 14);
}

// Helper to scale RGB565 color brightness for 3D Earth lighting
uint16_t shadeColor565(uint8_t r, uint8_t g, uint8_t b, float intensity) {
  uint8_t sr = (uint8_t)constrain((int16_t)(r * intensity), (int16_t)0, (int16_t)255);
  uint8_t sg = (uint8_t)constrain((int16_t)(g * intensity), (int16_t)0, (int16_t)255);
  uint8_t sb = (uint8_t)constrain((int16_t)(b * intensity), (int16_t)0, (int16_t)255);
  return ((uint16_t)(sr & 0xF8) << 8) | ((uint16_t)(sg & 0xFC) << 3) | (sb >> 3);
}

// Read single land bit from detailed EARTH_CONTINENTS bitmap (72x64)
float sampleEarthBit(int16_t row, int16_t col) {
  row = constrain(row, (int16_t)0, (int16_t)71);
  col = (col + 64) & 63;
  return (((EARTH_CONTINENTS[row] >> (63 - col)) & 1ULL) != 0) ? 1.0f : 0.0f;
}

// Convert local RTC date/time and timezone offset to UTC Julian Date
double computeJulianDateUTC(const DateTimeRTC &dt, int8_t tzOffsetHours) {
  int32_t y = (int32_t)dt.year;
  int32_t m = (int32_t)dt.month;
  int32_t d = (int32_t)dt.day;
  if (m <= 2) {
    y -= 1;
    m += 12;
  }
  int32_t a = y / 100;
  int32_t b = 2 - a + (a / 4);
  double jdDay = floor(365.25 * (double)(y + 4716)) +
                 floor(30.6001 * (double)(m + 1)) +
                 (double)d + (double)b - 1524.5;
  double fracDay = ((double)dt.hour + (double)dt.minute / 60.0 +
                    (double)dt.second / 3600.0 - (double)tzOffsetHours) / 24.0;
  return jdDay + fracDay;
}

// Compute Greenwich Mean Sidereal Time (GMST, radians)
double computeGmstRad(double jdUtc) {
  double d = jdUtc - 2451545.0;
  double t = d / 36525.0;
  double gmstDeg = 280.46061837 + 360.98564736629 * d +
                   0.000387933 * t * t - (t * t * t) / 38710000.0;
  gmstDeg = fmod(gmstDeg, 360.0);
  if (gmstDeg < 0.0) gmstDeg += 360.0;
  return gmstDeg * (M_PI / 180.0);
}

// Compute sub-satellite latitude and longitude on Kinosputnik orbit (with J2 secular precession)
void computeSatelliteLatLon(double jdUtc, double uOverrideRad, bool useOverrideU, float &outLatRad, float &outLonRad) {
  const double mu = 398600.4418;
  const double rEarth = 6378.137;
  const double j2 = 1.08262668e-3;

  double inc = TLE_INC_DEG * (M_PI / 180.0);
  double raan0 = TLE_RAAN_DEG * (M_PI / 180.0);
  double argp0 = TLE_ARG_P_DEG * (M_PI / 180.0);
  double m0 = TLE_M0_DEG * (M_PI / 180.0);
  double n = TLE_N0_REV_DAY * (2.0 * M_PI / 86400.0);

  double a = cbrt(mu / (n * n));
  double p = a * (1.0 - TLE_ECC * TLE_ECC);
  double reOverP = rEarth / p;
  double j2Factor = 1.5 * j2 * reOverP * reOverP * n;
  double cosI = cos(inc);
  double sinI = sin(inc);

  double raanDot = -j2Factor * cosI;
  double argpDot = 0.5 * j2Factor * (5.0 * cosI * cosI - 1.0);
  double mDotJ2  = 0.5 * j2Factor * sqrt(1.0 - TLE_ECC * TLE_ECC) * (3.0 * cosI * cosI - 1.0);

  double dtSec = (jdUtc - TLE_EPOCH_JD) * 86400.0;
  double raan = raan0 + raanDot * dtSec;
  double u;

  if (useOverrideU) {
    u = uOverrideRad;
  } else {
    double argp = argp0 + argpDot * dtSec;
    double meanAnom = fmod(m0 + (n + mDotJ2) * dtSec, 2.0 * M_PI);
    if (meanAnom < 0.0) meanAnom += 2.0 * M_PI;

    double eccAnom = meanAnom;
    for (uint8_t iter = 0; iter < 5; iter++) {
      eccAnom = eccAnom - (eccAnom - TLE_ECC * sin(eccAnom) - meanAnom) /
                          (1.0 - TLE_ECC * cos(eccAnom));
    }
    double trueAnom = 2.0 * atan2(sqrt(1.0 + TLE_ECC) * sin(eccAnom * 0.5),
                                  sqrt(1.0 - TLE_ECC) * cos(eccAnom * 0.5));
    u = argp + trueAnom;
  }

  double cosO = cos(raan);
  double sinO = sin(raan);
  double cosU = cos(u);
  double sinU = sin(u);

  double xEci = cosO * cosU - sinO * sinU * cosI;
  double yEci = sinO * cosU + cosO * sinU * cosI;
  double zEci = sinU * sinI;

  double gmst = computeGmstRad(jdUtc);
  double cosG = cos(gmst);
  double sinG = sin(gmst);

  double xEcef =  xEci * cosG + yEci * sinG;
  double yEcef = -xEci * sinG + yEci * cosG;
  double zEcef =  zEci;

  outLatRad = (float)atan2(zEcef, sqrt(xEcef * xEcef + yEcef * yEcef));
  outLonRad = (float)atan2(yEcef, xEcef);
}

// Compute sub-satellite latitude and longitude on ISS orbit (NORAD 25544, J2 + nDot/2 secular drift)
void computeIssLatLon(double jdUtc, double uOverrideRad, bool useOverrideU, float &outLatRad, float &outLonRad) {
  const double mu = 398600.4418;
  const double rEarth = 6378.137;
  const double j2 = 1.08262668e-3;

  double inc = ISS_TLE_INC_DEG * (M_PI / 180.0);
  double raan0 = ISS_TLE_RAAN_DEG * (M_PI / 180.0);
  double argp0 = ISS_TLE_ARG_P_DEG * (M_PI / 180.0);
  double m0 = ISS_TLE_M0_DEG * (M_PI / 180.0);
  double n = ISS_TLE_N0_REV_DAY * (2.0 * M_PI / 86400.0);

  double a = cbrt(mu / (n * n));
  double p = a * (1.0 - ISS_TLE_ECC * ISS_TLE_ECC);
  double reOverP = rEarth / p;
  double j2Factor = 1.5 * j2 * reOverP * reOverP * n;
  double cosI = cos(inc);
  double sinI = sin(inc);

  double raanDot = -j2Factor * cosI;
  double argpDot = 0.5 * j2Factor * (5.0 * cosI * cosI - 1.0);
  double mDotJ2  = 0.5 * j2Factor * sqrt(1.0 - ISS_TLE_ECC * ISS_TLE_ECC) * (3.0 * cosI * cosI - 1.0);

  double dtDays = jdUtc - ISS_TLE_EPOCH_JD;
  double dtSec = dtDays * 86400.0;
  double raan = raan0 + raanDot * dtSec;
  double u;

  if (useOverrideU) {
    u = uOverrideRad;
  } else {
    double argp = argp0 + argpDot * dtSec;
    double dragTerm = ISS_TLE_NDOT2 * dtDays * dtDays * (2.0 * M_PI);
    double meanAnom = fmod(m0 + (n + mDotJ2) * dtSec + dragTerm, 2.0 * M_PI);
    if (meanAnom < 0.0) meanAnom += 2.0 * M_PI;

    double eccAnom = meanAnom;
    for (uint8_t iter = 0; iter < 5; iter++) {
      eccAnom = eccAnom - (eccAnom - ISS_TLE_ECC * sin(eccAnom) - meanAnom) /
                          (1.0 - ISS_TLE_ECC * cos(eccAnom));
    }
    double trueAnom = 2.0 * atan2(sqrt(1.0 + ISS_TLE_ECC) * sin(eccAnom * 0.5),
                                  sqrt(1.0 - ISS_TLE_ECC) * cos(eccAnom * 0.5));
    u = argp + trueAnom;
  }

  double cosO = cos(raan);
  double sinO = sin(raan);
  double cosU = cos(u);
  double sinU = sin(u);

  double xEci = cosO * cosU - sinO * sinU * cosI;
  double yEci = sinO * cosU + cosO * sinU * cosI;
  double zEci = sinU * sinI;

  double gmst = computeGmstRad(jdUtc);
  double cosG = cos(gmst);
  double sinG = sin(gmst);

  double xEcef =  xEci * cosG + yEci * sinG;
  double yEcef = -xEci * sinG + yEci * cosG;
  double zEcef =  zEci;

  outLatRad = (float)atan2(zEcef, sqrt(xEcef * xEcef + yEcef * yEcef));
  outLonRad = (float)atan2(yEcef, xEcef);
}

// Project geographic coordinates (latRad, lonRad) into rotated Earth screen space
void projectEarthPoint(float latRad, float lonRad, float cosLat, float sinLat,
                       float cosLon, float sinLon, float &nx, float &ny, float &nz) {
  float x2 = cosf(latRad) * sinf(lonRad);
  float y2 = -sinf(latRad);
  float z2 = cosf(latRad) * cosf(lonRad);

  float x1 = x2 * cosLon - z2 * sinLon;
  float y1 = y2;
  float z1 = x2 * sinLon + z2 * cosLon;

  nx = x1;
  ny = y1 * cosLat + z1 * sinLat;
  nz = -y1 * sinLat + z1 * cosLat;
}

// Miniature Kinosputnik satellite icon
void drawKinosputnikIcon(int16_t sx, int16_t sy) {
  canvas.fillTriangle(sx - 8, sy + 5, sx + 4, sy - 7, sx + 8, sy - 3, 0x2124);
  canvas.fillTriangle(sx - 8, sy + 5, sx + 8, sy - 3, sx - 4, sy + 9, 0x2124);
  canvas.drawLine(sx - 7, sy + 5, sx + 5, sy - 6, 0x632C);
  canvas.drawLine(sx - 4, sy + 7, sx + 7, sy - 3, 0x632C);

  canvas.drawLine(sx + 4, sy - 4, sx + 9, sy - 9, 0xCE64);
  canvas.drawLine(sx + 7, sy - 7, sx + 10, sy - 10, 0xDEFB);
  canvas.drawLine(sx - 5, sy + 5, sx - 9, sy + 9, 0xCE64);
  canvas.drawLine(sx - 7, sy + 7, sx - 10, sy + 10, 0xDEFB);

  canvas.fillTriangle(sx - 5, sy - 2, sx - 1, sy - 6, sx + 3, sy - 2, 0xFFFF);
  canvas.fillTriangle(sx - 5, sy - 2, sx + 3, sy - 2, sx - 1, sy + 2, 0xFFFF);
  canvas.drawCircle(sx - 1, sy - 2, 2, 0x2104);

  canvas.fillTriangle(sx - 1, sy + 2, sx + 3, sy - 2, sx + 6, sy + 1, 0xBD66);
  canvas.fillTriangle(sx - 1, sy + 2, sx + 6, sy + 1, sx + 2, sy + 5, 0xBD66);

  canvas.fillCircle(sx - 5, sy + 3, 3, 0xEF7D);
  canvas.fillCircle(sx - 6, sy + 4, 2, 0x1082);
}

// Miniature International Space Station (ISS) icon
void drawIssIcon(int16_t sx, int16_t sy) {
  // Dark shadow outline under truss for legibility over bright continents
  canvas.drawLine(sx - 10, sy + 1, sx + 10, sy + 1, 0x0000);
  // 4 pairs of copper-gold ISS solar arrays (left and right of main truss)
  canvas.fillRect(sx - 10, sy - 7, 3, 6, 0xD462);
  canvas.fillRect(sx - 10, sy + 2, 3, 6, 0xD462);
  canvas.fillRect(sx - 6,  sy - 7, 3, 6, 0xFE60);
  canvas.fillRect(sx - 6,  sy + 2, 3, 6, 0xFE60);
  canvas.fillRect(sx + 4,  sy - 7, 3, 6, 0xFE60);
  canvas.fillRect(sx + 4,  sy + 2, 3, 6, 0xFE60);
  canvas.fillRect(sx + 8,  sy - 7, 3, 6, 0xD462);
  canvas.fillRect(sx + 8,  sy + 2, 3, 6, 0xD462);
  // Main integrated truss
  canvas.drawLine(sx - 10, sy, sx + 10, sy, 0xDEFB);
  // Pressurized central ISS core modules
  canvas.fillRect(sx - 2, sy - 4, 5, 9, 0xFFFF);
  canvas.drawRect(sx - 2, sy - 4, 5, 9, 0x2104);
  canvas.drawFastHLine(sx - 1, sy, 3, COLOR_WARN);
}

// Draw 3D Earth screen (SCREEN_EARTH): night shadow, cities, GPS pin, Kinosputnik, and ISS
void drawEarthScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();
  drawTopRightSatIcon(earthShowSatellite);

  int16_t cx = 120;
  int16_t cy = 134;
  int16_t radius = 82;
  int16_t haloR = radius + 10;
  int32_t rSq = (int32_t)radius * radius;
  int32_t haloRSq = (int32_t)haloR * haloR;
  float invR = 1.0f / (float)radius;

  float bgR = 8.0f;
  float bgG = 8.0f;
  float bgB = 16.0f;

  float sunX = -0.64f;
  float sunY = -0.34f;
  float sunZ =  0.69f;

  float cosLat = cosf(earthLat);
  float sinLat = sinf(earthLat);
  float cosLon = cosf(earthLon);
  float sinLon = sinf(earthLon);

  int16_t step = earthDragging ? 2 : 1;

  for (int16_t dy = -haloR; dy <= haloR; dy += step) {
    int32_t dySq = (int32_t)dy * dy;
    for (int16_t dx = -haloR; dx <= haloR; dx += step) {
      int32_t distSq = (int32_t)dx * dx + dySq;
      if (distSq > haloRSq) continue;

      if (distSq <= rSq) {
        float nx = (float)dx * invR;
        float ny = (float)dy * invR;
        float nz = sqrtf(fmaxf(0.0f, 1.0f - nx * nx - ny * ny));

        float y1 = ny * cosLat - nz * sinLat;
        float z1 = ny * sinLat + nz * cosLat;
        float x1 = nx;

        float x2 = x1 * cosLon + z1 * sinLon;
        float y2 = y1;
        float z2 = -x1 * sinLon + z1 * cosLon;

        float lat = asinf(constrain(-y2, -1.0f, 1.0f));
        float lon = atan2f(x2, z2);

        float fRow = ((float)M_PI_2 - lat) * (71.0f / (float)M_PI);
        float fCol = (lon + (float)M_PI) * (64.0f / (2.0f * (float)M_PI));
        int16_t r0 = (int16_t)floorf(fRow);
        int16_t c0 = (int16_t)floorf(fCol);
        float ty = fRow - (float)r0;
        float tx = fCol - (float)c0;

        float l00 = sampleEarthBit(r0,     c0);
        float l10 = sampleEarthBit(r0,     c0 + 1);
        float l01 = sampleEarthBit(r0 + 1, c0);
        float l11 = sampleEarthBit(r0 + 1, c0 + 1);
        float landVal = (l00 * (1.0f - tx) + l10 * tx) * (1.0f - ty) +
                        (l01 * (1.0f - tx) + l11 * tx) * ty;

        float baseR, baseG, baseB;
        if (landVal >= 0.45f) {
          if (fabsf(lat) > 1.18f) {
            baseR = 230.0f; baseG = 240.0f; baseB = 252.0f;
          } else if ((lat > 0.20f && lat < 0.56f && lon > -0.28f && lon < 1.05f) ||
                     (lat < -0.28f && lat > -0.54f && lon > 2.00f && lon < 2.62f)) {
            baseR = 194.0f; baseG = 168.0f; baseB = 112.0f;
          } else if (landVal > 0.85f) {
            baseR = 48.0f;  baseG = 148.0f; baseB = 68.0f;
          } else {
            baseR = 72.0f;  baseG = 182.0f; baseB = 86.0f;
          }
        } else {
          if (landVal > 0.14f) {
            baseR = 26.0f;  baseG = 128.0f; baseB = 205.0f;
          } else {
            baseR = 14.0f;  baseG = 72.0f;  baseB = 185.0f;
          }
        }

        float ndotl = x2 * sunX + y2 * sunY + z2 * sunZ;
        float light;
        if (ndotl > 0.0f) {
          light = 0.09f + 0.91f * ndotl;
        } else {
          light = 0.09f * expf(ndotl * 2.6f);
        }

        float outR = baseR * light;
        float outG = baseG * light;
        float outB = baseB * light;

        float twilight = fmaxf(0.0f, 1.0f - fabsf(ndotl) / 0.16f);
        if (twilight > 0.0f) {
          outR += 28.0f * twilight;
          outG += 12.0f * twilight;
          outB += 4.0f  * twilight;
        }

        float rim = 1.0f - nz;
        float atmHaze = rim * rim * rim * (0.14f + 0.86f * fmaxf(0.0f, ndotl + 0.25f));
        atmHaze = constrain(atmHaze, 0.0f, 0.80f);
        outR = outR * (1.0f - atmHaze) + 90.0f  * atmHaze;
        outG = outG * (1.0f - atmHaze) + 185.0f * atmHaze;
        outB = outB * (1.0f - atmHaze) + 255.0f * atmHaze;

        uint16_t pixelColor = shadeColor565(
          (uint8_t)constrain((int16_t)outR, (int16_t)0, (int16_t)255),
          (uint8_t)constrain((int16_t)outG, (int16_t)0, (int16_t)255),
          (uint8_t)constrain((int16_t)outB, (int16_t)0, (int16_t)255),
          1.0f
        );

        if (step == 1) {
          canvas.drawPixel(cx + dx, cy + dy, pixelColor);
        } else {
          canvas.fillRect(cx + dx, cy + dy, 2, 2, pixelColor);
        }
      } else {
        float dist = sqrtf((float)distSq);
        float t = 1.0f - (dist - (float)radius) / (float)(haloR - radius);
        if (t > 0.0f) {
          float ux = (float)dx / dist;
          float uy = (float)dy / dist;
          float hy1 = uy * cosLat;
          float hz1 = uy * sinLat;
          float hx2 = ux * cosLon + hz1 * sinLon;
          float hy2 = hy1;
          float hz2 = -ux * sinLon + hz1 * cosLon;
          float haloNdotL = hx2 * sunX + hy2 * sunY + hz2 * sunZ;

          float sunSide = 0.20f + 0.80f * fmaxf(0.0f, haloNdotL + 0.35f);
          float glow = t * t * sunSide * 0.82f;

          uint8_t hr = (uint8_t)constrain((int16_t)(bgR + 75.0f  * glow), (int16_t)0, (int16_t)255);
          uint8_t hg = (uint8_t)constrain((int16_t)(bgG + 175.0f * glow), (int16_t)0, (int16_t)255);
          uint8_t hb = (uint8_t)constrain((int16_t)(bgB + 255.0f * glow), (int16_t)0, (int16_t)255);
          uint16_t haloCol = shadeColor565(hr, hg, hb, 1.0f);

          if (step == 1) {
            canvas.drawPixel(cx + dx, cy + dy, haloCol);
          } else {
            canvas.fillRect(cx + dx, cy + dy, 2, 2, haloCol);
          }
        }
      }
    }
  }

  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  for (int8_t i = 0; i < 7; i++) {
    float nx, ny, nz;
    projectEarthPoint(EARTH_LABELS[i].latDeg * DEG_TO_RAD,
                      EARTH_LABELS[i].lonDeg * DEG_TO_RAD,
                      cosLat, sinLat, cosLon, sinLon, nx, ny, nz);

    if (nz > 0.25f) {
      int16_t sx = cx + (int16_t)(nx * (float)radius);
      int16_t sy = cy + (int16_t)(ny * (float)radius);

      canvas.setTextColor(0x0000);
      canvas.drawString(EARTH_LABELS[i].name, sx + 1, sy + 1);
      canvas.setTextColor(COLOR_SUBTEXT);
      canvas.drawString(EARTH_LABELS[i].name, sx, sy);
    }
  }

  for (int8_t i = 0; i < 7; i++) {
    float nx, ny, nz;
    projectEarthPoint(EARTH_CITIES[i].latDeg * DEG_TO_RAD,
                      EARTH_CITIES[i].lonDeg * DEG_TO_RAD,
                      cosLat, sinLat, cosLon, sinLon, nx, ny, nz);

    if (nz > 0.15f) {
      int16_t sx = cx + (int16_t)(nx * (float)radius);
      int16_t sy = cy + (int16_t)(ny * (float)radius);

      canvas.fillCircle(sx, sy, 3, 0x0000);
      canvas.fillCircle(sx, sy, 2, COLOR_RED);

      int16_t lx = constrain((int16_t)(sx + EARTH_CITIES[i].labelOffX), (int16_t)24, (int16_t)216);
      int16_t ly = constrain((int16_t)(sy + EARTH_CITIES[i].labelOffY), (int16_t)34, (int16_t)232);

      canvas.setTextColor(0x0000);
      canvas.drawString(EARTH_CITIES[i].name, lx + 1, ly + 1);
      canvas.setTextColor(COLOR_TEXT);
      canvas.drawString(EARTH_CITIES[i].name, lx, ly);
    }
  }

  if (gps.location.isValid()) {
    float gnx, gny, gnz;
    projectEarthPoint((float)gps.location.lat() * DEG_TO_RAD,
                      (float)gps.location.lng() * DEG_TO_RAD,
                      cosLat, sinLat, cosLon, sinLon, gnx, gny, gnz);
    if (gnz > 0.05f) {
      int16_t gx = cx + (int16_t)(gnx * (float)radius);
      int16_t gy = cy + (int16_t)(gny * (float)radius);
      canvas.fillCircle(gx, gy, 4, 0x0000);
      canvas.fillCircle(gx, gy, 3, 0xFFE0);
    }
  }

  if (earthShowSatellite) {
    double jdUtc = computeJulianDateUTC(rtcTime, utcOffset);
    float orbitScale = 1.15f;
    float rOrb = (float)radius * orbitScale;

    for (int16_t seg = 0; seg < 72; seg += 2) {
      double u1 = (double)seg * (2.0 * M_PI / 72.0);
      double u2 = (double)(seg + 1) * (2.0 * M_PI / 72.0);
      float lat1, lon1, lat2, lon2;
      computeSatelliteLatLon(jdUtc, u1, true, lat1, lon1);
      computeSatelliteLatLon(jdUtc, u2, true, lat2, lon2);

      float nx1, ny1, nz1, nx2, ny2, nz2;
      projectEarthPoint(lat1, lon1, cosLat, sinLat, cosLon, sinLon, nx1, ny1, nz1);
      projectEarthPoint(lat2, lon2, cosLat, sinLat, cosLon, sinLon, nx2, ny2, nz2);

      float mx = 0.5f * (nx1 + nx2);
      float my = 0.5f * (ny1 + ny2);
      float mz = 0.5f * (nz1 + nz2);
      float projSq = (mx * mx + my * my) * (orbitScale * orbitScale);

      if (mz >= 0.0f || projSq > 1.02f) {
        int16_t px1 = cx + (int16_t)(nx1 * rOrb);
        int16_t py1 = cy + (int16_t)(ny1 * rOrb);
        int16_t px2 = cx + (int16_t)(nx2 * rOrb);
        int16_t py2 = cy + (int16_t)(ny2 * rOrb);
        uint16_t dashCol = (mz >= 0.0f) ? COLOR_ACCENT : COLOR_SUBTEXT;
        canvas.drawLine(px1, py1, px2, py2, dashCol);
      }
    }

    float satLatRad, satLonRad;
    computeSatelliteLatLon(jdUtc, 0.0, false, satLatRad, satLonRad);

    float snx, sny, snz;
    projectEarthPoint(satLatRad, satLonRad, cosLat, sinLat, cosLon, sinLon, snx, sny, snz);
    float satProjSq = (snx * snx + sny * sny) * (orbitScale * orbitScale);

    if (snz >= 0.0f || satProjSq > 0.98f) {
      int16_t satX = cx + (int16_t)(snx * rOrb);
      int16_t satY = cy + (int16_t)(sny * rOrb);
      drawKinosputnikIcon(satX, satY);

      int16_t lblX = (satX > 145) ? (satX - 12) : (satX + 12);
      int16_t lblY = constrain(satY, (int16_t)36, (int16_t)230);
      canvas.setTextDatum((satX > 145) ? middle_right : middle_left);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(0x0000);
      canvas.drawString("Kinosputnik", lblX + 1, lblY + 1);
      canvas.setTextColor(0xFFE0);
      canvas.drawString("Kinosputnik", lblX, lblY);
    }

    // ISS orbit track and current position (inclination 51.6320 deg, altitude ~415 km)
    float issOrbitScale = 1.10f;
    float rOrbIss = (float)radius * issOrbitScale;

    for (int16_t seg = 0; seg < 72; seg += 2) {
      double u1 = (double)seg * (2.0 * M_PI / 72.0);
      double u2 = (double)(seg + 1) * (2.0 * M_PI / 72.0);
      float lat1, lon1, lat2, lon2;
      computeIssLatLon(jdUtc, u1, true, lat1, lon1);
      computeIssLatLon(jdUtc, u2, true, lat2, lon2);

      float nx1, ny1, nz1, nx2, ny2, nz2;
      projectEarthPoint(lat1, lon1, cosLat, sinLat, cosLon, sinLon, nx1, ny1, nz1);
      projectEarthPoint(lat2, lon2, cosLat, sinLat, cosLon, sinLon, nx2, ny2, nz2);

      float mx = 0.5f * (nx1 + nx2);
      float my = 0.5f * (ny1 + ny2);
      float mz = 0.5f * (nz1 + nz2);
      float projSq = (mx * mx + my * my) * (issOrbitScale * issOrbitScale);

      if (mz >= 0.0f || projSq > 1.02f) {
        int16_t px1 = cx + (int16_t)(nx1 * rOrbIss);
        int16_t py1 = cy + (int16_t)(ny1 * rOrbIss);
        int16_t px2 = cx + (int16_t)(nx2 * rOrbIss);
        int16_t py2 = cy + (int16_t)(ny2 * rOrbIss);
        uint16_t dashCol = (mz >= 0.0f) ? COLOR_WARN : 0x7A20;
        canvas.drawLine(px1, py1, px2, py2, dashCol);
      }
    }

    float issLatRad, issLonRad;
    computeIssLatLon(jdUtc, 0.0, false, issLatRad, issLonRad);

    float inx, iny, inz;
    projectEarthPoint(issLatRad, issLonRad, cosLat, sinLat, cosLon, sinLon, inx, iny, inz);
    float issProjSq = (inx * inx + iny * iny) * (issOrbitScale * issOrbitScale);

    if (inz >= 0.0f || issProjSq > 0.98f) {
      int16_t issX = cx + (int16_t)(inx * rOrbIss);
      int16_t issY = cy + (int16_t)(iny * rOrbIss);
      drawIssIcon(issX, issY);

      int16_t issLblX = (issX > 188) ? (issX - 13) : (issX + 13);
      int16_t issLblY = constrain(issY, (int16_t)36, (int16_t)230);
      canvas.setTextDatum((issX > 188) ? middle_right : middle_left);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(0x0000);
      canvas.drawString("ISS", issLblX + 1, issLblY + 1);
      canvas.setTextColor(COLOR_WARN);
      canvas.drawString("ISS", issLblX, issLblY);
    }
  }
}

// Handle taps on SCREEN_EARTH (top-left X exit, top-right S satellite orbit toggle)
void handleEarthScreenTap(int16_t x, int16_t y) {
  if (x <= 44 && y <= 34) {
    earthDragging = false;
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }

  if (x >= 196 && y <= 34) {
    earthShowSatellite = !earthShowSatellite;
    renderCurrentScreen();
    return;
  }
}

// Handle touch-hold dragging on SCREEN_EARTH to rotate the 3D globe smoothly
void handleEarthScreenDrag(int16_t tx, int16_t ty) {
  int16_t dx = tx - prevTouchX;
  int16_t dy = ty - prevTouchY;
  if (abs(dx) >= 2 || abs(dy) >= 2) {
    earthDragging = true;
    earthLon -= (float)dx * 0.025f;
    earthLat = constrain(earthLat + (float)dy * 0.025f, -1.45f, 1.45f);
    prevTouchX = tx;
    prevTouchY = ty;
    renderCurrentScreen();
  }
}

// Handle finger release on SCREEN_EARTH (re-render at full 1px resolution)
void handleEarthScreenRelease() {
  if (earthDragging) {
    earthDragging = false;
    renderCurrentScreen();
  }
}

#endif // APP_EARTH_SAT_H
