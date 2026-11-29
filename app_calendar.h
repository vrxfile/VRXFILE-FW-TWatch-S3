#ifndef APP_CALENDAR_H
#define APP_CALENDAR_H

// ============================================================================
// CALENDAR MODULE (SCREEN_CALENDAR)
// Extracted from VRXFILE-FW-TWatch-S3.ino with multi-calendar support:
// Gregorian (GRE), Julian (JUL), Islamic / Hijri (ISL),
// Persian / Solar Hijri (PER), and Hebrew (HEB, 12/13 months).
// ============================================================================

enum CalendarSystem : uint8_t {
  CAL_SYS_GREGORIAN = 0,
  CAL_SYS_JULIAN    = 1,
  CAL_SYS_ISLAMIC   = 2,
  CAL_SYS_PERSIAN   = 3,
  CAL_SYS_HEBREW    = 4
};
#define CAL_SYS_COUNT 5

CalendarSystem calSystem = CAL_SYS_GREGORIAN;

const char* const CAL_SYS_CODES[CAL_SYS_COUNT] = {
  "GRE", "JUL", "ISL", "PER", "HEB"
};

const char* const CAL_MONTH_NAMES_ISLAMIC[12] = {
  "Muharram", "Safar", "Rabi I", "Rabi II",
  "Jumada I", "Jumada II", "Rajab", "Shaban",
  "Ramadan", "Shawwal", "Dhu Qada", "Dhu Hijja"
};

const char* const CAL_MONTH_NAMES_PERSIAN[12] = {
  "Farvardin", "Ordibehesht", "Khordad", "Tir",
  "Mordad", "Shahrivar", "Mehr", "Aban",
  "Azar", "Dey", "Bahman", "Esfand"
};

const char* const CAL_MONTH_NAMES_HEBREW_COMMON[12] = {
  "Tishrei", "Cheshvan", "Kislev", "Tevet",
  "Shevat", "Adar", "Nisan", "Iyar",
  "Sivan", "Tammuz", "Av", "Elul"
};

const char* const CAL_MONTH_NAMES_HEBREW_LEAP[13] = {
  "Tishrei", "Cheshvan", "Kislev", "Tevet",
  "Shevat", "Adar I", "Adar II", "Nisan",
  "Iyar", "Sivan", "Tammuz", "Av", "Elul"
};

#define CAL_ISLAMIC_EPOCH_JDN  1948440L
#define CAL_PERSIAN_EPOCH_JDN  1948321L
#define CAL_HEBREW_EPOCH_JDN   347998L

static int32_t calFloorDiv(int32_t a, int32_t b) {
  int32_t q = a / b;
  int32_t r = a % b;
  if (r != 0 && ((r < 0) != (b < 0))) q--;
  return q;
}

static int64_t calFloorDiv64(int64_t a, int64_t b) {
  int64_t q = a / b;
  int64_t r = a % b;
  if (r != 0 && ((r < 0) != (b < 0))) q--;
  return q;
}

static int32_t calPosMod(int32_t a, int32_t m) {
  int32_t r = a % m;
  return (r < 0) ? (r + m) : r;
}

// Compute weekday for a Gregorian date (Sakamoto algorithm, 0 = Mon .. 6 = Sun)
// Kept public because Weather also uses it for Gregorian forecast dates.
uint8_t getCalendarWeekday(uint8_t day, uint8_t month, uint16_t year) {
  static const uint8_t t[12] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
  uint16_t y = year;
  if (month < 3) {
    y = (uint16_t)(y - 1);
  }
  uint8_t dowSun0 = (uint8_t)((y + y / 4 - y / 100 + y / 400 + t[month - 1] + day) % 7);
  return (uint8_t)((dowSun0 + 6) % 7);
}

// 1. Gregorian <-> JDN (Fliegel & Van Flandern)
int32_t calGregorianToJdn(int32_t year, uint8_t month, uint8_t day) {
  int32_t a = (14 - (int32_t)month) / 12;
  int32_t y = year + 4800 - a;
  int32_t m = (int32_t)month + 12 * a - 3;
  return (int32_t)day + (153 * m + 2) / 5 + 365 * y + y / 4 - y / 100 + y / 400 - 32045L;
}

void calJdnToGregorian(int32_t jdn, uint16_t &year, uint8_t &month, uint8_t &day) {
  int32_t a = jdn + 32044L;
  int32_t b = (4 * a + 3) / 146097L;
  int32_t c = a - (146097L * b) / 4;
  int32_t d = (4 * c + 3) / 1461L;
  int32_t e = c - (1461L * d) / 4;
  int32_t m = (5 * e + 2) / 153L;
  int32_t dd = e - (153 * m + 2) / 5 + 1;
  int32_t mm = m + 3 - 12 * (m / 10);
  int32_t yy = 100 * b + d - 4800 + (m / 10);
  if (yy < 1) yy = 1;
  year  = (uint16_t)yy;
  month = (uint8_t)mm;
  day   = (uint8_t)dd;
}

// 2. Julian <-> JDN
int32_t calJulianToJdn(int32_t year, uint8_t month, uint8_t day) {
  int32_t a = (14 - (int32_t)month) / 12;
  int32_t y = year + 4800 - a;
  int32_t m = (int32_t)month + 12 * a - 3;
  return (int32_t)day + (153 * m + 2) / 5 + 365 * y + y / 4 - 32083L;
}

void calJdnToJulian(int32_t jdn, uint16_t &year, uint8_t &month, uint8_t &day) {
  int32_t c = jdn + 32082L;
  int32_t d = (4 * c + 3) / 1461L;
  int32_t e = c - (1461L * d) / 4;
  int32_t m = (5 * e + 2) / 153L;
  int32_t dd = e - (153 * m + 2) / 5 + 1;
  int32_t mm = m + 3 - 12 * (m / 10);
  int32_t yy = d - 4800 + (m / 10);
  if (yy < 1) yy = 1;
  year  = (uint16_t)yy;
  month = (uint8_t)mm;
  day   = (uint8_t)dd;
}

// 3. Islamic (Tabular Civil Hijri) <-> JDN
bool calIsIslamicLeapYear(int32_t year) {
  return calPosMod(11 * year + 14, 30) < 11;
}

int32_t calIslamicToJdn(int32_t year, uint8_t month, uint8_t day) {
  return (int32_t)day + ((59 * ((int32_t)month - 1) + 1) / 2) +
         (year - 1) * 354L + calFloorDiv(3 + 11 * year, 30) +
         (CAL_ISLAMIC_EPOCH_JDN - 1L);
}

void calJdnToIslamic(int32_t jdn, uint16_t &year, uint8_t &month, uint8_t &day) {
  int32_t yy = calFloorDiv(30L * (jdn - CAL_ISLAMIC_EPOCH_JDN) + 10646L, 10631L);
  if (yy < 1) yy = 1;
  while (calIslamicToJdn(yy + 1, 1, 1) <= jdn) yy++;
  while (yy > 1 && calIslamicToJdn(yy, 1, 1) > jdn) yy--;

  int32_t mm = calFloorDiv(jdn - calIslamicToJdn(yy, 1, 1), 29) + 1;
  if (mm < 1) mm = 1;
  if (mm > 12) mm = 12;
  while (mm < 12 && jdn >= calIslamicToJdn(yy, (uint8_t)(mm + 1), 1)) mm++;
  while (mm > 1 && jdn < calIslamicToJdn(yy, (uint8_t)mm, 1)) mm--;

  int32_t dd = jdn - calIslamicToJdn(yy, (uint8_t)mm, 1) + 1;
  year  = (uint16_t)yy;
  month = (uint8_t)mm;
  day   = (uint8_t)dd;
}

// 4. Persian (Solar Hijri / Jalali, 2820-year Birashk cycle) <-> JDN
int32_t calPersianToJdn(int32_t year, uint8_t month, uint8_t day) {
  int32_t epbase = year - ((year >= 0) ? 474L : 473L);
  int32_t epyear = 474L + calPosMod(epbase, 2820L);
  int32_t monthDays = (month <= 7) ? ((int32_t)(month - 1) * 31L)
                                   : ((int32_t)(month - 1) * 30L + 6L);
  return (int32_t)day + monthDays +
         calFloorDiv(epyear * 682L - 110L, 2816L) +
         (epyear - 1L) * 365L +
         calFloorDiv(epbase, 2820L) * 1029983L +
         (CAL_PERSIAN_EPOCH_JDN - 1L);
}

bool calIsPersianLeapYear(int32_t year) {
  return (calPersianToJdn(year + 1, 1, 1) - calPersianToJdn(year, 1, 1)) == 366L;
}

void calJdnToPersian(int32_t jdn, uint16_t &year, uint8_t &month, uint8_t &day) {
  int32_t depoch = jdn - calPersianToJdn(475, 1, 1);
  int32_t cycle  = calFloorDiv(depoch, 1029983L);
  int32_t cyear  = calPosMod(depoch, 1029983L);
  int32_t ycycle;
  if (cyear == 1029982L) {
    ycycle = 2820L;
  } else {
    int32_t aux1 = cyear / 366L;
    int32_t aux2 = cyear % 366L;
    ycycle = (int32_t)calFloorDiv64((int64_t)2134 * aux1 + (int64_t)2816 * aux2 + 2815LL, 1028522LL) + aux1 + 1L;
  }
  int32_t yy = ycycle + 2820L * cycle + 474L;
  if (yy <= 0) yy = 1;
  while (calPersianToJdn(yy + 1, 1, 1) <= jdn) yy++;
  while (yy > 1 && calPersianToJdn(yy, 1, 1) > jdn) yy--;

  int32_t yday = jdn - calPersianToJdn(yy, 1, 1) + 1;
  int32_t mm = (yday <= 186) ? ((yday + 30) / 31) : (((yday - 6) + 29) / 30);
  if (mm < 1) mm = 1;
  if (mm > 12) mm = 12;
  int32_t dd = jdn - calPersianToJdn(yy, (uint8_t)mm, 1) + 1;
  year  = (uint16_t)yy;
  month = (uint8_t)mm;
  day   = (uint8_t)dd;
}

// 5. Hebrew (Dershowitz & Reingold, civil year 1=Tishrei .. 12/13=Elul) <-> JDN
bool calIsHebrewLeapYear(int32_t year) {
  return calPosMod(7 * year + 1, 19) < 7;
}

uint8_t calHebrewMonthsInYear(int32_t year) {
  return calIsHebrewLeapYear(year) ? 13 : 12;
}

static int32_t calHebrewElapsedDays(int32_t year) {
  int64_t monthsElapsed = calFloorDiv64((int64_t)235 * (int64_t)year - 234LL, 19LL);
  int64_t parts = 12084LL + 13753LL * monthsElapsed;
  int64_t day = monthsElapsed * 29LL + calFloorDiv64(parts, 25920LL);
  if ((3LL * (day + 1LL)) % 7LL < 3LL) {
    day += 1LL;
  }
  return (int32_t)day;
}

static int32_t calHebrewNewYearDelay(int32_t year) {
  int32_t ny0 = calHebrewElapsedDays(year - 1);
  int32_t ny1 = calHebrewElapsedDays(year);
  int32_t ny2 = calHebrewElapsedDays(year + 1);
  if (ny2 - ny1 == 356L) return 2;
  if (ny1 - ny0 == 382L) return 1;
  return 0;
}

int32_t calHebrewNewYearJdn(int32_t year) {
  return CAL_HEBREW_EPOCH_JDN + calHebrewElapsedDays(year) + calHebrewNewYearDelay(year);
}

uint8_t calHebrewDaysInMonth(int32_t year, uint8_t month) {
  bool leap = calIsHebrewLeapYear(year);
  int32_t yearDays = calHebrewNewYearJdn(year + 1) - calHebrewNewYearJdn(year);
  bool longCheshvan = ((yearDays % 10) == 5);
  bool shortKislev  = ((yearDays % 10) == 3);
  if (!leap) {
    switch (month) {
      case 1:  return 30; // Tishrei
      case 2:  return longCheshvan ? 30 : 29;
      case 3:  return shortKislev ? 29 : 30;
      case 4:  return 29; // Tevet
      case 5:  return 30; // Shevat
      case 6:  return 29; // Adar
      case 7:  return 30; // Nisan
      case 8:  return 29; // Iyar
      case 9:  return 30; // Sivan
      case 10: return 29; // Tammuz
      case 11: return 30; // Av
      case 12: return 29; // Elul
      default: return 29;
    }
  } else {
    switch (month) {
      case 1:  return 30; // Tishrei
      case 2:  return longCheshvan ? 30 : 29;
      case 3:  return shortKislev ? 29 : 30;
      case 4:  return 29; // Tevet
      case 5:  return 30; // Shevat
      case 6:  return 30; // Adar I
      case 7:  return 29; // Adar II
      case 8:  return 30; // Nisan
      case 9:  return 29; // Iyar
      case 10: return 30; // Sivan
      case 11: return 29; // Tammuz
      case 12: return 30; // Av
      case 13: return 29; // Elul
      default: return 29;
    }
  }
}

int32_t calHebrewToJdn(int32_t year, uint8_t month, uint8_t day) {
  int32_t jdn = calHebrewNewYearJdn(year) + (int32_t)day - 1L;
  for (uint8_t m = 1; m < month; m++) {
    jdn += (int32_t)calHebrewDaysInMonth(year, m);
  }
  return jdn;
}

void calJdnToHebrew(int32_t jdn, uint16_t &year, uint8_t &month, uint8_t &day) {
  int32_t yy = (int32_t)(((int64_t)(jdn - CAL_HEBREW_EPOCH_JDN) * 98496LL) / 35975351LL) + 1L;
  if (yy < 1) yy = 1;
  while (calHebrewNewYearJdn(yy + 1) <= jdn) yy++;
  while (yy > 1 && calHebrewNewYearJdn(yy) > jdn) yy--;

  int32_t rem = jdn - calHebrewNewYearJdn(yy);
  uint8_t maxM = calHebrewMonthsInYear(yy);
  uint8_t mm = 1;
  while (mm < maxM) {
    uint8_t dim = calHebrewDaysInMonth(yy, mm);
    if (rem < (int32_t)dim) break;
    rem -= (int32_t)dim;
    mm++;
  }
  year  = (uint16_t)yy;
  month = mm;
  day   = (uint8_t)(rem + 1);
}

// Unified dispatchers for active calendar system
int32_t calSystemToJdn(CalendarSystem sys, uint16_t year, uint8_t month, uint8_t day) {
  switch (sys) {
    case CAL_SYS_JULIAN:  return calJulianToJdn((int32_t)year, month, day);
    case CAL_SYS_ISLAMIC: return calIslamicToJdn((int32_t)year, month, day);
    case CAL_SYS_PERSIAN: return calPersianToJdn((int32_t)year, month, day);
    case CAL_SYS_HEBREW:  return calHebrewToJdn((int32_t)year, month, day);
    case CAL_SYS_GREGORIAN:
    default:              return calGregorianToJdn((int32_t)year, month, day);
  }
}

void calJdnToSystem(CalendarSystem sys, int32_t jdn, uint16_t &year, uint8_t &month, uint8_t &day) {
  switch (sys) {
    case CAL_SYS_JULIAN:  calJdnToJulian(jdn, year, month, day); break;
    case CAL_SYS_ISLAMIC: calJdnToIslamic(jdn, year, month, day); break;
    case CAL_SYS_PERSIAN: calJdnToPersian(jdn, year, month, day); break;
    case CAL_SYS_HEBREW:  calJdnToHebrew(jdn, year, month, day); break;
    case CAL_SYS_GREGORIAN:
    default:              calJdnToGregorian(jdn, year, month, day); break;
  }
}

uint8_t calGetMonthsInYear(CalendarSystem sys, uint16_t year) {
  if (sys == CAL_SYS_HEBREW) return calHebrewMonthsInYear((int32_t)year);
  return 12;
}

uint8_t calGetDaysInMonth(CalendarSystem sys, uint8_t month, uint16_t year) {
  switch (sys) {
    case CAL_SYS_JULIAN: {
      const uint8_t d[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
      if (month == 2 && (year % 4 == 0)) return 29;
      return (month >= 1 && month <= 12) ? d[month - 1] : 30;
    }
    case CAL_SYS_ISLAMIC:
      if (month == 12) return calIsIslamicLeapYear((int32_t)year) ? 30 : 29;
      return (month & 1U) ? 30 : 29;
    case CAL_SYS_PERSIAN:
      if (month <= 6) return 31;
      if (month <= 11) return 30;
      return calIsPersianLeapYear((int32_t)year) ? 30 : 29;
    case CAL_SYS_HEBREW:
      return calHebrewDaysInMonth((int32_t)year, month);
    case CAL_SYS_GREGORIAN:
    default:
      return getDaysInMonth(month, year);
  }
}

const char* calGetMonthName(CalendarSystem sys, uint8_t month, uint16_t year) {
  uint8_t idx = (month >= 1) ? (uint8_t)(month - 1) : 0;
  switch (sys) {
    case CAL_SYS_ISLAMIC:
      return CAL_MONTH_NAMES_ISLAMIC[(idx < 12) ? idx : 0];
    case CAL_SYS_PERSIAN:
      return CAL_MONTH_NAMES_PERSIAN[(idx < 12) ? idx : 0];
    case CAL_SYS_HEBREW:
      if (calIsHebrewLeapYear((int32_t)year)) {
        return CAL_MONTH_NAMES_HEBREW_LEAP[(idx < 13) ? idx : 0];
      }
      return CAL_MONTH_NAMES_HEBREW_COMMON[(idx < 12) ? idx : 0];
    case CAL_SYS_JULIAN:
    case CAL_SYS_GREGORIAN:
    default:
      return CAL_MONTH_NAMES[(idx < 12) ? idx : 0];
  }
}

// Convert current RTC Gregorian date to the active calendar system
void syncCalendarToRtcToday() {
  int32_t todayJdn = calGregorianToJdn((int32_t)rtcTime.year, rtcTime.month, rtcTime.day);
  uint16_t y = rtcTime.year;
  uint8_t m = rtcTime.month;
  uint8_t d = rtcTime.day;
  calJdnToSystem(calSystem, todayJdn, y, m, d);
  calYear  = y;
  calMonth = m;
}

// Cycle Gregorian -> Julian -> Islamic -> Persian -> Hebrew while keeping equivalent date
void cycleCalendarSystem() {
  int32_t todayJdn = calGregorianToJdn((int32_t)rtcTime.year, rtcTime.month, rtcTime.day);
  uint16_t ty = rtcTime.year;
  uint8_t tm = rtcTime.month, td = rtcTime.day;
  calJdnToSystem(calSystem, todayJdn, ty, tm, td);

  // If viewing today's month, track today; otherwise convert the 15th of viewed month
  int32_t refJdn = (calYear == ty && calMonth == tm)
                     ? todayJdn
                     : calSystemToJdn(calSystem, calYear, calMonth, 15);

  calSystem = (CalendarSystem)(((uint8_t)calSystem + 1U) % CAL_SYS_COUNT);

  uint16_t ny = calYear;
  uint8_t nm = calMonth, nd = 1;
  calJdnToSystem(calSystem, refJdn, ny, nm, nd);
  calYear  = ny;
  calMonth = nm;
}

// Top-right button on Calendar screen showing active calendar system (GRE/JUL/ISL/PER/HEB)
void drawTopRightCalendarSystemIcon() {
  uint16_t col = COLOR_ACCENT;
  if (calSystem == CAL_SYS_JULIAN)       col = COLOR_YELLOW;
  else if (calSystem == CAL_SYS_ISLAMIC) col = COLOR_GREEN;
  else if (calSystem == CAL_SYS_PERSIAN) col = COLOR_WARN;
  else if (calSystem == CAL_SYS_HEBREW)  col = 0x9DFF;

  canvas.fillRoundRect(194, 2, 42, 24, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(194, 2, 42, 24, 6, col);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(col, COLOR_HEX_FILL);
  canvas.drawString(CAL_SYS_CODES[(uint8_t)calSystem], 215, 14);
}

// Draw Calendar screen (SCREEN_CALENDAR) with multi-calendar switcher, year/month buttons, and day grid
void drawCalendarScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();           // Top-left X button to exit to main menu
  drawTopRightCalendarSystemIcon(); // Top-right button to cycle calendar system

  // 1. Year selector row with left/right triangles
  canvas.fillRoundRect(12, 35, 44, 22, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(12, 35, 44, 22, 5, COLOR_ACCENT);
  canvas.fillTriangle(26, 46, 40, 40, 40, 52, COLOR_ACCENT);

  canvas.fillRoundRect(184, 35, 44, 22, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(184, 35, 44, 22, 5, COLOR_ACCENT);
  canvas.fillTriangle(214, 46, 200, 40, 200, 52, COLOR_ACCENT);

  char yearBuf[10];
  snprintf(yearBuf, sizeof(yearBuf), "%u", (unsigned)calYear);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_ACCENT, COLOR_BG);
  canvas.drawString(yearBuf, 120, 46);

  // 2. Month selector row with left/right triangles
  canvas.fillRoundRect(12, 60, 44, 22, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(12, 60, 44, 22, 5, COLOR_ACCENT);
  canvas.fillTriangle(26, 71, 40, 65, 40, 77, COLOR_ACCENT);

  canvas.fillRoundRect(184, 60, 44, 22, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(184, 60, 44, 22, 5, COLOR_ACCENT);
  canvas.fillTriangle(214, 71, 200, 65, 200, 77, COLOR_ACCENT);

  const char* monthLabel = calGetMonthName(calSystem, calMonth, calYear);
  canvas.setTextColor(COLOR_TEXT, COLOR_BG);
  canvas.drawString(monthLabel, 120, 71);

  // 3. Weekday headers (Mo .. Su) and separator line
  canvas.setFont(&fonts::Font0);
  for (int8_t c = 0; c < 7; c++) {
    int16_t cx = (int16_t)(19 + c * 34);
    uint16_t hdrCol = (c >= 5) ? COLOR_RED : COLOR_SUBTEXT;
    canvas.setTextColor(hdrCol, COLOR_BG);
    canvas.drawString(CAL_WEEKDAYS[c], cx, 92);
  }
  canvas.drawLine(6, 100, 234, 100, COLOR_HEX_BORDER);

  // 4. Day grid aligned via exact JDN of day 1 (0 = Mon .. 6 = Sun)
  int32_t firstJdn = calSystemToJdn(calSystem, calYear, calMonth, 1);
  uint8_t firstCol = (uint8_t)calPosMod(firstJdn, 7);
  uint8_t totalDays = calGetDaysInMonth(calSystem, calMonth, calYear);

  // Compute today's date in the active calendar system
  int32_t todayJdn = calGregorianToJdn((int32_t)rtcTime.year, rtcTime.month, rtcTime.day);
  uint16_t todayY = rtcTime.year;
  uint8_t todayM = rtcTime.month;
  uint8_t todayD = rtcTime.day;
  calJdnToSystem(calSystem, todayJdn, todayY, todayM, todayD);

  canvas.setFont(&fonts::Font2);

  char dayBuf[4];
  for (uint8_t d = 1; d <= totalDays; d++) {
    uint8_t cellIdx = (uint8_t)(firstCol + d - 1);
    int8_t row = (int8_t)(cellIdx / 7);
    int8_t col = (int8_t)(cellIdx % 7);

    int16_t cx = (int16_t)(19 + col * 34);
    int16_t cy = (int16_t)(113 + row * 22);

    bool isToday = (calYear == todayY) && (calMonth == todayM) && (d == todayD);

    snprintf(dayBuf, sizeof(dayBuf), "%u", (uint16_t)d);

    if (isToday) {
      canvas.fillRoundRect(cx - 14, cy - 10, 28, 20, 4, COLOR_HEX_ACTIVE);
      canvas.drawRoundRect(cx - 14, cy - 10, 28, 20, 4, COLOR_ACCENT);
      canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_ACTIVE);
      canvas.drawString(dayBuf, cx, cy);
    } else {
      uint16_t dayCol = (col >= 5) ? COLOR_RED : COLOR_TEXT;
      canvas.setTextColor(dayCol, COLOR_BG);
      canvas.drawString(dayBuf, cx, cy);
    }
  }
}

// Handle touch tap on Calendar screen (SCREEN_CALENDAR)
void handleCalendarScreenTap(int16_t x, int16_t y) {
  // Exit to main menu on top-left X tap
  if (x <= 44 && y <= 34) {
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }

  // Top-right button cycles calendar system (Gregorian -> Julian -> Islamic -> Persian -> Hebrew)
  if (x >= 190 && y <= 34) {
    cycleCalendarSystem();
    renderCurrentScreen();
    return;
  }

  // Change year via triangle buttons (tap center to jump to Today)
  if (y >= 35 && y <= 57) {
    if (x >= 10 && x <= 60) {
      if (calYear > 1) calYear--;
      uint8_t maxM = calGetMonthsInYear(calSystem, calYear);
      if (calMonth > maxM) calMonth = maxM;
      renderCurrentScreen();
      return;
    } else if (x >= 180 && x <= 230) {
      if (calYear < 9999) calYear++;
      uint8_t maxM = calGetMonthsInYear(calSystem, calYear);
      if (calMonth > maxM) calMonth = maxM;
      renderCurrentScreen();
      return;
    } else if (x > 60 && x < 180) {
      syncCalendarToRtcToday();
      renderCurrentScreen();
      return;
    }
  }

  // Change month via triangle buttons (tap center to jump to Today)
  if (y >= 60 && y <= 82) {
    if (x >= 10 && x <= 60) {
      if (calMonth > 1) {
        calMonth--;
      } else {
        if (calYear > 1) calYear--;
        calMonth = calGetMonthsInYear(calSystem, calYear);
      }
      renderCurrentScreen();
      return;
    } else if (x >= 180 && x <= 230) {
      uint8_t maxM = calGetMonthsInYear(calSystem, calYear);
      if (calMonth < maxM) {
        calMonth++;
      } else {
        if (calYear < 9999) calYear++;
        calMonth = 1;
      }
      renderCurrentScreen();
      return;
    } else if (x > 60 && x < 180) {
      syncCalendarToRtcToday();
      renderCurrentScreen();
      return;
    }
  }
}

#endif // APP_CALENDAR_H
