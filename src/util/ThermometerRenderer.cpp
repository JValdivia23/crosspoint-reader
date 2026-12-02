#include "ThermometerRenderer.h"

#include <GfxRenderer.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>

#include "fontIds.h"

namespace thermometer_ui {
namespace {

// 7-segment bitmasks:
//   bit 0 = top (a)
//   bit 1 = top-right (b)
//   bit 2 = bottom-right (c)
//   bit 3 = bottom (d)
//   bit 4 = bottom-left (e)
//   bit 5 = top-left (f)
//   bit 6 = middle (g)
uint8_t digitMask(char c) {
  switch (c) {
    case '0': return 0b0111111;
    case '1': return 0b0000110;
    case '2': return 0b1011011;
    case '3': return 0b1001111;
    case '4': return 0b1100110;
    case '5': return 0b1101101;
    case '6': return 0b1111101;
    case '7': return 0b0000111;
    case '8': return 0b1111111;
    case '9': return 0b1101111;
    case '-': return 0b1000000;
    case 'F': return 0b1110001;
    case 'C': return 0b0111001;
    default: return 0;
  }
}

int glyphWidth(char c, int digitW, int stroke) {
  if (c == '.') return stroke + 6;
  if (c == 'o') return stroke * 2 + 8;  // degree ring
  if (c == '%') return digitW * 3 / 4;
  if (c == '-') return digitW * 2 / 3;
  if (c == '1') return digitW * 5 / 8;
  return digitW;
}

int measureBigString(const char* text, int digitW, int stroke, int gap) {
  int total = 0;
  const size_t len = std::strlen(text);
  for (size_t i = 0; i < len; ++i) {
    total += glyphWidth(text[i], digitW, stroke);
    if (i + 1 < len) total += gap;
  }
  return total;
}

void drawSevenSegChar(const GfxRenderer& r, char c, int x, int y, int w, int h, int t) {
  const int rad = std::max(2, t / 3);
  const int midY = y + (h - t) / 2;
  const int halfH = (h - t) / 2;

  if (c == '.') {
    r.fillRoundedRect(x + 2, y + h - t - 1, t + 1, t + 1, rad, Color::Black);
    return;
  }

  if (c == 'o') {
    // Crisp hollow degree ring aligned near top
    const int d = std::max(14, t * 2 + 6);
    const int ringT = std::max(3, t / 2);
    r.fillRoundedRect(x + 2, y + 2, d, d, d / 2, Color::Black);
    r.fillRoundedRect(x + 2 + ringT, y + 2 + ringT, d - ringT * 2, d - ringT * 2, (d - ringT * 2) / 2, Color::White);
    return;
  }

  if (c == '%') {
    const int cw = glyphWidth('%', w, t);
    const int ring = std::max(10, t + 6);
    const int inner = std::max(4, ring - std::max(3, t / 2) * 2);
    const int inset = (ring - inner) / 2;
    r.fillRoundedRect(x, y + 2, ring, ring, ring / 2, Color::Black);
    r.fillRoundedRect(x + inset, y + 2 + inset, inner, inner, inner / 2, Color::White);

    r.fillRoundedRect(x + cw - ring, y + h - ring - 2, ring, ring, ring / 2, Color::Black);
    r.fillRoundedRect(x + cw - ring + inset, y + h - ring - 2 + inset, inner, inner, inner / 2, Color::White);

    r.drawLine(x + cw - 3, y + 4, x + 3, y + h - 4, std::max(3, t * 2 / 3), true);
    return;
  }

  if (c == '1') {
    const int cw = glyphWidth('1', w, t);
    const int rx = x + cw - t;
    r.fillRoundedRect(rx, y, t, h, rad, Color::Black);
    return;
  }

  if (c == '-') {
    const int cw = glyphWidth('-', w, t);
    r.fillRoundedRect(x + 2, midY, cw - 4, t, rad, Color::Black);
    return;
  }

  const uint8_t mask = digitMask(c);
  if (mask == 0) return;

  const int hInset = std::max(1, t / 4);
  const int vGap = std::max(1, t / 5);

  if (mask & 0b0000001) {  // top
    r.fillRoundedRect(x + hInset, y, w - hInset * 2, t, rad, Color::Black);
  }
  if (mask & 0b0000010) {  // top-right
    r.fillRoundedRect(x + w - t, y + vGap, t, halfH - vGap + t / 2, rad, Color::Black);
  }
  if (mask & 0b0000100) {  // bottom-right
    r.fillRoundedRect(x + w - t, midY + vGap, t, h - (midY - y) - vGap, rad, Color::Black);
  }
  if (mask & 0b0001000) {  // bottom
    r.fillRoundedRect(x + hInset, y + h - t, w - hInset * 2, t, rad, Color::Black);
  }
  if (mask & 0b0010000) {  // bottom-left
    r.fillRoundedRect(x, midY + vGap, t, h - (midY - y) - vGap, rad, Color::Black);
  }
  if (mask & 0b0100000) {  // top-left
    r.fillRoundedRect(x, y + vGap, t, halfH - vGap + t / 2, rad, Color::Black);
  }
  if (mask & 0b1000000) {  // middle
    r.fillRoundedRect(x + hInset, midY, w - hInset * 2, t, rad, Color::Black);
  }
}

void drawBigStringCentered(const GfxRenderer& r, int centerX, int y, const char* text, int digitW, int digitH,
                           int stroke, int gap) {
  const int totalW = measureBigString(text, digitW, stroke, gap);
  int x = centerX - totalW / 2;
  const size_t len = std::strlen(text);
  for (size_t i = 0; i < len; ++i) {
    drawSevenSegChar(r, text[i], x, y, digitW, digitH, stroke);
    x += glyphWidth(text[i], digitW, stroke) + gap;
  }
}

void drawTextCenteredInBox(const GfxRenderer& r, int fontId, EpdFontFamily::Style style, int boxX, int boxY, int boxW,
                           int boxH, const char* text, bool black) {
  const int textW = r.getTextWidth(fontId, text, style);
  const int ascender = r.getFontAscenderSize(fontId);
  int inkH = ascender * 3 / 4;
  const auto it = r.getFontMap().find(fontId);
  if (it != r.getFontMap().end()) {
    if (const auto g = it->second.getGlyph('0', style)) {
      inkH = static_cast<int>(g->height);
    }
  }
  const int textX = boxX + (boxW - textW) / 2;
  // Baseline lands at textY + ascender; center [baseline - inkH .. baseline] in [boxY .. boxY + boxH].
  const int textY = boxY + (boxH + inkH) / 2 - ascender;
  r.drawText(fontId, textX, textY, text, black, style);
}

void formatUpdatedText(const SwitchBotReading& reading, const ThermometerViewConfig& cfg, char* buf, size_t cap) {
  if (!reading.valid) {
    std::snprintf(buf, cap, "Listening for SwitchBot BLE...");
    return;
  }

  if (reading.updatedEpoch >= 1704067200) {
    const time_t t = static_cast<time_t>(reading.updatedEpoch);
    struct tm tmLocal {};
    localtime_r(&t, &tmLocal);
    if (cfg.clockFormat == 1) {
      int hour12 = tmLocal.tm_hour % 12;
      if (hour12 == 0) hour12 = 12;
      const char* ampm = tmLocal.tm_hour >= 12 ? "PM" : "AM";
      std::snprintf(buf, cap, "%s %d:%02d %s", cfg.isCachedReading ? "Last seen" : "Updated", hour12, tmLocal.tm_min,
                    ampm);
    } else {
      std::snprintf(buf, cap, "%s %02d:%02d", cfg.isCachedReading ? "Last seen" : "Updated", tmLocal.tm_hour,
                    tmLocal.tm_min);
    }
    return;
  }

  if (!cfg.isScreensaver && cfg.nowMs >= reading.updatedAtMs && reading.updatedAtMs > 0) {
    const uint32_t ageSec = (cfg.nowMs - reading.updatedAtMs) / 1000;
    if (ageSec < 5) {
      std::snprintf(buf, cap, "Updated just now");
    } else if (ageSec < 60) {
      std::snprintf(buf, cap, "Updated %lus ago", static_cast<unsigned long>(ageSec));
    } else {
      std::snprintf(buf, cap, "Updated %lum %lus ago", static_cast<unsigned long>(ageSec / 60),
                    static_cast<unsigned long>(ageSec % 60));
    }
    return;
  }

  std::snprintf(buf, cap, "%s", cfg.isCachedReading ? "Showing last known reading" : "Updated via BLE");
}

}  // namespace

void renderDashboard(const GfxRenderer& renderer, const SwitchBotReading& reading, const ThermometerViewConfig& cfg) {
  renderer.clearScreen();

  const int W = renderer.getScreenWidth();
  const int H = renderer.getScreenHeight();
  const int padX = 28;
  const int contentW = W - padX * 2;
  const int centerX = W / 2;

  // --- Top Header Bar ---
  const int headerY = 26;
  renderer.drawText(UI_12_FONT_ID, padX, headerY, "SWITCHBOT", true, EpdFontFamily::BOLD);

  char modeBadge[24];
  if (cfg.isScreensaver) {
    std::snprintf(modeBadge, sizeof(modeBadge), "SLEEP %um", static_cast<unsigned>(cfg.refreshMinutes));
  } else {
    std::snprintf(modeBadge, sizeof(modeBadge), "LIVE");
  }

  int rightEdge = W - padX;
  if (cfg.deviceBatteryPct >= 0) {
    char batBuf[16];
    std::snprintf(batBuf, sizeof(batBuf), "X4 %d%%", cfg.deviceBatteryPct);
    const int batW = renderer.getTextWidth(UI_10_FONT_ID, batBuf);
    renderer.drawText(UI_10_FONT_ID, rightEdge - batW, headerY + 3, batBuf, true, EpdFontFamily::REGULAR);
    rightEdge -= batW + 14;
  }

  const int badgeTextW = renderer.getTextWidth(SMALL_FONT_ID, modeBadge, EpdFontFamily::BOLD);
  const int badgeW = badgeTextW + 20;
  const int badgeH = 26;
  const int badgeX = rightEdge - badgeW;
  const int badgeY = headerY;
  renderer.fillRoundedRect(badgeX, badgeY, badgeW, badgeH, badgeH / 2, Color::Black);
  drawTextCenteredInBox(renderer, SMALL_FONT_ID, EpdFontFamily::BOLD, badgeX, badgeY, badgeW, badgeH, modeBadge, false);

  renderer.drawLine(padX, headerY + 36, W - padX, headerY + 36, 2, true);

  // --- Hero Temperature Card ---
  const int heroY = 92;
  const int heroH = 290;
  renderer.drawRoundedRect(padX, heroY, contentW, heroH, 2, 18, true);

  const char* heroLabel = cfg.useCelsius ? "TEMPERATURE (CELSIUS)" : "TEMPERATURE (FAHRENHEIT)";
  renderer.drawCenteredText(UI_10_FONT_ID, heroY + 22, heroLabel, true, EpdFontFamily::BOLD);

  if (reading.valid) {
    const float primary = cfg.useCelsius ? reading.tempC : reading.tempF();
    const float secondary = cfg.useCelsius ? reading.tempF() : reading.tempC;

    char bigTemp[20];
    std::snprintf(bigTemp, sizeof(bigTemp), "%.1fo%c", primary, cfg.useCelsius ? 'C' : 'F');

    const int len = static_cast<int>(std::strlen(bigTemp));
    const int digitW = (len >= 7) ? 50 : (len == 6 ? 58 : 66);
    const int digitH = (len >= 7) ? 98 : (len == 6 ? 114 : 126);
    const int stroke = (len >= 7) ? 11 : 13;
    const int gap = (len >= 7) ? 10 : 12;

    const int bigY = heroY + 66 + (126 - digitH) / 2;
    drawBigStringCentered(renderer, centerX, bigY, bigTemp, digitW, digitH, stroke, gap);

    // Subtle alternate-unit capsule underneath (optically centered)
    char altBuf[32];
    std::snprintf(altBuf, sizeof(altBuf), "%.1f °%c", secondary, cfg.useCelsius ? 'F' : 'C');
    const int altW = renderer.getTextWidth(UI_12_FONT_ID, altBuf, EpdFontFamily::REGULAR);
    const int pillW = altW + 40;
    const int pillH = 42;
    const int pillX = centerX - pillW / 2;
    const int pillY = heroY + heroH - pillH - 18;
    renderer.drawRoundedRect(pillX, pillY, pillW, pillH, 1, pillH / 2, true);
    drawTextCenteredInBox(renderer, UI_12_FONT_ID, EpdFontFamily::REGULAR, pillX, pillY, pillW, pillH, altBuf, true);
  } else {
    renderer.drawCenteredText(UI_12_FONT_ID, heroY + 118, "Scanning for SwitchBot...", true, EpdFontFamily::BOLD);
    renderer.drawCenteredText(UI_10_FONT_ID, heroY + 158, "Waiting for BLE broadcast (W3400010)", true,
                              EpdFontFamily::REGULAR);
  }

  // --- Metric Cards Row (Humidity & Sensor Battery) ---
  const int cardGap = 18;
  const int cardY = heroY + heroH + 24;
  const int cardH = 166;
  const int cardW = (contentW - cardGap) / 2;

  // Left card: Humidity
  renderer.drawRoundedRect(padX, cardY, cardW, cardH, 2, 16, true);
  const char* humTitle = "HUMIDITY";
  const int humTitleW = renderer.getTextWidth(UI_10_FONT_ID, humTitle, EpdFontFamily::BOLD);
  renderer.drawText(UI_10_FONT_ID, padX + (cardW - humTitleW) / 2, cardY + 20, humTitle, true, EpdFontFamily::BOLD);

  if (reading.valid) {
    char humBuf[12];
    std::snprintf(humBuf, sizeof(humBuf), "%u%%", static_cast<unsigned>(reading.humidity));
    drawBigStringCentered(renderer, padX + cardW / 2, cardY + 66, humBuf, 34, 62, 8, 8);
  } else {
    drawBigStringCentered(renderer, padX + cardW / 2, cardY + 66, "--", 34, 62, 8, 8);
  }

  // Right card: Sensor Battery
  const int rightCardX = padX + cardW + cardGap;
  renderer.drawRoundedRect(rightCardX, cardY, cardW, cardH, 2, 16, true);
  const char* batTitle = "SENSOR BAT";
  const int batTitleW = renderer.getTextWidth(UI_10_FONT_ID, batTitle, EpdFontFamily::BOLD);
  renderer.drawText(UI_10_FONT_ID, rightCardX + (cardW - batTitleW) / 2, cardY + 20, batTitle, true,
                    EpdFontFamily::BOLD);

  if (reading.valid && reading.hasBattery) {
    char sbatBuf[12];
    std::snprintf(sbatBuf, sizeof(sbatBuf), "%u%%", static_cast<unsigned>(reading.battery));
    const int bw = (reading.battery >= 100) ? 28 : 34;
    drawBigStringCentered(renderer, rightCardX + cardW / 2, cardY + 66, sbatBuf, bw, 62, 7, 7);
  } else {
    drawBigStringCentered(renderer, rightCardX + cardW / 2, cardY + 66, "--", 34, 62, 8, 8);
  }

  // --- Sensor Metadata Footer Card ---
  const int infoY = cardY + cardH + 24;
  const int infoH = 112;
  renderer.drawRoundedRect(padX, infoY, contentW, infoH, 1, 14, true);

  char line1[64];
  if (reading.valid && reading.mac[0] != '\0') {
    if (cfg.sensorCount > 1) {
      std::snprintf(line1, sizeof(line1), "Sensor %d/%d  •  %s", cfg.sensorIndex + 1, cfg.sensorCount, reading.mac);
    } else {
      std::snprintf(line1, sizeof(line1), "Sensor  %s", reading.mac);
    }
  } else {
    std::snprintf(line1, sizeof(line1), "SwitchBot Outdoor Meter (BLE)");
  }
  renderer.drawCenteredText(UI_10_FONT_ID, infoY + 18, line1, true, EpdFontFamily::BOLD);

  char line2[64];
  formatUpdatedText(reading, cfg, line2, sizeof(line2));
  if (reading.valid && reading.rssi != 0) {
    char line2Full[80];
    std::snprintf(line2Full, sizeof(line2Full), "%s  •  %d dBm", line2, static_cast<int>(reading.rssi));
    renderer.drawCenteredText(UI_10_FONT_ID, infoY + 52, line2Full, true, EpdFontFamily::REGULAR);
  } else {
    renderer.drawCenteredText(UI_10_FONT_ID, infoY + 52, line2, true, EpdFontFamily::REGULAR);
  }

  if (cfg.syncLine && cfg.syncLine[0] != '\0') {
    renderer.drawCenteredText(SMALL_FONT_ID, infoY + 84, cfg.syncLine, true, EpdFontFamily::BOLD);
  } else if (cfg.sensorCount > 1 && !cfg.isScreensaver) {
    renderer.drawCenteredText(SMALL_FONT_ID, infoY + 84, "Use Up / Down to switch sensor", true,
                              EpdFontFamily::REGULAR);
  }

  // --- Bottom Hint (Screensaver Mode) ---
  if (cfg.isScreensaver) {
    char hint[72];
    std::snprintf(hint, sizeof(hint), "Auto-updates every %u min  •  Press Power to wake",
                  static_cast<unsigned>(cfg.refreshMinutes));
    renderer.drawCenteredText(UI_10_FONT_ID, H - 52, hint, true, EpdFontFamily::REGULAR);
  }
}

}  // namespace thermometer_ui
