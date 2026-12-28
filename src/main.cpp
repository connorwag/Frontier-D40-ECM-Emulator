// Frontier ECM emulator - M5Stack Dial (ESP32-S3) + CAN transceiver
// 2014 Nissan Frontier D40, 500 kbps, 11-bit IDs.
//
// Sends the seven frames the stock ECM sends, built from the warm-idle log
// (idle_warm.csv, 24 Dec 2026), with every rolling counter stepping:
//   10 ms : 0x160, 0x180, 0x182, 0x1F9
//   100 ms: 0x551, 0x580, 0x6E2
// and, when a gear is picked in the menu, two gearbox (TCM) frames:
//   10 ms : 0x174      60 ms: 0x421
//
// Controls
//   Button (short press)   : start / stop transmitting. Starts STOPPED.
//   Button (hold ~1 s)     : open / close the test menu
//   Turn the dial          : RPM sent in 0x180 and 0x1F9 (0-3000, 50 per click)
//
// Test menu: turn to select, short press to change. Not saved at power-off.
//   MODE   IDLE   = warm idle, RPM from the dial (default)
//          KEY-ON = key on, engine off, copied from keyon_engineoff.csv
//   CEL    AUTO / ON / OFF = check engine bit (0x551 b3 0x20). AUTO follows
//          the mode: off in IDLE, on in KEY-ON
//   FAN    OFF / 1 / 2 / 3 = fan request, top two bits of 0x1F9 byte 0.
//          Confirmed on the truck: 1 = low, 2 = high
//   TEMP   AUTO / 40..120 degC = coolant temperature, 0x551 byte 0. AUTO
//          follows the mode: 85 in IDLE, 13 in KEY-ON
//   GEAR   OFF / P / R / N / D = shifter position (0x421) and range (0x174).
//          For use with the gearbox unpowered (fuses F19 and 22 out). BUSY =
//          the real gearbox is on the bus, so these two are not sent
//   0x...  turns each frame on or off
//
// Screen shows: TX on/off (coloured band), RPM, the ABS/VDC status, frames
// received per second and CAN health (full error counters are on serial).
// ABS/VDC status is 0x354 byte 4 (0x00 = normal, 0x2A = self-test for ~2 s
// after key-on, 0xA0 = ECM missing).
// If a real 0x180 is seen on the bus (ECM still plugged in) transmitting is
// switched off and stays off until the button is pressed again.
//
// Serial (115200): a status line once a second, plus each RPM and VDC
// status change.
//
// ONLY use with the ECM unplugged and the engine not running.

#include <Arduino.h>
#include <M5Dial.h>
#include "driver/twai.h"

// ---- CAN pins: match the wiring of your transceiver ----------------------
// Port B on the Dial is G1/G2. If your Zombieverter-Dial-Display build uses
// different pins or the opposite TX/RX order, copy those values here.
static const gpio_num_t CAN_TX_PIN = GPIO_NUM_2;
static const gpio_num_t CAN_RX_PIN = GPIO_NUM_1;

// ---- Values sent ---------------------------------------------------------
static volatile int  g_rpm        = 700;    // warm idle in the logs: ~700 rpm
static const int     COOLANT_C    = 85;     // 0x551 b0 = degC + 40
static volatile bool g_txEnabled  = false;
static volatile long g_encPos     = 56;     // raw encoder counts, for the log

// The Dial's encoder gives 4 counts per click (same as Zombieverter-Dial-Display)
static const int ENC_COUNTS_PER_CLICK = 4;
static const int RPM_PER_CLICK        = 50;
static const int RPM_MAX              = 3000;

// 0x6E2 bytes 3-4 depend on the 1..10 index sent in byte 5 (warm idle values)
static const uint8_t k6E2[10][2] = {
  {0x00, 0x51}, {0x00, 0x6B}, {0x0A, 0xBE}, {0x00, 0x00}, {0x00, 0x09},
  {0x00, 0x42}, {0x00, 0x09}, {0x00, 0x04}, {0x00, 0x00}, {0x00, 0x00},
};

// The same for key on, engine off
static const uint8_t k6E2KeyOn[10][2] = {
  {0x00, 0x00}, {0x00, 0x35}, {0x00, 0x00}, {0x00, 0x00}, {0x00, 0x12},
  {0x00, 0x00}, {0x00, 0x12}, {0x00, 0x00}, {0x00, 0x00}, {0x00, 0x00},
};

// ---- Test options (menu) -------------------------------------------------
static const int      FRAME_COUNT  = 9;
static const uint16_t kFrameIds[FRAME_COUNT] = {0x160, 0x180, 0x182, 0x1F9, 0x551, 0x580, 0x6E2,
                                                0x174, 0x421};
static const int      FIRST_GEAR_FRAME = 7;        // these need a gear picked
static const uint16_t ALL_FRAMES   = (1 << FRAME_COUNT) - 1;
static volatile uint16_t g_frameMask = ALL_FRAMES;  // bit n = kFrameIds[n] is sent
static volatile bool    g_keyOnMode = false;       // true = key on, engine off

enum { CEL_AUTO, CEL_ON, CEL_OFF };
static const char *const kCelNames[3] = {"AUTO", "ON", "OFF"};
static volatile uint8_t g_cel = CEL_AUTO;          // 0x551 byte 3 bit 0x20
static const char *const kFanNames[4] = {"OFF", "1", "2", "3"};
static volatile uint8_t g_fan = 0;                 // 0x1F9 byte 0 bits 7-6

static const uint8_t kTemps[8] = {0, 40, 60, 80, 90, 100, 110, 120};   // 0 = AUTO
static volatile uint8_t g_tempIdx = 0;             // 0x551 byte 0 = degC + 40

static const char *const kGearNames[5] = {"OFF", "P", "R", "N", "D"};
static const uint8_t k421[5] = {0x00, 0x08, 0x10, 0x18, 0x20};         // 0x421 byte 0
static const uint8_t k174[5] = {0x00, 0xAA, 0x99, 0xAA, 0x11};         // 0x174 byte 3
static volatile uint8_t g_gear = 0;                // 0 = gearbox frames not sent

static int sentRpm() { return g_keyOnMode ? 0 : g_rpm; }

// ---- Stats shared with the UI --------------------------------------------
static volatile uint32_t g_txOk = 0, g_txFail = 0, g_rxCount = 0;
static volatile uint32_t g_lastRxAt = 0;     // millis() of the last frame received
static volatile int      g_vdcStatus = -1;   // last 0x354 byte 4, -1 = not seen
static volatile bool     g_ecmSeen = false;  // real ECM detected on the bus
static volatile uint32_t g_ecmSeenAt = 0;
static volatile bool     g_gearboxSeen = false;  // real gearbox detected on the bus
static volatile uint32_t g_gearboxSeenAt = 0;

// VDC status changes, passed from the CAN task to loop() for printing
struct VdcEvent { uint32_t ms; int from, to; bool tx; };   // -1 = no 0x354
static QueueHandle_t g_vdcEvents = nullptr;

static void setVdcStatus(int v) {
  if (v == g_vdcStatus) return;
  VdcEvent e = { millis(), g_vdcStatus, v, g_txEnabled };
  g_vdcStatus = v;
  if (g_vdcEvents) xQueueSend(g_vdcEvents, &e, 0);
}

static bool frameEnabled(uint32_t id) {
  for (int i = 0; i < FRAME_COUNT; i++)
    if (kFrameIds[i] == id) return g_frameMask & (1 << i);
  return false;
}

static bool sendFrame(uint32_t id, const uint8_t *data, uint8_t len) {
  if (!frameEnabled(id)) return true;   // switched off in the menu
  twai_message_t m = {};
  m.identifier = id;
  m.data_length_code = len;
  memcpy(m.data, data, len);
  if (twai_transmit(&m, 0) == ESP_OK) { g_txOk++; return true; }
  g_txFail++;
  return false;
}

// Empties the TX queue and moves the unsent frames from "sent" to "failed".
// One frame may already be in the CAN controller and can't be recalled.
static void dropQueuedFrames() {
  twai_status_info_t st;
  if (twai_get_status_info(&st) == ESP_OK && st.msgs_to_tx > 1) {
    g_txOk   -= st.msgs_to_tx - 1;
    g_txFail += st.msgs_to_tx - 1;
  }
  twai_clear_transmit_queue();
}

// Builds and sends one 10 ms cycle (and the 100 ms frames every 10th cycle).
static void sendCycle(uint32_t cycle) {
  static uint8_t c16 = 0;     // 0x180 b6 / 0x182 b5 low-nibble counter
  static uint8_t c551 = 0;    // 0x551 b1 counter
  static uint8_t c4 = 0;      // 0x580 b3 / 0x6E2 b2 2-bit counter
  static uint8_t c10 = 0;     // 0x6E2 b5 counter (1..10) << 2

  const bool keyOn = g_keyOnMode;            // same mode for the whole cycle
  uint16_t rpmRaw = (uint16_t)(sentRpm() * 8);   // raw / 8 = rpm
  uint8_t rH = rpmRaw >> 8, rL = rpmRaw & 0xFF;

  // 0x160 (7 bytes) - static snapshot
  const uint8_t f160[7]  = {0x32, 0x93, 0x8F, 0x00, 0x08, 0xFF, 0xE8};
  const uint8_t f160k[7] = {0x45, 0x85, 0x0A, 0x00, 0x08, 0xFF, 0xE0};
  sendFrame(0x160, keyOn ? f160k : f160, 7);

  // 0x180 - RPM b0-b1, counter in b6 low nibble, brake bit (b7 bit0) = 0
  uint8_t f180[8] = {rH, rL, 0x38, 0xF3, 0x29, 0x00, (uint8_t)(0x30 | c16), 0x10};
  if (keyOn) { f180[2] = 0x50; f180[3] = 0xA4; f180[4] = 0x58; }
  sendFrame(0x180, f180, 8);

  // 0x182 - counter in b5 low nibble, brake bit (b6 bit6) = 0
  uint8_t f182[8] = {0xFF, 0x00, 0x00, 0x00, 0x00, (uint8_t)(0x10 | c16), 0x00, 0xCA};
  if (keyOn) { f182[5] = 0x30 | c16; f182[6] = 0x01; f182[7] = 0x16; }
  sendFrame(0x182, f182, 8);

  // 0x1F9 - engine running flag 0x20 in b0, RPM copy in b2-b3 (all 0 at key-on)
  uint8_t f1F9[8] = {0x20, 0x00, rH, rL, 0x00, 0x00, 0x00, 0x00};
  if (keyOn) f1F9[0] = 0x00;
  f1F9[0] |= g_fan << 6;
  sendFrame(0x1F9, f1F9, 8);

  // Gearbox frames. 0x174: range in b3, counter in b4. 0x421: shifter in b0
  const uint8_t gear = g_gear;
  if (gear && !g_gearboxSeen) {
    const uint8_t f174[8] = {0xFF, 0xE7, 0x1C, k174[gear], c16, 0x00, 0x00, 0x00};
    sendFrame(0x174, f174, 8);
    if (cycle % 6 == 0) {
      const uint8_t f421[3] = {k421[gear], 0x00, 0x00};
      sendFrame(0x421, f421, 3);
    }
  }

  c16 = (c16 + 1) & 0x0F;

  if (cycle % 10 == 0) {
    // 0x551 - coolant b0, counter b1
    uint8_t f551[8] = {(uint8_t)(COOLANT_C + 40), c551, 0x00, 0x80, 0x00, 0x02, 0x80, 0xFF};
    if (keyOn) { f551[0] = 0x35; f551[1] = 0x00; f551[3] = 0xA0; f551[5] = 0x00; }
    const uint8_t temp = g_tempIdx;
    if (temp) f551[0] = kTemps[temp] + 40;
    const uint8_t cel = g_cel;
    if (cel == CEL_ON)  f551[3] |= 0x20;
    if (cel == CEL_OFF) f551[3] &= ~0x20;
    sendFrame(0x551, f551, 8);

    // 0x580 - static idle values, 2-bit counter in b3 (0,2,4,6)
    uint8_t f580[8] = {0x00, 0xC8, 0x40, (uint8_t)(c4 << 1), 0x00, 0x30, 0x00, 0x19};
    if (keyOn) { f580[1] = 0x00; f580[2] = 0x41; }
    sendFrame(0x580, f580, 8);

    // 0x6E2 - 2-bit counter in b2 (0x7C..0x7F), index 1..10 <<2 in b5,
    // b3-b4 are the value for that index
    uint8_t f6E2[8] = {0x00, 0x00, (uint8_t)(0x7C | c4), k6E2[c10][0], k6E2[c10][1],
                       (uint8_t)((c10 + 1) << 2), 0x00, 0x00};
    if (keyOn) {
      f6E2[2] = 0x78 | c4;
      f6E2[3] = k6E2KeyOn[c10][0];
      f6E2[4] = k6E2KeyOn[c10][1];
    }
    sendFrame(0x6E2, f6E2, 8);

    c551++;
    c4 = (c4 + 1) & 0x03;
    c10 = (c10 + 1) % 10;
  }
}

// CAN task: fixed 10 ms period on core 0, independent of the display.
static void canTask(void *) {
  TickType_t last = xTaskGetTickCount();
  uint32_t cycle = 0;
  bool wasTx = false;
  uint32_t vdcSeenAt = 0;
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(10));

    // Drain received frames: count them, watch 0x354 and a real 0x180.
    twai_message_t rx;
    while (twai_receive(&rx, 0) == ESP_OK) {
      g_rxCount++;
      g_lastRxAt = millis();
      if (rx.identifier == 0x354 && rx.data_length_code > 4) {
        vdcSeenAt = millis();
        setVdcStatus(rx.data[4]);
      }
      if (rx.identifier == 0x180) {
        g_ecmSeen = true;
        g_ecmSeenAt = millis();
        g_txEnabled = false;   // stays off until the button is pressed again
      }
      if (rx.identifier == 0x174 || rx.identifier == 0x421) {
        g_gearboxSeen = true;
        g_gearboxSeenAt = millis();
        g_gear = 0;            // stays off until picked again
      }
    }
    // TWAI does not receive its own frames, so any 0x180 here is a real ECM
    // and any 0x174 or 0x421 a real gearbox.
    if (g_ecmSeen && millis() - g_ecmSeenAt > 2000) g_ecmSeen = false;
    if (g_gearboxSeen && millis() - g_gearboxSeenAt > 2000) g_gearboxSeen = false;

    // 0x354 normally comes every 40 ms; silence means key off / bus asleep
    if (g_vdcStatus >= 0 && millis() - vdcSeenAt > 1000) setVdcStatus(-1);

    const bool tx = g_txEnabled && !g_ecmSeen;
    if (wasTx && !tx) dropQueuedFrames();   // TX just turned off
    wasTx = tx;

    twai_status_info_t st;
    if (twai_get_status_info(&st) != ESP_OK) continue;

    // Bus-off recovery: BUS_OFF -> RECOVERING -> STOPPED -> RUNNING
    if (st.state == TWAI_STATE_BUS_OFF) {
      dropQueuedFrames();
      twai_initiate_recovery();
      continue;
    }
    if (st.state == TWAI_STATE_STOPPED) {
      twai_clear_transmit_queue();
      twai_start();
      continue;
    }
    if (st.state != TWAI_STATE_RUNNING) continue;

    if (tx) {
      // Frames still queued from the last cycle were not acknowledged (bus
      // asleep or unplugged). Drop them so they can't go out in a burst later.
      if (st.msgs_to_tx > 1) dropQueuedFrames();
      sendCycle(cycle++);
    }
  }
}

static const char *stateName(twai_state_t s) {
  switch (s) {
    case TWAI_STATE_STOPPED:    return "STOPPED";
    case TWAI_STATE_RUNNING:    return "RUNNING";
    case TWAI_STATE_BUS_OFF:    return "BUS OFF";
    case TWAI_STATE_RECOVERING: return "RECOVER";
    default:                    return "?";
  }
}

static const char *vdcName(int s) {
  switch (s) {
    case 0x00: return "OK";
    case 0x2A: return "SELF-TEST";
    case 0xA0: return "FAULT";
    default:   return "";
  }
}

static void vdcText(char *out, size_t size, int s) {
  if (s < 0) snprintf(out, size, "--");
  else snprintf(out, size, "%02X %s", s, vdcName(s));
}

// All printing is done here, never in loop(): a serial write can block when
// USB is connected but no terminal is open, and that froze the knob and button.
// Each line goes out in a single write: the USB driver can drop pieces of a
// line that is built from several small ones.
static void serialTask(void *) {
  int lastRpm = g_rpm;
  bool lastTx = false, lastKeyOn = false;
  uint16_t lastMask = ALL_FRAMES;
  uint8_t lastCel = CEL_AUTO, lastFan = 0, lastTemp = 0, lastGear = 0;
  uint32_t lastStatus = millis();
  for (;;) {
    const int rpm = g_rpm;
    if (rpm != lastRpm) {
      lastRpm = rpm;
      Serial.printf("encoder %ld  rpm %d\n", (long)g_encPos, rpm);
    }

    // TX, mode and frame changes, stamped like the VDC changes
    const bool tx = g_txEnabled, keyOn = g_keyOnMode;
    const uint16_t mask = g_frameMask;
    const uint8_t cel = g_cel, fan = g_fan, temp = g_tempIdx, gear = g_gear;
    if (tx != lastTx || keyOn != lastKeyOn || mask != lastMask || cel != lastCel || fan != lastFan ||
        temp != lastTemp || gear != lastGear) {
      const uint32_t t = millis();
      char line[160], tempText[8] = "AUTO";
      if (temp) snprintf(tempText, sizeof(tempText), "%d", kTemps[temp]);
      int n = snprintf(line, sizeof(line), "[%lu.%03lu] TX %s  MODE %s  CEL %s  FAN %s  TEMP %s  GEAR %s  FRAMES%s",
                       (unsigned long)(t / 1000), (unsigned long)(t % 1000),
                       tx ? "ON" : "OFF", keyOn ? "KEY-ON" : "IDLE", kCelNames[cel], kFanNames[fan], tempText, kGearNames[gear],
                       mask ? "" : " none");
      for (int i = 0; i < (gear ? FRAME_COUNT : FIRST_GEAR_FRAME); i++)
        if (mask & (1 << i)) n += snprintf(line + n, sizeof(line) - n, " %03X", kFrameIds[i]);
      Serial.printf("%s\n", line);
      lastTx = tx; lastKeyOn = keyOn; lastMask = mask;
      lastCel = cel; lastFan = fan; lastTemp = temp; lastGear = gear;
    }

    // Every VDC status change, stamped with seconds since power-up
    VdcEvent e;
    while (xQueueReceive(g_vdcEvents, &e, 0) == pdTRUE) {
      char from[16], to[16];
      vdcText(from, sizeof(from), e.from);
      vdcText(to, sizeof(to), e.to);
      Serial.printf("[%lu.%03lu] VDC %s -> %s  (TX %s)\n", (unsigned long)(e.ms / 1000),
                    (unsigned long)(e.ms % 1000), from, to, e.tx ? "ON" : "OFF");
    }

    // Status line once a second
    if (millis() - lastStatus >= 1000) {
      lastStatus = millis();
      twai_status_info_t st = {};
      const bool drv = twai_get_status_info(&st) == ESP_OK;
      Serial.printf("TX %s%s  %s  %s rpm %d  sent %lu  fail %lu  TEC %lu  REC %lu  rx %lu\n",
                    g_txEnabled ? "ON" : "OFF", g_ecmSeen ? " (ECM ON BUS)" : "",
                    drv ? stateName(st.state) : "NO DRIVER",
                    keyOn ? "KEY-ON" : "IDLE", sentRpm(),
                    (unsigned long)g_txOk, (unsigned long)g_txFail,
                    (unsigned long)st.tx_error_counter, (unsigned long)st.rx_error_counter,
                    (unsigned long)g_rxCount);
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// The screen is drawn off-screen and pushed in one go, so it doesn't flicker.
static M5Canvas canvas(&M5Dial.Display);

static void drawScreen(float rxRate) {
  auto &d = canvas;
  char buf[32];
  d.fillScreen(TFT_BLACK);

  // Coloured band: TX state
  const uint16_t band = g_ecmSeen ? TFT_RED : (g_txEnabled ? TFT_GREEN : TFT_ORANGE);
  d.fillRect(0, 0, 240, 66, band);
  d.setTextColor(g_ecmSeen ? TFT_WHITE : TFT_BLACK);
  d.setFont(g_ecmSeen ? &fonts::FreeSansBold12pt7b : &fonts::FreeSansBold18pt7b);
  d.drawString(g_ecmSeen ? "ECM ON BUS" : (g_txEnabled ? "TX ON" : "TX OFF"), 120, 42);

  // RPM
  d.setTextColor(TFT_WHITE);
  d.setFont(&fonts::FreeSansBold24pt7b);
  d.drawString(String(sentRpm()), 120, 96);
  d.setFont(&fonts::FreeSansBold9pt7b);
  if (g_keyOnMode) d.setTextColor(TFT_YELLOW);
  d.drawString(g_keyOnMode ? "KEY ON, ENGINE OFF" : "RPM", 120, 126);

  // ABS/VDC status
  const int vdc = g_vdcStatus;
  uint16_t col = TFT_YELLOW;   // must be 16-bit: 32-bit values are read as RGB888
  if (vdc < 0)          { snprintf(buf, sizeof(buf), "VDC --"); col = TFT_LIGHTGREY; }
  else if (vdc == 0x2A) { snprintf(buf, sizeof(buf), "VDC SELF-TEST"); }
  else                  { snprintf(buf, sizeof(buf), "VDC %02X %s", vdc, vdcName(vdc)); }
  if (vdc == 0x00) col = TFT_GREEN;
  if (vdc == 0xA0) col = TFT_RED;
  d.setTextColor(col);
  d.setFont(&fonts::FreeSansBold12pt7b);
  d.drawString(buf, 120, 152);

  d.setTextColor(TFT_WHITE);
  // Yellow = something is not at its default
  const int changes = (g_cel != CEL_AUTO) + (g_fan != 0) + (g_tempIdx != 0) + (g_gear != 0);
  d.setTextColor(TFT_YELLOW);
  if (g_frameMask != ALL_FRAMES) {
    snprintf(buf, sizeof(buf), "%d OF %d FRAMES", __builtin_popcount(g_frameMask), FRAME_COUNT);
  } else if (changes > 2) {
    snprintf(buf, sizeof(buf), "%d TESTS SET", changes);
  } else if (changes) {
    int n = 0;
    if (g_cel != CEL_AUTO) n += snprintf(buf + n, sizeof(buf) - n, "CEL %s ", kCelNames[g_cel]);
    if (g_fan)             n += snprintf(buf + n, sizeof(buf) - n, "FAN %s ", kFanNames[g_fan]);
    if (g_tempIdx)         n += snprintf(buf + n, sizeof(buf) - n, "%d C ", kTemps[g_tempIdx]);
    if (g_gear)            n += snprintf(buf + n, sizeof(buf) - n, "GEAR %s ", kGearNames[g_gear]);
    buf[n - 1] = 0;   // trailing space
  } else {
    snprintf(buf, sizeof(buf), "RX %.0f/s", rxRate);
    d.setTextColor(TFT_WHITE);
  }
  d.drawString(buf, 120, 181);

  // CAN health: 96 is the controller's own error-warning level. "OK" needs
  // proof of a live bus: frames received in the last second, or ours being
  // acknowledged. An idle controller with nothing connected has no errors.
  const bool rxAlive = g_rxCount > 0 && millis() - g_lastRxAt < 1000;
  const bool sending = g_txEnabled && !g_ecmSeen && g_frameMask != 0;
  twai_status_info_t st = {};
  const bool drv = twai_get_status_info(&st) == ESP_OK;
  col = TFT_RED;
  if (!drv)                               snprintf(buf, sizeof(buf), "NO CAN");
  else if (st.state != TWAI_STATE_RUNNING) snprintf(buf, sizeof(buf), "%s", stateName(st.state));
  else if (!rxAlive && st.tx_error_counter >= 96) snprintf(buf, sizeof(buf), "NO REPLY");
  else if (st.tx_error_counter >= 96)     snprintf(buf, sizeof(buf), "TEC %lu", (unsigned long)st.tx_error_counter);
  else if (st.rx_error_counter >= 96)     snprintf(buf, sizeof(buf), "REC %lu", (unsigned long)st.rx_error_counter);
  else if (!rxAlive && !sending)        { snprintf(buf, sizeof(buf), "NO TRAFFIC"); col = TFT_YELLOW; }
  else                                  { snprintf(buf, sizeof(buf), "CAN OK"); col = TFT_GREEN; }
  d.setTextColor(col);
  d.drawString(buf, 120, 209);
}

// ---- Test menu -----------------------------------------------------------
enum { ITEM_TX, ITEM_MODE, ITEM_CEL, ITEM_FAN, ITEM_TEMP, ITEM_GEAR, ITEM_FRAME0,
       ITEM_EXIT = ITEM_FRAME0 + FRAME_COUNT, ITEM_COUNT };
static bool s_menuOpen  = false;
static int  s_menuItem  = 0;
static long s_rpmEncPos = 0;    // dial position to go back to when the menu closes

static void openMenu() {
  s_rpmEncPos = M5Dial.Encoder.read();
  s_menuItem = 0;
  s_menuOpen = true;
  M5Dial.Encoder.write(0);
}

static void closeMenu() {
  s_menuOpen = false;
  M5Dial.Encoder.write(s_rpmEncPos);
}

static void pressMenuItem() {
  if (s_menuItem == ITEM_TX)        g_txEnabled = !g_txEnabled;
  else if (s_menuItem == ITEM_MODE) g_keyOnMode = !g_keyOnMode;
  else if (s_menuItem == ITEM_CEL)  g_cel = (g_cel + 1) % 3;
  else if (s_menuItem == ITEM_FAN)  g_fan = (g_fan + 1) % 4;
  else if (s_menuItem == ITEM_TEMP) g_tempIdx = (g_tempIdx + 1) % 8;
  else if (s_menuItem == ITEM_GEAR) { if (!g_gearboxSeen) g_gear = (g_gear + 1) % 5; }
  else if (s_menuItem == ITEM_EXIT) closeMenu();
  else g_frameMask = g_frameMask ^ (1 << (s_menuItem - ITEM_FRAME0));
}

static void drawMenu() {
  auto &d = canvas;
  d.fillScreen(TFT_BLACK);
  d.fillRect(0, 98, 240, 44, TFT_WHITE);   // selected line
  for (int row = -2; row <= 2; row++) {
    const int item = s_menuItem + row;
    if (item < 0 || item >= ITEM_COUNT) continue;
    char buf[24];
    uint16_t col = TFT_WHITE;
    if (item == ITEM_TX) {
      snprintf(buf, sizeof(buf), "TX %s", g_txEnabled ? "ON" : "OFF");
      col = g_txEnabled ? TFT_GREEN : TFT_ORANGE;
    } else if (item == ITEM_MODE) {
      snprintf(buf, sizeof(buf), "%s", g_keyOnMode ? "KEY-ON" : "IDLE");
      if (g_keyOnMode) col = TFT_YELLOW;
    } else if (item == ITEM_CEL) {
      snprintf(buf, sizeof(buf), "CEL %s", kCelNames[g_cel]);
      if (g_cel != CEL_AUTO) col = TFT_YELLOW;
    } else if (item == ITEM_FAN) {
      snprintf(buf, sizeof(buf), "FAN %s", kFanNames[g_fan]);
      if (g_fan) col = TFT_YELLOW;
    } else if (item == ITEM_TEMP) {
      if (g_tempIdx) snprintf(buf, sizeof(buf), "TEMP %d", kTemps[g_tempIdx]);
      else           snprintf(buf, sizeof(buf), "TEMP AUTO");
      if (g_tempIdx) col = TFT_YELLOW;
    } else if (item == ITEM_GEAR) {
      snprintf(buf, sizeof(buf), "GEAR %s", g_gearboxSeen ? "BUSY" : kGearNames[g_gear]);
      if (g_gearboxSeen) col = TFT_RED; else if (g_gear) col = TFT_YELLOW;
    } else if (item == ITEM_EXIT) {
      snprintf(buf, sizeof(buf), "EXIT");
    } else {
      const int f = item - ITEM_FRAME0;
      const bool on = g_frameMask & (1 << f);
      snprintf(buf, sizeof(buf), "%03X %s", kFrameIds[f], on ? "ON" : "OFF");
      col = on ? TFT_GREEN : TFT_RED;
      if (on && f >= FIRST_GEAR_FRAME && !g_gear) {   // waiting for a gear
        snprintf(buf, sizeof(buf), "%03X --", kFrameIds[f]);
        col = TFT_LIGHTGREY;
      }
    }
    d.setTextColor(row == 0 ? (uint16_t)TFT_BLACK : col);
    d.setFont(row == 0 ? &fonts::FreeSansBold18pt7b : &fonts::FreeSansBold12pt7b);
    d.drawString(buf, 120, 120 + row * 42);
  }
}

void setup() {
  auto cfg = M5.config();
  M5Dial.begin(cfg, true, false);   // encoder on, RFID off
  Serial.setTxBufferSize(1024);   // room for several log lines at once
  Serial.begin(115200);

  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  g.tx_queue_len = 32;
  g.rx_queue_len = 64;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  bool ok = (twai_driver_install(&g, &t, &f) == ESP_OK) && (twai_start() == ESP_OK);
  Serial.println(ok ? "TWAI started" : "TWAI start FAILED");

  g_vdcEvents = xQueueCreate(32, sizeof(VdcEvent));
  xTaskCreatePinnedToCore(canTask, "can", 4096, nullptr, 5, nullptr, 0);
  xTaskCreatePinnedToCore(serialTask, "serial", 4096, nullptr, 1, nullptr, 0);

  canvas.setColorDepth(8);   // 58 KB; the Dial has no PSRAM
  if (!canvas.createSprite(M5Dial.Display.width(), M5Dial.Display.height()))
    Serial.println("Screen buffer allocation FAILED");
  canvas.setTextDatum(middle_center);
  M5Dial.BtnA.setHoldThresh(800);
  M5Dial.Encoder.write(g_rpm / RPM_PER_CLICK * ENC_COUNTS_PER_CLICK);
}

void loop() {
  M5Dial.update();

  long pos = M5Dial.Encoder.read();
  if (s_menuOpen) {
    const long encMax = (long)(ITEM_COUNT - 1) * ENC_COUNTS_PER_CLICK;
    if (pos < 0)      { pos = 0;      M5Dial.Encoder.write(pos); }
    if (pos > encMax) { pos = encMax; M5Dial.Encoder.write(pos); }
    s_menuItem = (pos + ENC_COUNTS_PER_CLICK / 2) / ENC_COUNTS_PER_CLICK;
  } else if (g_keyOnMode) {
    // RPM is fixed at 0, so ignore the dial and keep the idle RPM setting
    if (pos != g_encPos) M5Dial.Encoder.write(g_encPos);
  } else {
    // Each click of the dial changes RPM by 50
    const long encMax = (long)RPM_MAX / RPM_PER_CLICK * ENC_COUNTS_PER_CLICK;
    if (pos < 0)      { pos = 0;      M5Dial.Encoder.write(pos); }
    if (pos > encMax) { pos = encMax; M5Dial.Encoder.write(pos); }
    // Round to the nearest click so contact jitter at rest doesn't change RPM
    g_encPos = pos;
    g_rpm = (int)((pos + ENC_COUNTS_PER_CLICK / 2) / ENC_COUNTS_PER_CLICK) * RPM_PER_CLICK;
  }

  if (M5Dial.BtnA.wasHold()) {
    if (s_menuOpen) closeMenu(); else openMenu();
  } else if (M5Dial.BtnA.wasClicked()) {
    if (s_menuOpen) pressMenuItem(); else g_txEnabled = !g_txEnabled;
  }

  // Redraw ~5 times a second, faster in the menu so it follows the dial
  static uint32_t lastDraw = 0, lastRx = 0;
  static float rxRate = 0;
  if (millis() - lastDraw >= (s_menuOpen ? 60 : 200)) {
    uint32_t now = millis();
    uint32_t rx = g_rxCount;
    rxRate = (rx - lastRx) * 1000.0f / (now - lastDraw);
    lastRx = rx;
    lastDraw = now;

    if (s_menuOpen) drawMenu(); else drawScreen(rxRate);
    canvas.pushSprite(0, 0);
  }
  delay(5);
}
