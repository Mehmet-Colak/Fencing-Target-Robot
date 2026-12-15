#include <IRremote.hpp>        // "IRremote" by Armin Joachimsmeyer (v4.x)
#include <Adafruit_NeoPixel.h> // "Adafruit NeoPixel"
#include <EEPROM.h>            // built in: keeps the settings when powered off
#include <avr/interrupt.h>
#include <util/delay.h>
// (The TM1637 library is no longer needed: the clocks use the same
//  hand-written driver as the "all lights test" sketch.)

// ================= TYPES =================
// All types are defined here, before any function. The Arduino IDE adds
// its own function declarations above the first function in the file,
// so any type used by a function must already exist at that point.
enum Zone { Z_RED, Z_YELLOW, Z_WHITE, Z_GREEN, Z_BLUE, Z_PURPLE };
enum { C_OFF, C_BLUE, C_PURPLE, C_GREEN, C_RED, C_WHITE };   // chest colors
enum { SOLID, WEDGE_TL, WEDGE_TR };                          // chest panel kinds
struct Panel { uint8_t kind; uint8_t zone; bool mirror; bool upsideDown; };
enum SensorState { S_IDLE, S_TOUCHED, S_PRESSED, S_BETWEEN };
enum Mode { IDLE, TEST, SINGLE, CHALLENGE, SETTING };
enum ChallengeKind { EASY, HARD, HARDEST, SURVIVAL };
enum ChallengePhase { CH_COUNTDOWN, CH_GETREADY, CH_WAIT, CH_LIT };
enum SettingKind { SET_GAP_MIN, SET_GAP_MAX, SET_ON_TIME };
struct StoredSettings { uint8_t magic; uint16_t gapMin; uint16_t gapMax; uint16_t onTime; };
// =========================================

/* ======================================================================
   FENCING TARGET: 6 areas, chestplate + side + back + neck,
   IR remote, three 4-digit clocks (minutes / seconds / milliseconds)
   Arduino Uno R3 (16 MHz)

   ---------------- PINS ----------------
   A0  sensor: RED    (side)                 - extra area
   A1  sensor: YELLOW (back)                 - extra area
   A2  sensor: WHITE  (neck)
   A3  sensor: GREEN  (chest, bottom right)
   A4  sensor: BLUE   (chest, top center wedge)
   A5  sensor: PURPLE (chest, bottom left)
       Each has 10k to 5 V and 10k to GND (rests at ~2.5 V = ~512).

   3   LED data: chestplate (4 x 16x16 = 1024 LEDs: green, blue, purple)
   4   white neck LED   (plain LED + resistor, pin goes HIGH)
   5   yellow back LED  (plain LED + resistor, pin goes HIGH)
   6   LED data: red side     (2 x 8x8 = 128 LEDs)
   7   IR receiver OUT
   8   CLK shared by all three TM1637 clocks
   9   green success LED (LED + resistor; dimmable by PWM)
   10  passive buzzer module OUT (VCC -> 5V, GND -> GND; volume by PWM)
   11  DIO: minutes clock      (left)
   12  DIO: seconds clock      (middle)
   13  DIO: milliseconds clock (right)
   (D0/D1 stay free for USB serial. D2 is unused.)

   ---------------- SENSOR READINGS (0-1023) ----------------
   0   - 250 : TOUCHED
   400 - 600 : RESTING (idle)
   750 +     : PRESSED  (counts as a hit in the games)
   251-399 and 601-749 are "in between": the area keeps the state it had.

   ---------------- AREAS IN THE GAMES ----------------
   Base set (always): neck (white) + the 3 chest areas.
   U/SD key toggles the 2 extra areas, side (red) + back (yellow).
   The toggle starts OFF at every power-up. It only works outside games.

   ---------------- IR REMOTE (21-key kit remote) ----------------
   POWER : test mode. ALL 6 areas light and are read, whatever the toggle
           says. Clocks show 1111 / 2222 / 3333, A0-A5 streamed to the
           Serial Plotter, touch = quiet beep + dim success LED,
           press = loud beep + bright success LED.
   1..6  : light one area (1 red, 2 yellow, 3 white, 4 green, 5 blue,
           6 purple). Minutes and seconds count up, the ms clock shows
           ----. When it is hit it turns off and the exact time is shown.
           Keys 1 and 2 always work, even with the toggle off.
   -     : EASY challenge    - 15 targets, average time
   +     : HARD challenge    - 30 targets, average time
   EQ    : HARDEST challenge - 30 targets, each lit only for the "lit
           time" setting, shows hits / 30
   SHUFFLE: SURVIVAL - endless; each area starts lit for the "lit time"
           setting; every 30 hits the time drops by 0.1 s. One miss =
           game over: every light flashes on for 1 s and the clocks show
           the score.
   U/SD  : toggle the side + back areas on/off (not during a challenge).
           On  = side + back light 1 s, success LED bright, normal beep.
           Off = side + back light 1 s, success LED dim, low beep.
   Pressing the same key again stops that mode. Any other key switches.

   ---------------- SETTINGS (saved, kept when powered off) ----------------
   |<< (prev)       : shortest random wait between targets   ("Lo")
   >>| (next)       : longest random wait between targets    ("Hi")
   >|| (play/pause) : lit time for HARDEST + SURVIVAL start  ("On")
     Press the key: clocks show  InPt | Lo/Hi/On | current value.
     Type the new value in ms with 0-9 (up to 4 digits).
     Press the SAME key again to save. Any other key cancels (old value
     kept). A shortest wait above the longest wait, a longest wait below
     the shortest wait, or a lit time under 0.3 s is refused (error beep,
     "Err"), and the old value is kept.
   MUTE : factory reset of the three settings (1000 / 5000 / 3000 ms).
   Settings keys and MUTE do nothing while a challenge is running.

   ---------------- POWER ----------------
   The chestplate and side panels must run from a separate 5 V supply
   (3 A or more), never from the Arduino's 5V pin. Join the supply's GND
   to the Arduino's GND or the LED data signals won't work.
   ====================================================================== */

// ---------------- PINS ----------------
const uint8_t SENSOR_PINS[6] = {A0, A1, A2, A3, A4, A5};  // same order as the areas below
// Chestplate data pin 3 is set with PIXEL_PORT / PIXEL_BIT further down.
const int NECK_PIN        = 4;
const int BACK_PIN        = 5;
const int SIDE_PIN        = 6;
const int IR_RECEIVE_PIN  = 7;   // IR receiver OUT
const int DISPLAY_CLK_PIN = 8;
const int SUCCESS_LED_PIN = 9;   // must stay 9  (Timer1 output A)
const int BUZZER_PIN      = 10;  // must stay 10 (Timer1 output B)
const int DIO_MIN_PIN     = 11;
const int DIO_SEC_PIN     = 12;
const int DIO_MS_PIN      = 13;
// --------------------------------------

// ---------------- AREAS ----------------
// The order matches the sensor pins (A0..A5) and remote keys 1..6.
const uint8_t NUM_ZONES = 6;

const char* zoneName(uint8_t z) {
  switch (z) {
    case Z_RED:    return "RED (side)";
    case Z_YELLOW: return "YELLOW (back)";
    case Z_WHITE:  return "WHITE (neck)";
    case Z_GREEN:  return "GREEN (chest)";
    case Z_BLUE:   return "BLUE (chest)";
    default:       return "PURPLE (chest)";
  }
}

// ---------------- SETTINGS ----------------
// ---- IR remote keys (NEC "Command=" values) ----
// Codes for the common 21-key kit remote (POWER / MODE / MUTE, ...).
// If a key does nothing: open the Serial Monitor at 115200 (NOT in test
// mode), press it, and copy the "Command=" value it prints here.
const uint16_t IR_KEY_POWER   = 0x45;
const uint16_t IR_KEY_MUTE    = 0x47;   // factory reset of the settings
const uint16_t IR_KEY_PLAY    = 0x44;   // >|| : lit-time setting
const uint16_t IR_KEY_PREV    = 0x40;   // |<< : shortest-wait setting
const uint16_t IR_KEY_NEXT    = 0x43;   // >>| : longest-wait setting
const uint16_t IR_KEY_EQ      = 0x07;
const uint16_t IR_KEY_MINUS   = 0x15;
const uint16_t IR_KEY_PLUS    = 0x09;
const uint16_t IR_KEY_SHUFFLE = 0x19;   // shuffle / repeat key, between 0 and U/SD
const uint16_t IR_KEY_USD     = 0x0D;   // U/SD (USB scan): side + back toggle
const uint16_t IR_KEY_DIGIT[10] = {0x16, 0x0C, 0x18, 0x5E, 0x08, 0x1C, 0x5A, 0x42, 0x52, 0x4A}; // keys 0..9
const uint16_t* const IR_KEY_ZONE = &IR_KEY_DIGIT[1];   // keys 1..6 = areas

// true = flip the digits on all three clocks (for upside-down mounting)
const bool FLIP_DISPLAY = false;
const uint8_t DISPLAY_BRIGHTNESS = 5;  // 0-7

// ---- Challenges ----
const int EASY_TARGETS    = 15;
const int HARD_TARGETS    = 30;
const int HARDEST_TARGETS = 30;
const bool NO_REPEAT = true;               // Never light the same area twice in a row

// ---- Factory settings (changeable from the remote, see above) ----
const uint16_t DEFAULT_GAP_MIN_MS = 1000;  // Shortest random wait before the next area
const uint16_t DEFAULT_GAP_MAX_MS = 5000;  // Longest random wait
const uint16_t DEFAULT_ON_MS      = 3000;  // How long each area stays lit (HARDEST, SURVIVAL start)
const uint16_t SETTING_MAX_MS     = 9999;  // 4 digits on the clock
const int      EEPROM_ADDR        = 0;
const uint8_t  EEPROM_MAGIC       = 0xA7;  // marks the EEPROM as holding our settings

// ---- SURVIVAL (shuffle key) ----
const int           SURVIVAL_STEP_HITS   = 30;    // Every this many hits ...
const unsigned long SURVIVAL_STEP_MS     = 100;   // ... the time gets this much shorter
const unsigned long SURVIVAL_MIN_ON_MS   = 300;   // Never shorter than this (also the lowest lit-time setting)

// ---- Sounds ----
// Volume is 1-50 (% of each buzzer cycle the pin is on). 50 = loudest.
// Low values are quieter; how much quieter depends on the buzzer.
const unsigned long HIT_SOUND_MS  = 1000;  // Beep length after a hit
const unsigned int  HIT_FREQ      = 440;
const uint8_t       HIT_VOLUME    = 50;
const unsigned long MISS_SOUND_MS = 300;   // HARDEST: area timed out
const unsigned int  MISS_FREQ     = 200;
const uint8_t       MISS_VOLUME   = 50;

// ---- Side + back toggle (U/SD key) ----
const unsigned long TOGGLE_SIGNAL_MS   = 1000;
const unsigned int  TOGGLE_ON_FREQ     = 880;   // turned on: normal beep ...
const uint8_t       TOGGLE_ON_VOLUME   = 50;
const uint8_t       TOGGLE_ON_LED_PCT  = 100;   // ... bright success LED
const unsigned int  TOGGLE_OFF_FREQ    = 300;   // turned off: lower beep ...
const uint8_t       TOGGLE_OFF_VOLUME  = 50;    //   (lower this too for a quieter beep)
const uint8_t       TOGGLE_OFF_LED_PCT = 8;     // ... dim success LED

// ---- Settings feedback ----
const unsigned long SAVE_SOUND_MS  = 300;
const unsigned int  SAVE_FREQ      = 880;
const unsigned long ERROR_SOUND_MS = 600;
const unsigned int  ERROR_FREQ     = 150;
const unsigned long RESET_SOUND_MS = 1000;      // MUTE: factory reset

// ---- Challenge start countdown ----
// The milliseconds clock counts down, then the challenge's areas flash and
// the buzzer beeps as "get ready" (not timed, hits ignored). Then the
// normal random wait runs before the first target.
const int COUNTDOWN_FROM = 10;
const unsigned long COUNTDOWN_STEP_MS = 1000;
const unsigned int  START_BEEP_FREQ = 880;
const uint8_t       START_VOLUME    = 50;
const unsigned long START_SIGNAL_MS = 1000;

// ---- Sensor readings (0-1023) ----
const int TOUCH_MAX = 250;   //   0 - 250 = touched
const int REST_MIN  = 400;   // 400 - 600 = resting
const int REST_MAX  = 600;
const int PRESS_MIN = 750;   // 750 +     = pressed
// Readings in the gaps (251-399, 601-749):
//   true  = keep whatever state the area already had
//   false = count them as resting
const bool BETWEEN_KEEPS_STATE = true;
const bool HIT_ON_TOUCH = false;   // touched counts as a hit in the games
const bool HIT_ON_PRESS = true;    // pressed counts as a hit in the games

// A state must read the same this many times in a row to be accepted.
// The hit time is taken from the FIRST of these reads.
const int STABLE_READS = 3;

// ---- Test mode (POWER key) ----
const unsigned int TOUCH_FREQ       = 1000;  // touched: quiet beep ...
const uint8_t      TOUCH_VOLUME     = 3;     //   1-50
const uint8_t      TOUCH_LED_PCT    = 8;     // ... and dim success LED (0-100 %)
const unsigned int PRESS_FREQ       = 1000;  // pressed: loud beep ...
const uint8_t      PRESS_VOLUME     = 50;    //   1-50
const uint8_t      PRESS_LED_PCT    = 100;   // ... and full success LED
const bool     PLOT_VOLTS       = false;     // true = plot 0.00-5.00 V instead of 0-1023
const uint16_t PLOT_INTERVAL_MS = 10;        // time between plotted lines
// true = in test mode light ONLY the last 8 side LEDs, full red
//   They light up  -> LEDs are fine, the problem is power reaching the end.
//   Still dark     -> broken data/power link or a dead LED just before them.
const bool SIDE_TEST_LAST_ROW = false;

const unsigned long SERIAL_BAUD = 115200;
// ------------------------------------------

// Current settings (loaded from EEPROM at power-up)
uint16_t gapMinMs = DEFAULT_GAP_MIN_MS;
uint16_t gapMaxMs = DEFAULT_GAP_MAX_MS;
uint16_t onMs     = DEFAULT_ON_MS;

// Side + back in the games? Always starts off.
bool extrasOn = false;

// ======================================================================
//   CHESTPLATE: 4x WS2812B 16x16 panels on pin 3, no library
//   (1024 LEDs would need 3 KB of RAM with a library; the Uno has 2 KB,
//    so each column is sent as at most two runs of one color instead)
//
//   Viewed from the FRONT. Chain order: TL -> BL -> TR -> BR
//        +---------+---------+
//        | 1 (TL)  | 3 (TR)  |   BLUE   = top-center wedge
//        +---------+---------+   PURPLE = bottom-left
//        | 2 (BL)  | 4 (BR)  |   GREEN  = bottom-right
//        +---------+---------+
//   Panels are wired in COLUMNS (zig-zag), starting top-left going down.
// ======================================================================
#define CHEST_BRIGHTNESS 20    // 0-255. 20 = 8%. Don't raise until power wiring is upgraded.
#define CALIBRATE        false // true = each panel shows LED 0 red + next 15 white (wiring check)
const bool SERPENTINE = true;  // columns zig-zag (down, up, down, ...)

const uint8_t CHEST_COLORS[][3] = {
  {0, 0, 0},       // OFF
  {0, 0, 255},     // BLUE
  {128, 0, 255},   // PURPLE
  {0, 255, 0},     // GREEN
  {255, 0, 0},     // RED   (calibrate)
  {255, 255, 255}, // WHITE (calibrate)
};

//   SOLID     : every column is the color of `zone`
//   WEDGE_TL  : top-left panel  (blue above the diagonal, purple below)
//   WEDGE_TR  : top-right panel (blue above the diagonal, green below)
//   mirror     : panel shows mirrored left/right
//   upsideDown : panel is mounted rotated 180 degrees
const Panel chestPanels[4] = {
  {WEDGE_TL, 0,        false, false},  // Panel 1: top-left
  {SOLID,    Z_PURPLE, false, false},  // Panel 2: bottom-left
  {WEDGE_TR, 0,        false, false},  // Panel 3: top-right
  {SOLID,    Z_GREEN,  false, false},  // Panel 4: bottom-right
};

// Pin 3 = PORTD bit 3 (pins 0-7 -> PORTD, bit = pin number)
#define PIXEL_PORT  PORTD
#define PIXEL_DDR   DDRD
#define PIXEL_BIT   3

#define T1H 900
#define T1L 600
#define T0H 400
#define T0L 900
#define CYCLES(ns) ((ns) / (1000000000L / F_CPU))

uint8_t pal[6][3];   // CHEST_COLORS scaled by CHEST_BRIGHTNESS

inline void sendBit(bool one) {
  if (one) {
    asm volatile (
      "sbi %[p], %[b] \n\t" ".rept %[on] \n\t" "nop \n\t" ".endr \n\t"
      "cbi %[p], %[b] \n\t" ".rept %[off] \n\t" "nop \n\t" ".endr \n\t"
      :: [p] "I" (_SFR_IO_ADDR(PIXEL_PORT)), [b] "I" (PIXEL_BIT),
         [on] "I" (CYCLES(T1H) - 2), [off] "I" (CYCLES(T1L) - 2));
  } else {
    asm volatile (
      "sbi %[p], %[b] \n\t" ".rept %[on] \n\t" "nop \n\t" ".endr \n\t"
      "cbi %[p], %[b] \n\t" ".rept %[off] \n\t" "nop \n\t" ".endr \n\t"
      :: [p] "I" (_SFR_IO_ADDR(PIXEL_PORT)), [b] "I" (PIXEL_BIT),
         [on] "I" (CYCLES(T0H) - 2), [off] "I" (CYCLES(T0L) - 2));
  }
}

inline void sendByte(uint8_t v) {
  for (uint8_t i = 0; i < 8; i++) { sendBit(v & 0x80); v <<= 1; }
}

void sendRun(uint8_t c, uint8_t count) {
  uint8_t r = pal[c][0], g = pal[c][1], b = pal[c][2];
  while (count--) { sendByte(g); sendByte(r); sendByte(b); }   // GRB order
}

bool zoneOn[NUM_ZONES];     // What each area SHOULD show
bool shownOn[NUM_ZONES];    // What is actually on the LEDs right now

// Chest color of an area: its color if lit, OFF if not
uint8_t chestColor(uint8_t z) {
  if (!zoneOn[z]) return C_OFF;
  switch (z) {
    case Z_BLUE:   return C_BLUE;
    case Z_PURPLE: return C_PURPLE;
    case Z_GREEN:  return C_GREEN;
    default:       return C_OFF;
  }
}

void columnRuns(const Panel &p, uint8_t x, uint8_t &topC, uint8_t &topN, uint8_t &botC) {
  switch (p.kind) {
    case WEDGE_TL: topC = chestColor(Z_BLUE); topN = x + 1;  botC = chestColor(Z_PURPLE); break;
    case WEDGE_TR: topC = chestColor(Z_BLUE); topN = 16 - x; botC = chestColor(Z_GREEN);  break;
    default:       topC = chestColor(p.zone); topN = 16;     botC = topC;                 break;
  }
}

// Sends the whole chestplate. Takes about 35 ms with interrupts off, so
// it is only called when a chest area changes. (An IR key pressed during
// those few ms can be missed: just press it again.)
void showChest() {
  cli();
  for (uint8_t i = 0; i < 4; i++) {
    const Panel &p = chestPanels[i];

    if (CALIBRATE) {
      sendRun(C_RED, 1); sendRun(C_WHITE, 15); sendRun(C_OFF, 240);
      continue;
    }

    for (uint8_t v = 0; v < 16; v++) {          // v = wiring column
      bool flipX = p.mirror != p.upsideDown;
      uint8_t x = flipX ? 15 - v : v;           // visible column
      uint8_t tc, tn, bc;
      columnRuns(p, x, tc, tn, bc);

      bool topToBottom = !(SERPENTINE && (v & 1));
      if (p.upsideDown) topToBottom = !topToBottom;

      if (topToBottom) { sendRun(tc, tn); sendRun(bc, 16 - tn); }
      else             { sendRun(bc, 16 - tn); sendRun(tc, tn); }
    }
  }
  sei();
  _delay_us(300);   // latch
}

// ================= OTHER LEDS =================
// Red side: 2x 8x8 addressable panels (library).
// Neck and back: plain LEDs with a resistor, switched HIGH/LOW.
// Current draw of the side, roughly: 60 -> 0.6 A, 150 -> 1.5 A, 255 -> 2.5 A.
const uint8_t SIDE_BRIGHTNESS = 150;  // 0-255 (same as the all-lights test)
const uint8_t SIDE_LED_COUNT  = 128;

Adafruit_NeoPixel sidePanels(SIDE_LED_COUNT, SIDE_PIN, NEO_GRB + NEO_KHZ800);
const uint32_t SIDE_COLOR = Adafruit_NeoPixel::Color(255, 0, 0);     // red

void setZone(uint8_t z, bool on) { zoneOn[z] = on; }
void setAllZones(bool on) { for (uint8_t z = 0; z < NUM_ZONES; z++) zoneOn[z] = on; }

void showSide() {
  sidePanels.show();
  delay(1);
  sidePanels.show();   // send twice in case the first was disturbed
}

// Sends only the outputs whose area changed since the last call
void updateLights(bool force) {
  bool chestChanged = false;
  for (uint8_t z = 0; z < NUM_ZONES; z++) {
    if (!force && zoneOn[z] == shownOn[z]) continue;
    shownOn[z] = zoneOn[z];
    switch (z) {
      case Z_RED:
        if (zoneOn[z]) sidePanels.fill(SIDE_COLOR); else sidePanels.clear();
        showSide();
        break;
      case Z_YELLOW:
        digitalWrite(BACK_PIN, zoneOn[z] ? HIGH : LOW);
        break;
      case Z_WHITE:
        digitalWrite(NECK_PIN, zoneOn[z] ? HIGH : LOW);
        break;
      default:
        chestChanged = true;
        break;
    }
  }
  if (chestChanged) showChest();
}

// ================= BUZZER + SUCCESS LED (Timer1) =================
// Pin 9 (success LED) and pin 10 (buzzer) are Timer1's two outputs, so the
// timer makes the beep AND dims the LED in hardware. Volume = how long the
// buzzer pin stays on in each cycle; LED brightness works the same way.
// tone() is not used any more: it shared a timer with the IR receiver,
// so the remote now keeps working while the buzzer sounds.
const unsigned int LED_PWM_FREQ = 1000;   // timer speed when the buzzer is silent

// freq in Hz, volume 0-50, led 0-100 %. (0, 0, 0) = everything off.
void setSoundAndLed(unsigned int freq, uint8_t volume, uint8_t ledPct) {
  if (volume > 50) volume = 50;
  if (ledPct > 100) ledPct = 100;
  bool buzz   = (freq > 0 && volume > 0);
  bool ledPwm = (ledPct > 0 && ledPct < 100);
  if (!buzz) freq = LED_PWM_FREQ;
  if (freq < 31) freq = 31;               // lowest the timer can do here

  TCCR1B = 0;                             // stop the timer
  TCCR1A = 0;                             // pins 9 and 10 back to plain outputs
  TCNT1  = 0;
  digitalWrite(SUCCESS_LED_PIN, ledPct >= 100 ? HIGH : LOW);
  digitalWrite(BUZZER_PIN, LOW);
  if (!buzz && !ledPwm) return;           // nothing to make: timer stays off

  uint16_t top = (uint16_t)(2000000UL / freq) - 1;    // 16 MHz / 8 = 2 MHz
  ICR1 = top;
  uint8_t a = _BV(WGM11);
  if (ledPwm) { OCR1A = (uint32_t)(top + 1) * ledPct / 100; a |= _BV(COM1A1); }
  if (buzz)   { OCR1B = (uint32_t)(top + 1) * volume / 100; a |= _BV(COM1B1); }
  TCCR1A = a;
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS11);       // fast PWM, top = ICR1, /8
}

void quiet() { setSoundAndLed(0, 0, 0); }

// Beep (and LED) for a while, then silence
void beepFor(unsigned int freq, uint8_t volume, uint8_t ledPct, unsigned long ms) {
  setSoundAndLed(freq, volume, ledPct);
  delay(ms);
  quiet();
}

// ================= CLOCKS (3x TM1637, shared CLK, no library) =================
// Lines are driven HIGH and LOW by the Arduino (not left to the module's weak
// pull-up), so pin 13's on-board LED can't drag the data line down.
// Clocks not being talked to keep DIO HIGH, so they ignore the shared clock.
const uint8_t dispMin = 0, dispSec = 1, dispMs = 2;    // left / middle / right
const uint8_t TM_DIO[3] = {DIO_MIN_PIN, DIO_SEC_PIN, DIO_MS_PIN};

const uint8_t SEG_A = 0x01, SEG_B = 0x02, SEG_C = 0x04, SEG_D = 0x08,
              SEG_E = 0x10, SEG_F = 0x20, SEG_G = 0x40;
const uint8_t DIGITS[10] = {0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F};

void tmRelease(uint8_t pin) { digitalWrite(pin, HIGH); pinMode(pin, OUTPUT); }
void tmPullLow(uint8_t pin) { digitalWrite(pin, LOW);  pinMode(pin, OUTPUT); }
void tmFloat(uint8_t pin)   { pinMode(pin, INPUT); digitalWrite(pin, LOW); } // let clock answer
void tmWait() { delayMicroseconds(50); }   // slow and safe; the clock doesn't mind

void tmStart(uint8_t dio) {
  tmRelease(DISPLAY_CLK_PIN); tmRelease(dio); tmWait();
  tmPullLow(dio); tmWait();              // DIO falls while CLK high = start
}

void tmStop(uint8_t dio) {
  tmPullLow(DISPLAY_CLK_PIN); tmWait();
  tmPullLow(dio);             tmWait();
  tmRelease(DISPLAY_CLK_PIN); tmWait();
  tmRelease(dio);             tmWait();  // DIO rises while CLK high = stop
}

void tmWriteByte(uint8_t dio, uint8_t b) {
  for (uint8_t i = 0; i < 8; i++) {      // least significant bit first
    tmPullLow(DISPLAY_CLK_PIN); tmWait();
    if (b & 1) tmRelease(dio); else tmPullLow(dio);
    tmWait();
    tmRelease(DISPLAY_CLK_PIN); tmWait();
    b >>= 1;
  }
  // Acknowledge clock (clock pulls DIO low; we don't need to check it)
  tmPullLow(DISPLAY_CLK_PIN); tmFloat(dio); tmWait();
  tmRelease(DISPLAY_CLK_PIN); tmWait();
  tmPullLow(DISPLAY_CLK_PIN); tmWait();
  tmPullLow(dio);                        // take the data line back
}

// segs[0] = leftmost digit on the module
void tmWrite(uint8_t dio, const uint8_t segs[4]) {
  tmStart(dio); tmWriteByte(dio, 0x40); tmStop(dio);   // auto-increment address
  tmStart(dio); tmWriteByte(dio, 0xC0);                // start at digit 1
  for (uint8_t i = 0; i < 4; i++) tmWriteByte(dio, segs[i]);
  tmStop(dio);
  tmStart(dio); tmWriteByte(dio, 0x88 | (DISPLAY_BRIGHTNESS & 7)); tmStop(dio); // display on
}

// Letters
const uint8_t L_A = SEG_A | SEG_B | SEG_C | SEG_E | SEG_F | SEG_G;
const uint8_t L_d = SEG_B | SEG_C | SEG_D | SEG_E | SEG_G;
const uint8_t L_E = SEG_A | SEG_D | SEG_E | SEG_F | SEG_G;
const uint8_t L_H = SEG_B | SEG_C | SEG_E | SEG_F | SEG_G;
const uint8_t L_I = SEG_E | SEG_F;
const uint8_t L_i = SEG_C;
const uint8_t L_L = SEG_D | SEG_E | SEG_F;
const uint8_t L_O = SEG_A | SEG_B | SEG_C | SEG_D | SEG_E | SEG_F;
const uint8_t L_o = SEG_C | SEG_D | SEG_E | SEG_G;
const uint8_t L_P = SEG_A | SEG_B | SEG_E | SEG_F | SEG_G;
const uint8_t L_r = SEG_E | SEG_G;
const uint8_t L_S = SEG_A | SEG_C | SEG_D | SEG_F | SEG_G;
const uint8_t L_t = SEG_D | SEG_E | SEG_F | SEG_G;
const uint8_t L_Y = SEG_B | SEG_C | SEG_D | SEG_F | SEG_G;
const uint8_t L_U = SEG_B | SEG_C | SEG_D | SEG_E | SEG_F;
const uint8_t L_n = SEG_C | SEG_E | SEG_G;
const uint8_t SLASH = SEG_B | SEG_G | SEG_E;   // "/"

const uint8_t TXT_DASHES[4] = {SEG_G, SEG_G, SEG_G, SEG_G};
const uint8_t TXT_BLANK[4]  = {0, 0, 0, 0};
const uint8_t TXT_EASY[4]   = {L_E, L_A, L_S, L_Y};   // "EASY"
const uint8_t TXT_HARD[4]   = {L_H, L_A, L_r, L_d};   // "HArd"
const uint8_t TXT_PRO[4]    = {L_P, L_r, L_o, 0};     // "Pro"  (hardest)
const uint8_t TXT_SUDN[4]   = {L_S, L_U, L_d, L_n};   // "SUdn" (survival / sudden death)
const uint8_t TXT_END[4]    = {L_E, L_n, L_d, 0};     // "End"  (survival game over)
const uint8_t TXT_AREA[4]   = {L_A, L_r, L_E, L_A};   // "ArEA" (toggle: number of areas)
const uint8_t TXT_INPT[4]   = {L_I, L_n, L_P, L_t};   // "InPt" (entering a setting)
const uint8_t TXT_SET[4]    = {L_S, L_E, L_t, 0};     // "SEt"  (setting saved)
const uint8_t TXT_ERR[4]    = {L_E, L_r, L_r, 0};     // "Err"  (setting refused)
const uint8_t TXT_RST[4]    = {L_r, L_S, L_t, 0};     // "rSt"  (factory reset)
const uint8_t TXT_LO[4]     = {L_L, L_o, 0, 0};       // "Lo"   shortest wait
const uint8_t TXT_HI[4]     = {L_H, L_i, 0, 0};       // "Hi"   longest wait
const uint8_t TXT_ON[4]     = {L_O, L_n, 0, 0};       // "On"   lit time

// Turns one digit 180 degrees (for FLIP_DISPLAY)
uint8_t rotateSegments(uint8_t s) {
  uint8_t r = s & (SEG_G | 0x80);
  if (s & SEG_A) r |= SEG_D;
  if (s & SEG_D) r |= SEG_A;
  if (s & SEG_B) r |= SEG_E;
  if (s & SEG_E) r |= SEG_B;
  if (s & SEG_C) r |= SEG_F;
  if (s & SEG_F) r |= SEG_C;
  return r;
}

// segs[0] is the leftmost digit as you read it
void showSegments(uint8_t disp, const uint8_t segs[4]) {
  if (!FLIP_DISPLAY) { tmWrite(TM_DIO[disp], segs); return; }
  uint8_t out[4];
  for (int i = 0; i < 4; i++) out[i] = rotateSegments(segs[3 - i]);
  tmWrite(TM_DIO[disp], out);
}

// Right-aligned number 0-9999. minDigits pads with zeros (3 -> "045").
void showNumber(uint8_t disp, long n, uint8_t minDigits) {
  if (n < 0) n = 0;
  if (n > 9999) n = 9999;
  uint8_t segs[4];
  long v = n;
  for (int i = 3; i >= 0; i--) {
    uint8_t place = 3 - i;
    segs[i] = (place < minDigits || v > 0) ? DIGITS[v % 10] : 0;
    v /= 10;
  }
  showSegments(disp, segs);
}

// Same digit on all four places ("1111")
void showSameDigit(uint8_t disp, uint8_t digit) {
  const uint8_t segs[4] = {DIGITS[digit], DIGITS[digit], DIGITS[digit], DIGITS[digit]};
  showSegments(disp, segs);
}

void showAllDashes() {
  showSegments(dispMin, TXT_DASHES);
  showSegments(dispSec, TXT_DASHES);
  showSegments(dispMs, TXT_DASHES);
}

// A time across the three clocks: minutes | seconds | milliseconds
void showTime(unsigned long ms) {
  showNumber(dispMin, ms / 60000UL, 1);
  showNumber(dispSec, (ms / 1000UL) % 60, 1);
  showNumber(dispMs, ms % 1000UL, 3);
}

// HARDEST result: "  24" | " /  " | "30  "
void showScore(int got, int total) {
  showNumber(dispMin, got, 1);
  const uint8_t mid[4] = {0, SLASH, 0, 0};
  showSegments(dispSec, mid);
  uint8_t right[4] = {0, 0, 0, 0};
  if (total >= 10) {
    right[0] = DIGITS[(total / 10) % 10];
    right[1] = DIGITS[total % 10];
  } else {
    right[0] = DIGITS[total];
  }
  showSegments(dispMs, right);
}

// ================= HIT / MISS SOUNDS =================
void triggerHit() {
  setSoundAndLed(HIT_FREQ, HIT_VOLUME, 100);   // beep + success LED fully on
  delay(HIT_SOUND_MS);
  quiet();
  delay(50);
}

void triggerMiss() {
  setSoundAndLed(MISS_FREQ, MISS_VOLUME, 0);
  delay(MISS_SOUND_MS);
  quiet();
  delay(50);
}

// ================= SAVED SETTINGS (EEPROM) =================
bool settingsValid(uint16_t mn, uint16_t mx, uint16_t on) {
  return mn <= mx && mx <= SETTING_MAX_MS &&
         on >= SURVIVAL_MIN_ON_MS && on <= SETTING_MAX_MS;
}

void printSettings() {
  Serial.print(F("Settings: shortest wait "));
  Serial.print(gapMinMs);
  Serial.print(F(" ms, longest wait "));
  Serial.print(gapMaxMs);
  Serial.print(F(" ms, lit time "));
  Serial.print(onMs);
  Serial.println(F(" ms"));
}

void loadSettings() {
  StoredSettings s;
  EEPROM.get(EEPROM_ADDR, s);
  if (s.magic == EEPROM_MAGIC && settingsValid(s.gapMin, s.gapMax, s.onTime)) {
    gapMinMs = s.gapMin;
    gapMaxMs = s.gapMax;
    onMs     = s.onTime;
  } else {   // first run, or nothing usable stored: factory values
    gapMinMs = DEFAULT_GAP_MIN_MS;
    gapMaxMs = DEFAULT_GAP_MAX_MS;
    onMs     = DEFAULT_ON_MS;
  }
}

// EEPROM.put only rewrites bytes that changed, so this is easy on the EEPROM
void saveSettings() {
  StoredSettings s = {EEPROM_MAGIC, gapMinMs, gapMaxMs, onMs};
  EEPROM.put(EEPROM_ADDR, s);
}

// ================= SENSORS (A0..A5) =================

SensorState stableState[NUM_ZONES];
SensorState candState[NUM_ZONES];
uint8_t candCount[NUM_ZONES];
unsigned long candSince[NUM_ZONES];
unsigned long stableSince[NUM_ZONES];   // When the accepted state really started
int lastRaw[NUM_ZONES];
bool lastHit[NUM_ZONES];
bool rising[NUM_ZONES];                 // true on the pass a new hit starts

SensorState classifyReading(int reading) {
  if (reading <= TOUCH_MAX) return S_TOUCHED;
  if (reading >= PRESS_MIN) return S_PRESSED;
  if (reading >= REST_MIN && reading <= REST_MAX) return S_IDLE;
  return BETWEEN_KEEPS_STATE ? S_BETWEEN : S_IDLE;
}

bool isHitState(SensorState s) {
  return (s == S_TOUCHED && HIT_ON_TOUCH) || (s == S_PRESSED && HIT_ON_PRESS);
}

// Reads all six sensors once. Call ONCE per loop pass.
void readSensors() {
  unsigned long now = millis();
  for (uint8_t z = 0; z < NUM_ZONES; z++) {
    int raw = analogRead(SENSOR_PINS[z]);
    lastRaw[z] = raw;
    SensorState s = classifyReading(raw);

    if (s == S_BETWEEN || s == stableState[z]) {
      candCount[z] = 0;              // in a gap, or no change: keep the state
    } else if (s == candState[z] && candCount[z] > 0) {
      if (++candCount[z] >= STABLE_READS) {
        stableState[z] = s;
        stableSince[z] = candSince[z];
        candCount[z] = 0;
      }
    } else {
      candState[z] = s;
      candCount[z] = 1;
      candSince[z] = now;
      if (STABLE_READS <= 1) {
        stableState[z] = s;
        stableSince[z] = now;
        candCount[z] = 0;
      }
    }

    bool h = isHitState(stableState[z]);
    rising[z] = h && !lastHit[z];
    lastHit[z] = h;
  }
}

// Let the filter settle and forget hits already held down, so a blade
// resting on an area doesn't count as a new hit
void resyncSensors() {
  for (int i = 0; i < STABLE_READS * 2; i++) readSensors();
  for (uint8_t z = 0; z < NUM_ZONES; z++) {
    lastHit[z] = isHitState(stableState[z]);
    rising[z] = false;
  }
}

// ================= MODES =================

Mode mode = IDLE;

// Single area (keys 1-6)
uint8_t singleZone = 0;
unsigned long singleStart = 0;
unsigned long singleShownSec = 0;   // Seconds currently on the clocks (count-up)

// Challenge: the areas used depend on the U/SD toggle
const uint8_t BASE_ZONES[] = {Z_WHITE, Z_GREEN, Z_BLUE, Z_PURPLE};
const uint8_t ALL_ZONES[]  = {Z_RED, Z_YELLOW, Z_WHITE, Z_GREEN, Z_BLUE, Z_PURPLE};

ChallengeKind chKind = EASY;
ChallengePhase chPhase = CH_COUNTDOWN;
const uint8_t* chZones = BASE_ZONES;
uint8_t chZoneCount = 4;
int chTotal = 0;          // Targets in this challenge
int targetNum = 0;        // Targets lit so far
int hitCount = 0;
unsigned long totalReaction = 0;
uint8_t target = 0;
uint8_t lastTarget = 255;
unsigned long lightOnTime = 0;
unsigned long phaseStart = 0;   // Start of the current wait / signal / countdown step
unsigned long phaseLength = 0;
int countdownValue = 0;
unsigned long survivalOnMs = DEFAULT_ON_MS;   // Current time limit in SURVIVAL

// Setting entry
SettingKind settingKind = SET_GAP_MIN;
uint16_t settingValue = 0;
uint8_t settingDigits = 0;      // Digits typed so far (0 = nothing typed yet)

// Test mode
SensorState testSound = S_IDLE;
unsigned long lastPlot = 0;

void stopCurrentMode() {
  quiet();
  sidePanels.setBrightness(SIDE_BRIGHTNESS);   // undo SIDE_TEST_LAST_ROW
  setAllZones(false);
  updateLights(false);
  mode = IDLE;
}

// ---------------- TEST MODE (the "all lights test") ----------------
// Always uses ALL 6 areas, whatever the side + back toggle says.
// Buzzer + success LED follow the "strongest" state across all areas:
//   any PRESSED -> loud beep + bright success LED
//   any TOUCHED -> quiet beep + dim success LED
void applyTestSound(SensorState s) {
  if (s == S_PRESSED)      setSoundAndLed(PRESS_FREQ, PRESS_VOLUME, PRESS_LED_PCT);
  else if (s == S_TOUCHED) setSoundAndLed(TOUCH_FREQ, TOUCH_VOLUME, TOUCH_LED_PCT);
  else                     quiet();
}

SensorState strongestState() {
  SensorState best = S_IDLE;
  for (uint8_t z = 0; z < NUM_ZONES; z++) {
    if (stableState[z] == S_PRESSED) return S_PRESSED;
    if (stableState[z] == S_TOUCHED) best = S_TOUCHED;
  }
  return best;
}

void startTest() {
  mode = TEST;
  setAllZones(true);       // Every light on for the whole test
  updateLights(false);
  if (SIDE_TEST_LAST_ROW) {
    sidePanels.setBrightness(255);
    sidePanels.clear();
    sidePanels.fill(SIDE_COLOR, SIDE_LED_COUNT - 8, 8);
    showSide();
  }

  // Clocks: 1111 | 2222 | 3333 (sent twice in case the first was missed)
  for (uint8_t i = 0; i < 2; i++) {
    showSameDigit(dispMin, 1);
    showSameDigit(dispSec, 2);
    showSameDigit(dispMs, 3);
  }

  resyncSensors();
  testSound = strongestState();
  applyTestSound(testSound);
  lastPlot = millis();
  // No text printed here, so the Serial Plotter gets a clean start.
}

void updateTest() {
  readSensors();

  SensorState loud = strongestState();
  if (loud != testSound) {
    testSound = loud;
    applyTestSound(loud);
  }

  // Stream A0-A5 to the Serial Plotter (Tools -> Serial Plotter, 115200)
  if (millis() - lastPlot >= PLOT_INTERVAL_MS) {
    lastPlot = millis();
    for (uint8_t z = 0; z < NUM_ZONES; z++) {
      Serial.print('A'); Serial.print(z); Serial.print(':');
      if (PLOT_VOLTS) Serial.print(lastRaw[z] * 5.0 / 1023.0, 2);
      else            Serial.print(lastRaw[z]);
      Serial.print(z < NUM_ZONES - 1 ? '\t' : '\n');
    }
  }
}

// ---------------- SINGLE AREA (keys 1-6) ----------------
// Keys 1-6 always work, even with the side + back toggle off.
// While waiting: minutes | seconds count up, ms clock shows ----.
// (Updating the ms clock nonstop would slow the sensor reads.)
void startSingle(uint8_t z) {
  mode = SINGLE;
  singleZone = z;
  showNumber(dispMin, 0, 1);
  showNumber(dispSec, 0, 1);
  showSegments(dispMs, TXT_DASHES);
  resyncSensors();
  setZone(z, true);
  updateLights(false);
  singleStart = millis();   // Timing starts once the LEDs are lit
  singleShownSec = 0;
  Serial.print(zoneName(z));
  Serial.println(F(" ON - hit it."));
}

void updateSingle() {
  readSensors();

  if (rising[singleZone]) {
    if (stableSince[singleZone] < singleStart) {
      Serial.println(F("[EARLY] Already pressed when the light came on - ignored."));
    } else {
      unsigned long elapsed = stableSince[singleZone] - singleStart;
      setZone(singleZone, false);
      updateLights(false);
      showTime(elapsed);
      Serial.print(F("HIT "));
      Serial.print(zoneName(singleZone));
      Serial.print(F("! Time: "));
      Serial.print(elapsed);
      Serial.println(F(" ms"));
      triggerHit();
      mode = IDLE;
      resyncSensors();
      return;
    }
  }

  // Count up: only touch the clocks when the shown second changes
  unsigned long sec = (millis() - singleStart) / 1000UL;
  if (sec != singleShownSec) {
    if (sec / 60 != singleShownSec / 60) showNumber(dispMin, sec / 60, 1);
    showNumber(dispSec, sec % 60, 1);
    singleShownSec = sec;
  }
}

// ---------------- SIDE + BACK TOGGLE (U/SD key) ----------------
void toggleExtras() {
  extrasOn = !extrasOn;

  showSegments(dispMin, TXT_AREA);
  showSegments(dispSec, TXT_BLANK);
  showNumber(dispMs, extrasOn ? 6 : 4, 1);   // areas now used in the games

  setZone(Z_RED, true);
  setZone(Z_YELLOW, true);
  updateLights(false);
  if (extrasOn) setSoundAndLed(TOGGLE_ON_FREQ,  TOGGLE_ON_VOLUME,  TOGGLE_ON_LED_PCT);
  else          setSoundAndLed(TOGGLE_OFF_FREQ, TOGGLE_OFF_VOLUME, TOGGLE_OFF_LED_PCT);
  Serial.println(extrasOn ? F("Side + back ON: games use all 6 areas.")
                          : F("Side + back OFF: games use neck + 3 chest areas."));
  delay(TOGGLE_SIGNAL_MS);

  quiet();
  setZone(Z_RED, false);
  setZone(Z_YELLOW, false);
  updateLights(false);
}

// ---------------- SETTINGS ENTRY (|<<, >>|, >||) ----------------
const uint8_t* settingLabel(SettingKind k) {
  return k == SET_GAP_MIN ? TXT_LO : k == SET_GAP_MAX ? TXT_HI : TXT_ON;
}

uint16_t settingCurrent(SettingKind k) {
  return k == SET_GAP_MIN ? gapMinMs : k == SET_GAP_MAX ? gapMaxMs : onMs;
}

uint16_t settingKey(SettingKind k) {
  return k == SET_GAP_MIN ? IR_KEY_PREV : k == SET_GAP_MAX ? IR_KEY_NEXT : IR_KEY_PLAY;
}

void printSettingName(SettingKind k) {
  if (k == SET_GAP_MIN)      Serial.print(F("SHORTEST WAIT"));
  else if (k == SET_GAP_MAX) Serial.print(F("LONGEST WAIT"));
  else                       Serial.print(F("LIT TIME"));
}

void startSetting(SettingKind k) {
  mode = SETTING;
  settingKind = k;
  settingValue = 0;
  settingDigits = 0;
  showSegments(dispMin, TXT_INPT);
  showSegments(dispSec, settingLabel(k));
  showNumber(dispMs, settingCurrent(k), 1);   // current value until a digit is typed
  Serial.print(F("INPUT "));
  printSettingName(k);
  Serial.print(F(": now "));
  Serial.print(settingCurrent(k));
  Serial.println(F(" ms. Type the new value, press the same key to save, any other key cancels."));
}

void typeDigit(uint8_t d) {
  if (settingDigits >= 4) return;            // 4 digits max (9999 ms)
  settingValue = settingValue * 10 + d;
  settingDigits++;
  showNumber(dispMs, settingValue, settingDigits);
}

void cancelSetting() {
  mode = IDLE;
  showAllDashes();
  Serial.println(F("Input cancelled, old value kept."));
}

void finishSetting() {
  mode = IDLE;
  SettingKind k = settingKind;

  if (settingDigits == 0) {                   // nothing typed: keep the old value
    showSegments(dispMin, TXT_SET);
    showSegments(dispSec, settingLabel(k));
    showNumber(dispMs, settingCurrent(k), 1);
    Serial.println(F("Nothing typed, old value kept."));
    return;
  }

  uint16_t v = settingValue;
  bool ok;
  if (k == SET_GAP_MIN)      ok = (v <= gapMaxMs);
  else if (k == SET_GAP_MAX) ok = (v >= gapMinMs);
  else                       ok = (v >= SURVIVAL_MIN_ON_MS);

  showSegments(dispSec, settingLabel(k));
  showNumber(dispMs, v, 1);

  if (!ok) {
    showSegments(dispMin, TXT_ERR);
    Serial.print(F("REFUSED: "));
    if (k == SET_GAP_MIN)      { Serial.print(F("shortest wait can't be above the longest wait (")); Serial.print(gapMaxMs); }
    else if (k == SET_GAP_MAX) { Serial.print(F("longest wait can't be below the shortest wait (")); Serial.print(gapMinMs); }
    else                       { Serial.print(F("lit time can't be under ")); Serial.print(SURVIVAL_MIN_ON_MS); }
    Serial.println(F(" ms). Old value kept."));
    beepFor(ERROR_FREQ, 50, 0, ERROR_SOUND_MS);
    return;
  }

  if (k == SET_GAP_MIN)      gapMinMs = v;
  else if (k == SET_GAP_MAX) gapMaxMs = v;
  else                       onMs = v;
  saveSettings();

  showSegments(dispMin, TXT_SET);
  Serial.print(F("SAVED "));
  printSettingName(k);
  Serial.print(F(": "));
  Serial.print(v);
  Serial.println(F(" ms"));
  printSettings();
  beepFor(SAVE_FREQ, 50, 100, SAVE_SOUND_MS);
}

// Every key while a setting is being typed comes here
void handleSettingKey(uint16_t cmd) {
  if (cmd == settingKey(settingKind)) { finishSetting(); return; }
  for (uint8_t d = 0; d < 10; d++) {
    if (cmd == IR_KEY_DIGIT[d]) { typeDigit(d); return; }
  }
  cancelSetting();   // any other key: cancel only (doesn't start anything)
}

// MUTE: settings back to the factory values
void factoryReset() {
  gapMinMs = DEFAULT_GAP_MIN_MS;
  gapMaxMs = DEFAULT_GAP_MAX_MS;
  onMs     = DEFAULT_ON_MS;
  saveSettings();
  showSegments(dispMin, TXT_RST);
  showSegments(dispSec, TXT_BLANK);
  showSegments(dispMs, TXT_BLANK);
  Serial.println(F("FACTORY RESET."));
  printSettings();
  beepFor(SAVE_FREQ, 50, 100, RESET_SOUND_MS);
  showAllDashes();
}

// ---------------- CHALLENGES ----------------
const uint8_t* challengeLabel() {
  return chKind == EASY ? TXT_EASY : chKind == HARD ? TXT_HARD
       : chKind == HARDEST ? TXT_PRO : TXT_SUDN;
}

// HARDEST and SURVIVAL turn the area off after a time limit
bool isTimedKind() { return chKind == HARDEST || chKind == SURVIVAL; }
unsigned long onLimitMs() { return chKind == SURVIVAL ? survivalOnMs : onMs; }

// SURVIVAL clocks while playing: label | time limit (ms) | hits
void showSurvivalStatus() {
  showNumber(dispSec, survivalOnMs, 1);
  showNumber(dispMs, hitCount, 1);
}

// SURVIVAL result: "End" | time limit reached (ms) | hits
void showSurvivalScore() {
  showSegments(dispMin, TXT_END);
  showNumber(dispSec, survivalOnMs, 1);
  showNumber(dispMs, hitCount, 1);
  Serial.print(F("SURVIVAL score: "));
  Serial.print(hitCount);
  Serial.print(F(" hits, time limit reached: "));
  Serial.print(survivalOnMs);
  Serial.println(F(" ms"));
}

// SURVIVAL: one miss ends the game. The game's areas flash on for as long
// as the "get ready" flash at the start (START_SIGNAL_MS), then turn off.
void survivalGameOver() {
  quiet();
  mode = IDLE;
  Serial.println(F("=== GAME OVER ==="));
  showSurvivalScore();
  for (uint8_t i = 0; i < chZoneCount; i++) setZone(chZones[i], true);
  updateLights(false);
  delay(START_SIGNAL_MS);
  setAllZones(false);
  updateLights(false);
}

void startChallenge(ChallengeKind k) {
  mode = CHALLENGE;
  chKind = k;
  randomSeed(micros() ^ analogRead(SENSOR_PINS[0]));

  if (extrasOn) { chZones = ALL_ZONES;  chZoneCount = sizeof(ALL_ZONES); }
  else          { chZones = BASE_ZONES; chZoneCount = sizeof(BASE_ZONES); }
  chTotal = (k == EASY) ? EASY_TARGETS : (k == HARD) ? HARD_TARGETS
          : (k == HARDEST) ? HARDEST_TARGETS : 0;                         // 0 = endless
  survivalOnMs = onMs;
  targetNum = 0;
  hitCount = 0;
  totalReaction = 0;
  lastTarget = 255;

  // Countdown on the milliseconds clock, mode name on the minutes clock
  chPhase = CH_COUNTDOWN;
  countdownValue = COUNTDOWN_FROM;
  showSegments(dispMin, challengeLabel());
  showSegments(dispSec, TXT_BLANK);
  showNumber(dispMs, countdownValue, 1);
  phaseStart = millis();
  phaseLength = COUNTDOWN_STEP_MS;

  resyncSensors();
  Serial.print(F("=== CHALLENGE STARTED: "));
  if (k == SURVIVAL) {
    Serial.print(F("SURVIVAL, one miss ends it"));
  } else {
    Serial.print(k == EASY ? F("EASY") : k == HARD ? F("HARD") : F("HARDEST"));
    Serial.print(F(", "));
    Serial.print(chTotal);
    Serial.print(F(" targets"));
  }
  Serial.print(F(", "));
  Serial.print(chZoneCount);
  Serial.println(F(" areas ==="));
  printSettings();
}

void scheduleNextTarget() {
  chPhase = CH_WAIT;
  phaseStart = millis();
  phaseLength = random((long)gapMinMs, (long)gapMaxMs + 1);
}

uint8_t pickZone() {
  uint8_t z;
  do {
    z = chZones[random(chZoneCount)];
  } while (NO_REPEAT && chZoneCount > 1 && z == lastTarget);
  lastTarget = z;
  return z;
}

void lightTarget() {
  target = pickZone();
  targetNum++;
  if (chKind != SURVIVAL) showNumber(dispMs, targetNum, 1);   // Progress: target number
  setZone(target, true);
  updateLights(false);
  lightOnTime = millis();          // Timed from when the LEDs are lit
  chPhase = CH_LIT;
  Serial.print(F("Target "));
  Serial.print(targetNum);
  if (chKind == SURVIVAL) {
    Serial.print(F(" ("));
    Serial.print(survivalOnMs);
    Serial.print(F(" ms)"));
  } else {
    Serial.print(F("/"));
    Serial.print(chTotal);
  }
  Serial.print(F(": "));
  Serial.println(zoneName(target));
}

void finishChallenge(bool completed) {
  stopCurrentMode();
  Serial.println(completed ? F("=== CHALLENGE COMPLETE ===") : F("=== CHALLENGE STOPPED ==="));

  if (chKind == SURVIVAL) {   // Stopped with the shuffle key: score, lights off
    showSurvivalScore();
    return;
  }

  if (chKind == HARDEST) {
    showScore(hitCount, chTotal);
    Serial.print(F("Hits: "));
    Serial.print(hitCount);
    Serial.print(F("/"));
    Serial.println(chTotal);
    if (hitCount > 0) {
      Serial.print(F("Average reaction: "));
      Serial.print(totalReaction / hitCount);
      Serial.println(F(" ms"));
    }
    return;
  }

  if (hitCount == 0) {
    Serial.println(F("No hits recorded."));
    showAllDashes();
  } else {
    unsigned long average = totalReaction / hitCount;
    Serial.print(F("Hits: "));
    Serial.print(hitCount);
    Serial.print(F("/"));
    Serial.print(chTotal);
    Serial.print(F("  Average: "));
    Serial.print(average);
    Serial.println(F(" ms"));
    showTime(average);
  }
}

// Called after a target is hit or missed
void nextTargetOrFinish() {
  if (chKind != SURVIVAL && targetNum >= chTotal) {
    finishChallenge(true);
  } else {
    scheduleNextTarget();
  }
}

void updateChallenge() {
  unsigned long now = millis();
  bool phaseDone = (now - phaseStart >= phaseLength);

  if (chPhase == CH_COUNTDOWN && phaseDone) {
    countdownValue--;
    phaseStart += COUNTDOWN_STEP_MS;   // Steady 1 s beat
    if (countdownValue > 0) {
      showNumber(dispMs, countdownValue, 1);
    } else {
      // "Get ready": this challenge's areas flash + beep (not timed)
      chPhase = CH_GETREADY;
      showSegments(dispMs, TXT_DASHES);
      for (uint8_t i = 0; i < chZoneCount; i++) setZone(chZones[i], true);
      updateLights(false);
      setSoundAndLed(START_BEEP_FREQ, START_VOLUME, 0);
      phaseStart = millis();
      phaseLength = START_SIGNAL_MS;
      Serial.println(F("GET READY!"));
    }
  } else if (chPhase == CH_GETREADY && phaseDone) {
    quiet();
    setAllZones(false);
    updateLights(false);
    if (chKind == SURVIVAL) showSurvivalStatus();   // lit time | 0
    else                    showSegments(dispMs, TXT_BLANK);
    scheduleNextTarget();
  } else if (chPhase == CH_WAIT && phaseDone) {
    lightTarget();
  }

  readSensors();   // ONE read per pass

  if (chPhase != CH_LIT) {
    for (uint8_t z = 0; z < NUM_ZONES; z++) {
      if (rising[z]) Serial.println(F("[EARLY] Hit before the light - ignored."));
    }
    return;
  }

  // A real hit on the lit area
  if (rising[target] && stableSince[target] >= lightOnTime) {
    unsigned long reaction = stableSince[target] - lightOnTime;
    bool inTime = !isTimedKind() || (reaction < onLimitMs());
    if (inTime) {
      totalReaction += reaction;
      hitCount++;
      setZone(target, false);
      updateLights(false);
      if (chKind == SURVIVAL) {
        // Every 30 hits: 0.1 s less time
        if (hitCount % SURVIVAL_STEP_HITS == 0 &&
            survivalOnMs >= SURVIVAL_MIN_ON_MS + SURVIVAL_STEP_MS) {
          survivalOnMs -= SURVIVAL_STEP_MS;
          Serial.print(F("*** FASTER: now "));
          Serial.print(survivalOnMs);
          Serial.println(F(" ms ***"));
        }
        showSurvivalStatus();
      }
      Serial.print(F("[HIT "));
      Serial.print(zoneName(target));
      Serial.print(F("] "));
      Serial.print(reaction);
      Serial.println(F(" ms"));
      triggerHit();
      resyncSensors();
      nextTargetOrFinish();
      return;
    }
  }

  for (uint8_t z = 0; z < NUM_ZONES; z++) {
    if (rising[z] && z != target) {
      Serial.print(F("[WRONG AREA] "));
      Serial.print(zoneName(z));
      Serial.println(F(" - ignored."));
    }
  }

  // HARDEST / SURVIVAL: the area turns off after its time limit
  if (isTimedKind() && millis() - lightOnTime >= onLimitMs()) {
    setZone(target, false);
    updateLights(false);
    Serial.print(F("[MISS] "));
    Serial.print(zoneName(target));
    Serial.println(F(" timed out."));
    triggerMiss();
    if (chKind == SURVIVAL) {
      survivalGameOver();
      return;
    }
    resyncSensors();
    nextTargetOrFinish();
  }
}

// ================= MODE SELECTION (IR remote) =================
void selectTest() {
  if (mode == TEST) {
    stopCurrentMode();
    showAllDashes();
    Serial.println();
    Serial.println(F("=== TEST MODE OFF ==="));
  } else {
    stopCurrentMode();
    startTest();
  }
}

void selectZone(uint8_t z) {
  if (mode == SINGLE && singleZone == z) {
    stopCurrentMode();
    showAllDashes();
    Serial.println(F("Area OFF (cancelled)."));
  } else {
    stopCurrentMode();
    startSingle(z);
  }
}

void selectChallenge(ChallengeKind k) {
  if (mode == CHALLENGE && chKind == k) {
    finishChallenge(false);   // Shows the result so far
  } else {
    stopCurrentMode();
    startChallenge(k);
  }
}

// Toggle, settings and factory reset are refused during a challenge.
// From test or single-area mode they stop that mode first.
bool outsideGame() {
  if (mode == CHALLENGE) {
    Serial.println(F("Not during a challenge - stop it first (press its key again)."));
    return false;
  }
  if (mode == TEST) Serial.println();   // end the plotter line
  stopCurrentMode();
  return true;
}

// Prints every signal (protocol, address, command) so you can read your
// remote's codes (not in test mode, to keep the plotter clean).
// Held-down repeats and noise are ignored.
void checkIR() {
  if (!IrReceiver.decode()) return;

  IRData d = IrReceiver.decodedIRData;
  if (mode != TEST) IrReceiver.printIRResultShort(&Serial);
  IrReceiver.resume();

  if (d.protocol == UNKNOWN) return;
  if (d.flags & IRDATA_FLAGS_IS_REPEAT) return;

  uint16_t c = d.command;

  // While typing a setting, every key goes to the setting entry
  if (mode == SETTING) { handleSettingKey(c); return; }

  if (c == IR_KEY_POWER)   { selectTest(); return; }
  if (c == IR_KEY_MINUS)   { selectChallenge(EASY); return; }
  if (c == IR_KEY_PLUS)    { selectChallenge(HARD); return; }
  if (c == IR_KEY_EQ)      { selectChallenge(HARDEST); return; }
  if (c == IR_KEY_SHUFFLE) { selectChallenge(SURVIVAL); return; }
  if (c == IR_KEY_USD)     { if (outsideGame()) toggleExtras(); return; }
  if (c == IR_KEY_MUTE)    { if (outsideGame()) factoryReset(); return; }
  if (c == IR_KEY_PREV)    { if (outsideGame()) startSetting(SET_GAP_MIN); return; }
  if (c == IR_KEY_NEXT)    { if (outsideGame()) startSetting(SET_GAP_MAX); return; }
  if (c == IR_KEY_PLAY)    { if (outsideGame()) startSetting(SET_ON_TIME); return; }
  for (uint8_t z = 0; z < NUM_ZONES; z++) {
    if (c == IR_KEY_ZONE[z]) { selectZone(z); return; }
  }
}

// ================= SETUP / LOOP =================
void setup() {
  Serial.begin(SERIAL_BAUD);

  // Plain inputs, no internal pull-up: the 10k / 10k divider sets ~512.
  for (uint8_t z = 0; z < NUM_ZONES; z++) pinMode(SENSOR_PINS[z], INPUT);

  // Buzzer + success LED off (Timer1 takes over these pins)
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(SUCCESS_LED_PIN, OUTPUT);
  quiet();

  // Chestplate data pin 3: LOW, output
  PIXEL_PORT &= ~(1 << PIXEL_BIT);
  PIXEL_DDR  |=  (1 << PIXEL_BIT);
  for (uint8_t c = 0; c < 6; c++)
    for (uint8_t k = 0; k < 3; k++)
      pal[c][k] = (uint16_t)CHEST_COLORS[c][k] * CHEST_BRIGHTNESS / 255;

  // IR receiver on pin 7. LED feedback MUST stay disabled: it would
  // otherwise blink pin 13, which is the milliseconds clock's DIO.
  IrReceiver.begin(IR_RECEIVE_PIN, DISABLE_LED_FEEDBACK);

  sidePanels.begin();  sidePanels.setBrightness(SIDE_BRIGHTNESS);
  pinMode(NECK_PIN, OUTPUT);
  pinMode(BACK_PIN, OUTPUT);

  // TM1637 lines idle HIGH (released)
  tmRelease(DISPLAY_CLK_PIN);
  for (uint8_t d = 0; d < 3; d++) tmRelease(TM_DIO[d]);

  loadSettings();          // Saved wait / lit times (factory values on first run)
  extrasOn = false;        // Side + back always start off

  delay(100);              // Let the panels and clocks power up
  showAllDashes();
  setAllZones(false);
  updateLights(true);      // Everything off

  resyncSensors();         // Nothing triggers at power-up

  Serial.println(F("Ready. POWER = test, 1-6 = one area, - = easy, + = hard, EQ = hardest, SHUFFLE = survival,"));
  Serial.println(F("U/SD = side + back on/off (now OFF), |<< / >>| / >|| = settings, MUTE = factory reset."));
  printSettings();
}

void loop() {
  checkIR();

  if (mode == TEST) {
    updateTest();
  } else if (mode == SINGLE) {
    updateSingle();
  } else if (mode == CHALLENGE) {
    updateChallenge();
  }
}