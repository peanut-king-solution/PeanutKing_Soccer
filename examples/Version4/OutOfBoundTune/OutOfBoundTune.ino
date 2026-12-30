/**
 * OutOfBoundTune - tune out-of-bounds prevention + color sensor white line threshold
 *
 * The robot drives in a square pattern with out-of-bounds prevention on, so you
 * can watch the guard slow down / push back at the white line.
 *
 * How the guard works (see Movement::_guard):
 *   whitePct (0-100) = white line strength as a percentage of the threshold
 *   0..strengthSplitPct     : slow zone   - movement speed drops towards softMinSpeed
 *   strengthSplitPct..100   : reverse zone - movement stops, inward reverse ramps
 *                             from escapeSpeedMin to escapeSpeedMax
 *
 * Use this example to find the right values for your field:
 *   1. Put the robot on the green field (baseline is calibrated in robot.init()).
 *      Move the robot around the field during calibration (~5 s) so the
 *      baseline covers the whole green area.
 *   2. Read the live "s:<strength> t:<threshold>" on screen / Serial and note
 *      what pct you see when the sensor first sees the white line.
 *   3. Pick a profile or edit the `profiles[]` table, re-flash, and watch the
 *      robot slow down and push back at the line.
 *
 * Tuning controls:
 *   Button1 (press): cycle preset profile (Balanced -> Sensitive -> Conservative)
 *   Button2 (press): recalibrate color sensor baselines (put robot on green field)
 *
 * Serial Monitor (115200) and TFT show live whitePct + current parameters.
 *
 * TFT layout (each row is 21 chars, 128px / 6px):
 *   Row 0: <profile>  d<divisor> s<split>        e.g. "Balanced     d10 s60"
 *   Row 1: mn<softMin> p<power*10> e<min>-<max>  e.g. "mn75 p27 e80-200"
 *   Row 2: F:<W/G> <pct>% s<strength> t<threshold>
 *   Row 3: R:...
 *   Row 4: B:...
 *   Row 5: L:...
 *   (power is printed as tenths, e.g. 27 = 2.7, because AVR snprintf has no %f)
 *
 * Parameters tuned by the presets (full description + raise/lower guidance in
 * README "Movement — Tuning Parameters" and "ColorSensor — Tuning", and
 * StudentAPI "Parameters of movement mode switch"):
 *   robot.colorSensor.whiteLineThresholdDivisor  - white line threshold = greenHue / divisor
 *   robot.movement.strengthSplitPct             - split between slow zone and reverse zone
 *   robot.movement.softMinSpeed                 - minimum speed in slow zone
 *   robot.movement.slowCurvePower               - slow-down curve exponent (higher = slows earlier)
 *   robot.movement.escapeSpeedMin/Max           - reverse speed ramp
 *
 * To tune without presets, just set the fields directly in setup(), e.g.:
 *   robot.colorSensor.whiteLineThresholdDivisor = 12;
 *   robot.movement.strengthSplitPct = 55;
 */

#include <PeanutKingSoccerV4.h>
static PeanutKingSoccerV4 robot;

// Square test pattern: move forward/right/back/left, 4 seconds per side.
const int MOVE_SPEED    = 255;
const int MOVE_TIME_MS  = 4000;

// How often (ms) the TFT / Serial readout is refreshed.
const uint32_t DISPLAY_INTERVAL_MS = 100;

// One tuning preset: applied together to all fields below by applyProfile().
struct Profile {
  const char *name;
  uint16_t thresholdDivisor;   // -> robot.colorSensor.whiteLineThresholdDivisor
  int16_t  strengthSplitPct;   // -> robot.movement.strengthSplitPct
  int16_t  softMinSpeed;       // -> robot.movement.softMinSpeed
  float    slowCurvePower;     // -> robot.movement.slowCurvePower
  int16_t  escapeSpeedMin;     // -> robot.movement.escapeSpeedMin
  int16_t  escapeSpeedMax;     // -> robot.movement.escapeSpeedMax
};

// Balanced = library defaults. Sensitive = detects white earlier, pushes back
// harder. Conservative = less sensitive, gentler reverse.
const Profile profiles[] = {
  {"Balanced",     10, 60, 75, 2.7f,  80, 200},
  {"Sensitive",     8, 50, 70, 2.0f, 100, 220},
  {"Conservative", 12, 70, 90, 3.0f,  60, 160},
};
const uint8_t profileCount = sizeof(profiles) / sizeof(profiles[0]);
uint8_t profileIndex = 0;        // index of the currently applied profile

uint8_t  moveStep   = 0;         // 0=forward, 1=right, 2=back, 3=left
uint32_t moveTimer  = 0;         // last time the direction changed
uint32_t displayTimer = 0;       // last time the screen / Serial was refreshed
bool displayDirty = true;        // true = profile changed, redraw the header rows

// Row mapping on the TFT for each sensor position (Front, Right, Back, Left).
const char *sensorLabels[PositionCount] = {"F", "R", "B", "L"};
const uint8_t sensorRows[PositionCount]  = {2, 3, 4, 5};

// Previous text of each row, redrawn in black before the new text (same
// approach as ScreenWhiteLine.ino) so shorter values don't leave stale glyphs.
char prevProfileLine[2][32];
char prevSensorLine[PositionCount][32];

// Copy the selected preset into the library tuning fields.
void applyProfile(uint8_t i) {
  const Profile &p = profiles[i];
  robot.colorSensor.whiteLineThresholdDivisor = p.thresholdDivisor;
  robot.movement.strengthSplitPct = p.strengthSplitPct;
  robot.movement.softMinSpeed     = p.softMinSpeed;
  robot.movement.slowCurvePower   = p.slowCurvePower;
  robot.movement.escapeSpeedMin   = p.escapeSpeedMin;
  robot.movement.escapeSpeedMax   = p.escapeSpeedMax;
  displayDirty = true;
}

// Reset the "previous row" buffers after the screen has been cleared, so the
// next draw doesn't redundantly redraw old text over a blank screen.
void clearPrevLines() {
  for (int i = 0; i < 2; i++) prevProfileLine[i][0] = '\0';
  for (int i = 0; i < PositionCount; i++) prevSensorLine[i][0] = '\0';
}

// Redraw one TFT row: erase the previous text in black, then draw the new text.
// `prev` must hold the last text printed on `row` and is updated to `text`.
void drawRow(uint8_t row, char *prev, const char *text, uint16_t color) {
  robot.screenSetTextColor(ST7735_BLACK);
  robot.screenPrintText(0, row, prev);
  robot.screenSetTextColor(color);
  robot.screenPrintText(0, row, text);
  strncpy(prev, text, 31);
  prev[31] = '\0';
}

// Draw the two header rows: profile name + divisor + split (row 0),
// softMinSpeed + curve power (x10) + escape range (row 1).
void drawProfile() {
  const Profile &p = profiles[profileIndex];
  char line[32];
  snprintf(line, sizeof(line), "%-12s d%2u s%2d",
           p.name, p.thresholdDivisor, p.strengthSplitPct);
  drawRow(0, prevProfileLine[0], line, ST7735_CYAN);

  // pwr is printed as tenths (27 = 2.7) because AVR snprintf has no %f
  snprintf(line, sizeof(line), "mn%d p%2d e%d-%d",
           p.softMinSpeed, (int)(p.slowCurvePower * 10 + 0.5f),
           p.escapeSpeedMin, p.escapeSpeedMax);
  drawRow(1, prevProfileLine[1], line, ST7735_CYAN);
}

// Redraw the 4 sensor rows + print the same data to Serial.
// White text when the sensor sees white, green otherwise.
void drawWhitePct() {
  for (int pos = Front; pos < PositionCount; pos++) {
    bool isWhite = robot.isWhiteLine((SensorPos)pos);
    int pct = robot.getWhiteLinePercent((SensorPos)pos);
    int strength = robot.getWhiteLineStrength((SensorPos)pos);
    int threshold = robot.getWhiteLineThreshold((SensorPos)pos);

    char line[32];
    snprintf(line, sizeof(line), "%s:%c %3d%% s%3d t%3d",
             sensorLabels[pos], isWhite ? 'W' : 'G', pct, strength, threshold);
    drawRow(sensorRows[pos], prevSensorLine[pos], line,
            isWhite ? ST7735_WHITE : ST7735_GREEN);

    Serial.print(sensorLabels[pos]);
    Serial.print(isWhite ? ":W " : ":G ");
    Serial.print("pct="); Serial.print(pct);
    Serial.print(" strength="); Serial.print(strength);
    Serial.print(" threshold="); Serial.print(threshold);
    Serial.print("  ");
  }
  Serial.println();
}

// Show "Calibrating...", re-sample the green baseline for all 4 sensors, then
// clear the screen and let the loop draw the refreshed values.
// Move the robot around the green field while this runs (~5 s) so the
// baseline averages over the field instead of a single spot.
void recalibrate() {
  robot.screenClear();
  robot.screenSetTextColor(ST7735_WHITE);
  robot.screenPrintText(0, 0, "Move robot on green");
  robot.screenPrintText(0, 1, "Calibrating ~5s...");
  for (int pos = Front; pos < PositionCount; pos++) {
    robot.colorSensorCalBaseline((SensorPos)pos);
  }
  robot.screenClear();
  clearPrevLines();
  displayDirty = true;
}

void setup() {
  robot.init(); // Calibrates color sensor baselines (~5 s, move robot on green field)

  // Enable both guards so move() uses Movement::correctedMove():
  // white-line slow-down + inward reverse, plus compass heading correction.
  robot.outBoundPreventEnabled = true;
  robot.compassCorrectEnabled  = true;
  robot.compass.converter.flip(); // Flip compass to match robot's forward direction

  robot.screenClear();
  robot.screenSetTextSize(1);
  clearPrevLines();
  applyProfile(profileIndex);
}

void loop() {
  // Button1: next tuning preset. Button2: recalibrate baseline on the field.
  robot.buttonUpdate();
  if (robot.buttonStateRead(Button1) == ButtonPressed) {
    profileIndex = (profileIndex + 1) % profileCount;
    applyProfile(profileIndex);
  }
  if (robot.buttonStateRead(Button2) == ButtonPressed) {
    recalibrate();
  }

  // Square test pattern: advance 90 degrees every MOVE_TIME_MS.
  // The guard in robot.move() slows / pushes back when a sensor sees white.
  if (millis() - moveTimer >= MOVE_TIME_MS) {
    moveStep = (moveStep + 1) % 4;
    moveTimer = millis();
  }
  robot.move(moveStep * 90, MOVE_SPEED);

  // Refresh the display every DISPLAY_INTERVAL_MS, or immediately after a
  // preset change.
  if (displayDirty || millis() - displayTimer >= DISPLAY_INTERVAL_MS) {
    drawProfile();
    displayDirty = false;
    drawWhitePct();
    displayTimer = millis();
  }
}
