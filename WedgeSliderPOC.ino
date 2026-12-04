/*
 * WedgeSliderPOC.ino
 *
 * Proof-of-concept for one 2-channel capacitive "wedge" touch slider,
 * 256 mm long (two 64x64 panels at 2 mm pitch). Two long triangular
 * electrodes (A and B) share a diagonal split. Finger position is the
 * ratio of B's signal to the total signal, which cancels out finger size
 * and pressure. Position is reported over serial as 0..255.
 *
 * Board:  ESP32 (original) or ESP32-S3, Arduino-ESP32 core 3.x
 *         ESP32-S3 on its native USB port: Tools > USB CDC On Boot > Enabled
 * Serial: 115200 baud
 *
 * Wiring (keep leads short and route them behind the strip, not across
 * the touch face):
 *   Electrode A (wide end at position 0)    ESP32: GPIO32 (T9)   ESP32-S3: GPIO4
 *   Electrode B (wide end at position 255)  ESP32: GPIO33 (T8)   ESP32-S3: GPIO5
 *   Optional ground layer behind the strip  -> GND
 *
 * Serial output:
 *   DOWN <pos>     finger arrived
 *   POS <pos>      finger moved
 *   UP             finger lifted
 *   RAW ...        debug line, only in raw mode
 *
 * Serial commands (single characters):
 *   r  toggle raw debug output (use this to tune the thresholds)
 *   b  re-capture baseline (keep hands off the strip)
 *   c  calibrate: for 8 seconds, slide end to end several times
 *   x  clear calibration
 */

#include <Preferences.h>

#if CONFIG_IDF_TARGET_ESP32S3
const uint8_t PIN_A = 4;
const uint8_t PIN_B = 5;
const float TOUCH_SIGN = 1.0f;              // S3 readings rise when touched
#else
const uint8_t PIN_A = 32;
const uint8_t PIN_B = 33;
const float TOUCH_SIGN = -1.0f;             // ESP32 readings fall when touched
#endif

const unsigned long SAMPLE_INTERVAL_MS = 10;
const unsigned long RAW_PRINT_INTERVAL_MS = 100;
const unsigned long CAL_DURATION_MS = 8000;

const uint16_t BASELINE_SAMPLES = 64;
const uint8_t DEBOUNCE_SAMPLES = 3;

const float RAW_FILTER_ALPHA = 0.3f;        // smoothing of raw readings
const float BASELINE_DRIFT_ALPHA = 0.002f;  // slow drift tracking when untouched
const float POS_FILTER_ALPHA = 0.35f;       // smoothing of reported position

// Touch thresholds as a fraction of the combined baseline. Tune with raw mode.
const float TOUCH_ON_FRACTION = 0.04f;
const float TOUCH_OFF_FRACTION = 0.025f;

const float POSITION_MAX = 255.0f;
const int POS_REPORT_STEP = 2;              // minimum change before reporting
const float CAL_END_MARGIN = 0.03f;         // pull ends in so 0 and 255 are reachable
const float CAL_MIN_SPAN = 0.2f;            // reject calibrations narrower than this

Preferences prefs;

float filtA = 0.0f;
float filtB = 0.0f;
float baseA = 0.0f;
float baseB = 0.0f;
float ratioMin = 0.0f;
float ratioMax = 1.0f;
float calMin = 1.0f;
float calMax = 0.0f;
float posFilt = 0.0f;
float lastRatio = 0.0f;

bool touched = false;
bool rawMode = false;
bool calibrating = false;

uint8_t debounceCount = 0;
int lastReported = -1;

unsigned long lastSampleMs = 0;
unsigned long lastRawPrintMs = 0;
unsigned long calEndMs = 0;

/*
 * setup
 *
 * Starts serial, loads any saved calibration and captures the untouched
 * baseline. Keep hands off the strip for the first second after reset.
 */
void setup()
{
  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("Wedge slider POC");
  Serial.println("Commands: r=raw  b=baseline  c=calibrate  x=clear cal");

  loadCalibration();
  captureBaseline();

  Serial.printf("Baseline A=%.0f B=%.0f  cal min=%.3f max=%.3f\n",
                baseA, baseB, ratioMin, ratioMax);
}

/*
 * loop
 *
 * Handles serial commands and samples the slider every SAMPLE_INTERVAL_MS.
 */
void loop()
{
  unsigned long now = millis();

  handleSerialCommands();

  if (now - lastSampleMs >= SAMPLE_INTERVAL_MS)
  {
    lastSampleMs = now;
    sampleChannels();
    processSlider();
  }
}

/*
 * readChannel
 *
 * Reads one touch pin.
 *
 * pin  - GPIO number of a touch-capable pin
 *
 * Returns the raw touch reading as a float.
 */
float readChannel(uint8_t pin)
{
  return (float)touchRead(pin);
}

/*
 * captureBaseline
 *
 * Averages BASELINE_SAMPLES readings of each channel to set the untouched
 * reference, and resets the filters and touch state. Blocks for roughly
 * BASELINE_SAMPLES * 5 ms.
 */
void captureBaseline()
{
  uint16_t i;
  float sumA = 0.0f;
  float sumB = 0.0f;

  for (i = 0; i < BASELINE_SAMPLES; i++)
  {
    sumA += readChannel(PIN_A);
    sumB += readChannel(PIN_B);
    delay(5);
  }

  baseA = sumA / BASELINE_SAMPLES;
  baseB = sumB / BASELINE_SAMPLES;
  filtA = baseA;
  filtB = baseB;
  touched = false;
  debounceCount = 0;
}

/*
 * sampleChannels
 *
 * Reads both channels and applies a first-order low-pass filter to each.
 */
void sampleChannels()
{
  float rawA;
  float rawB;

  rawA = readChannel(PIN_A);
  rawB = readChannel(PIN_B);

  filtA += RAW_FILTER_ALPHA * (rawA - filtA);
  filtB += RAW_FILTER_ALPHA * (rawB - filtB);
}

/*
 * ratioToPosition
 *
 * Maps a B/(A+B) ratio onto 0..POSITION_MAX using the calibrated range.
 *
 * ratio  - B signal divided by total signal, nominally 0.0 .. 1.0
 *
 * Returns the position, clamped to 0..POSITION_MAX.
 */
float ratioToPosition(float ratio)
{
  float span = ratioMax - ratioMin;
  float scaled;

  if (span < 0.01f)
  {
    span = 0.01f;
  }

  scaled = (ratio - ratioMin) / span * POSITION_MAX;

  if (scaled < 0.0f)
  {
    scaled = 0.0f;
  }
  if (scaled > POSITION_MAX)
  {
    scaled = POSITION_MAX;
  }
  return scaled;
}

/*
 * processSlider
 *
 * Computes the touch deltas, runs the touch/release state machine with
 * hysteresis and debounce, tracks baseline drift while untouched, and
 * prints DOWN / POS / UP events (or gathers calibration data). Also prints
 * the raw debug line when raw mode is on.
 */
void processSlider()
{
  float deltaA;
  float deltaB;
  float deltaSum;
  float baseSum;
  float ratio = lastRatio;
  float position;
  int reportPos;
  unsigned long now = millis();

  deltaA = TOUCH_SIGN * (filtA - baseA);
  deltaB = TOUCH_SIGN * (filtB - baseB);

  if (deltaA < 0.0f)
  {
    deltaA = 0.0f;
  }
  if (deltaB < 0.0f)
  {
    deltaB = 0.0f;
  }

  deltaSum = deltaA + deltaB;
  baseSum = baseA + baseB;

  if (deltaSum > 0.0f)
  {
    ratio = deltaB / deltaSum;
    lastRatio = ratio;
  }

  if (!touched)
  {
    if (deltaSum > TOUCH_ON_FRACTION * baseSum)
    {
      debounceCount++;
      if (debounceCount >= DEBOUNCE_SAMPLES)
      {
        touched = true;
        debounceCount = 0;
        posFilt = ratioToPosition(ratio);
        lastReported = (int)(posFilt + 0.5f);
        if (!calibrating)
        {
          Serial.printf("DOWN %d\n", lastReported);
        }
      }
    }
    else
    {
      debounceCount = 0;
      baseA += BASELINE_DRIFT_ALPHA * (filtA - baseA);
      baseB += BASELINE_DRIFT_ALPHA * (filtB - baseB);
    }
  }
  else
  {
    if (deltaSum < TOUCH_OFF_FRACTION * baseSum)
    {
      touched = false;
      if (!calibrating)
      {
        Serial.println("UP");
      }
    }
    else if (calibrating)
    {
      if (ratio < calMin)
      {
        calMin = ratio;
      }
      if (ratio > calMax)
      {
        calMax = ratio;
      }
    }
    else
    {
      position = ratioToPosition(ratio);
      posFilt += POS_FILTER_ALPHA * (position - posFilt);
      reportPos = (int)(posFilt + 0.5f);
      if (abs(reportPos - lastReported) >= POS_REPORT_STEP)
      {
        lastReported = reportPos;
        Serial.printf("POS %d\n", reportPos);
      }
    }
  }

  if (calibrating && now >= calEndMs)
  {
    finishCalibration();
  }

  if (rawMode && (now - lastRawPrintMs >= RAW_PRINT_INTERVAL_MS))
  {
    lastRawPrintMs = now;
    Serial.printf("RAW A=%.0f B=%.0f  BASE A=%.0f B=%.0f  DELTA A=%.1f B=%.1f  "
                  "SUM=%.2f%%  RATIO=%.3f  %s\n",
                  filtA, filtB, baseA, baseB, deltaA, deltaB,
                  100.0f * deltaSum / baseSum, ratio,
                  touched ? "TOUCH" : "-");
  }
}

/*
 * handleSerialCommands
 *
 * Reads any pending single-character commands from serial and acts on them.
 */
void handleSerialCommands()
{
  int c;

  while (Serial.available() > 0)
  {
    c = Serial.read();
    switch (c)
    {
      case 'r':
      {
        rawMode = !rawMode;
        Serial.printf("Raw mode %s\n", rawMode ? "on" : "off");
        break;
      }
      case 'b':
      {
        Serial.println("Capturing baseline, hands off...");
        captureBaseline();
        Serial.printf("Baseline A=%.0f B=%.0f\n", baseA, baseB);
        break;
      }
      case 'c':
      {
        startCalibration();
        break;
      }
      case 'x':
      {
        clearCalibration();
        break;
      }
      default:
      {
        break;
      }
    }
  }
}

/*
 * startCalibration
 *
 * Begins an 8-second calibration window during which the minimum and
 * maximum touch ratios are recorded. Position events are suppressed.
 */
void startCalibration()
{
  calibrating = true;
  calMin = 1.0f;
  calMax = 0.0f;
  calEndMs = millis() + CAL_DURATION_MS;
  Serial.println("CAL: slide end to end several times (8 s)...");
}

/*
 * finishCalibration
 *
 * Ends the calibration window. If the recorded range is wide enough, pulls
 * the ends in by CAL_END_MARGIN, applies it and saves it to flash.
 */
void finishCalibration()
{
  float span;

  calibrating = false;
  span = calMax - calMin;

  if (span < CAL_MIN_SPAN)
  {
    Serial.printf("CAL FAILED: range %.3f..%.3f too narrow, keeping old values\n",
                  calMin, calMax);
    return;
  }

  ratioMin = calMin + CAL_END_MARGIN * span;
  ratioMax = calMax - CAL_END_MARGIN * span;
  saveCalibration();
  Serial.printf("CAL OK: min=%.3f max=%.3f (saved)\n", ratioMin, ratioMax);
}

/*
 * loadCalibration
 *
 * Loads the saved ratio range from flash, defaulting to 0.0 .. 1.0.
 */
void loadCalibration()
{
  prefs.begin("slider", true);
  ratioMin = prefs.getFloat("rmin", 0.0f);
  ratioMax = prefs.getFloat("rmax", 1.0f);
  prefs.end();
}

/*
 * saveCalibration
 *
 * Writes the current ratio range to flash.
 */
void saveCalibration()
{
  prefs.begin("slider", false);
  prefs.putFloat("rmin", ratioMin);
  prefs.putFloat("rmax", ratioMax);
  prefs.end();
}

/*
 * clearCalibration
 *
 * Resets the ratio range to 0.0 .. 1.0 and saves it.
 */
void clearCalibration()
{
  ratioMin = 0.0f;
  ratioMax = 1.0f;
  saveCalibration();
  Serial.println("Calibration cleared");
}
