// Types used by ChinampaWaterSensor.ino's functions. In a header because the Arduino builder puts its generated
// function prototypes above the sketch's own types.
#pragma once
#include <Arduino.h>

// the fit of the pending pH calibration points (calFit())
struct CalFit { bool ok; String msg; float e7, s25, pct, worstPh; };

// a button press on the page, queued by the web task for loop() (runAction())
struct WebActionRequest { uint32_t id; String what, b, t, force, point, v, dt, correct, ssid, pass; };
// a fish the tank can hold: the water temperature and dissolved oxygen it wants (fishProfile())
struct FishProfile { const char *key, *name; float tGreenLo, tGreenHi, tYellowLo, tYellowHi, doGreen, doYellow; };
enum LedColor : uint8_t { LED_OFF, LED_GREEN, LED_YELLOW, LED_RED, LED_BLUE, LED_CYAN };  // computeLeds()
