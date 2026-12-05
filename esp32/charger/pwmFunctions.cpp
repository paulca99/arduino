#include "Arduino.h"
#if __has_include("esp_arduino_version.h")
#include "esp_arduino_version.h"
#endif
#include "espEmonLib.h"
#include "pcemon.h"
#include "battery.h"
#include "pwmFunctions.h"
#include "pcwifi.h"
#include "timestuff.h"

#ifndef ESP_ARDUINO_VERSION_MAJOR
#define ESP_ARDUINO_VERSION_MAJOR 2
#endif
/*
Thinking about having PSU 5 as an afterburner
This will make the morning startup easier as we'll only be using 4 PSU
Morning startup gets harder with more batteries in parallel.
46.6 = emptyvoltage
48 = afterburner engaged voltage
to avoid the afterburner flicking on and off we'd need
AFTERBURNER_ON_VOLTAGE = 48
AFTERBURNER_OFF_VOLTAGE = 47
even then, may flicker quite a bit
consider making battery moving average larger num samples.
47V appears to be the max voltage we can get from 4 PSU ...which seems low.

Maybe if grid < -300 and afterburner off, engage afterburner.

*/
boolean VOLTAGE_HIGH = false;
bool powerOn = false;
boolean afterburnerOn = false;
// gtiInhibited: set true by pollEnergyState() when Solis data shows GTI should be blocked.
// turnGTIOn() and turnPowerOff() both respect this flag.
bool gtiInhibited = false;
// solisChargerAllowed: set true by pollEnergyState() only when Solis PV > 100 W AND
// Solis/DC battery is charging (battery_power > 0). Fail-safe is false: any poll
// failure, ok=0, or missing PV value blocks the AC charger.
bool solisChargerAllowed = false;
// cheapChargeActive: true while inside the overnight cheap-charge window and voltage OK.
bool cheapChargeActive    = false;
// cheapChargeVoltageExit: latched true when voltage limit is hit during cheap charge.
// Cleared by timeLoop() once the cheap-charge window has ended.
bool cheapChargeVoltageExit = false;
static const float cheapChargeVoltageLimit = 58.8f;
static const float cheapChargeVoltageHysteresis = 0.25f;
static bool cheapChargeVoltageHigh = false;
static int savedCheapChargePLimit = 0;
static bool cheapChargePLimitSaved = false;
static bool carChargeDetected = false;
static bool carChargeDetectionComplete = false;
static const float carChargeDetectionWatts = 2400.0f;
int gtiPin = 23;
int upperChargerLimit = 100; // point to turn charger off
int lowerChargerLimit = 0;   // point to turn charger on
float voltageLimit = 58.4;
int chargerPLimit = 2900; // max watts into charger ( prob 2000 into battery)
int chargerPowerCreep = 0;
bool GTIenabled = true;
const int freq = 200;
int SOC = 90; // TODO neds calculating

const float current_limit = 18;
const int resolution = 9; // 2^8 = 512
extern EnergyMonitor grid;
extern EnergyMonitor charger;
extern float chargerPower;
int powerPin = 13;
int afterBurnerPin = 27;
int psu_voltage_pins[] = {19, 18, 5, 14, 16};
int pwmChannels[] = {0, 1, 2, 4, 3};
const int delayIn = 1;

int range = (pow(2, resolution)) - 1;
int psu_resistance_values[] = {range, range, range, range, range};
int psu_count = sizeof psu_resistance_values / sizeof psu_resistance_values[0];
int psu_pointer = 0;

static void psuLedcAttach(int psu_index)
{
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  // Arduino-ESP32 v3 removed ledcSetup() and ledcAttachPin().
  // ledcAttachChannel() attaches a pin to a specified LEDC channel.
  ledcAttachChannel(
    psu_voltage_pins[psu_index],
    freq,
    resolution,
    pwmChannels[psu_index]
  );
#else
  ledcSetup(pwmChannels[psu_index], freq, resolution);
  ledcAttachPin(psu_voltage_pins[psu_index], pwmChannels[psu_index]);
#endif
}

static void psuLedcWrite(int psu_index, int duty)
{
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  // Arduino-ESP32 v3 ledcWrite() takes the pin, not the channel.
  ledcWrite(psu_voltage_pins[psu_index], duty);
#else
  ledcWrite(pwmChannels[psu_index], duty);
#endif
}

int getTotalResistance()
{
  int retval;
  for (int i = 0; i < psu_count; i++)
  {
    retval += psu_resistance_values[i];
  }
  return retval;
}
bool isAtMinPower()
{
  for (int i = 0; i < psu_count; i++)
  {
    if (psu_resistance_values[i] < range)
    {
      return false;
    }
  }
  // Serial.println("IsAtMinPower");
  if (afterburnerOn)
  {
    turnAfterburnerOff();
    return false;
  }
  return true;
}

bool voltageLimitReached2()
{
  float presentVoltage = readBattery();
  bool& voltageHighLatch = cheapChargeActive ? cheapChargeVoltageHigh : VOLTAGE_HIGH;
  float activeVoltageLimit = cheapChargeActive ? cheapChargeVoltageLimit : voltageLimit;

  if (voltageHighLatch && (presentVoltage < (activeVoltageLimit - (cheapChargeActive ? cheapChargeVoltageHysteresis : 1.0f))))
  {
    voltageHighLatch = false;
  }

  if (presentVoltage >= activeVoltageLimit || voltageHighLatch)
  {
    Serial.println("VOLTAGE LIMIT TRIPPED" + String(presentVoltage));
    voltageHighLatch = true;
    return true;
  }
  // Serial.println("VOLTAGE OK");
  return false;
}
void writePowerValuesToPSUs()
{
  for (int i = 0; i < psu_count; i++)
  {
    // Serial.println("Writing " +(String)psu_resistance_values[i] + " to psu " + (String)i);
    psuLedcWrite(i, psu_resistance_values[i]);
  }
}
void turnGTIOn()
{
  VOLTAGE_HIGH = false;
  if (GTIenabled && !gtiInhibited)
  {
    digitalWrite(gtiPin, HIGH);
  }
}
void turnGTIOff()
{
  digitalWrite(gtiPin, LOW);
}

void turnPowerOff()
{
  turnAfterburnerOff();
  digitalWrite(powerPin, HIGH);
  powerOn = false;
  turnGTIOn();
  upperChargerLimit = 0;
  lowerChargerLimit = -100;
}
void turnPowerOn()
{
  // before power on we must set power to lowest.
  for (int i = 0; i < psu_count; i++)
  {
    psu_resistance_values[i] = range - 1;
  }
  writePowerValuesToPSUs();
  digitalWrite(powerPin, LOW);
  powerOn = true;
  turnGTIOff();
  upperChargerLimit = 100;
  lowerChargerLimit = 0;
}
void turnAfterburnerOff()
{

  digitalWrite(afterBurnerPin, HIGH);
  afterburnerOn = false;
  Serial.println("Afterburner OFF");
}
void turnAfterburnerOn()
{
  digitalWrite(afterBurnerPin, LOW);
  afterburnerOn = true;
  Serial.println("Afterburner ON");
}
void pwmSetup()
{
  // configure LED PWM functionalitites
  pinMode(powerPin, OUTPUT);
  pinMode(afterBurnerPin, OUTPUT);
  pinMode(gtiPin, OUTPUT);
  turnPowerOff();
  for (int i = 0; i < psu_count; i++)
  {

    pinMode(psu_voltage_pins[i], OUTPUT);
    psuLedcAttach(i);
    psuLedcWrite(i, psu_resistance_values[i]);
  }
  writePowerValuesToPSUs();
}
void setMinPower()
{
  for (int i = 0; i < psu_count; i++)
  {
    psu_resistance_values[i] = range - 1;
  }
  psu_pointer = 0;
}

void incrementPower(boolean write, int stepAmount)
{ // means reducinng resistance
  // Serial.println("IncrementPower");
  // 128,128,128,128,128   ->  127,128,128,128,128 ->  127,127,128,128,128

  // Serial.println("decrementing values "+(String)psu_pointer);
  float vbatt = readBattery();
  float activeVoltageLimit = cheapChargeActive ? cheapChargeVoltageLimit : voltageLimit;
  if (vbatt < activeVoltageLimit)
  {
    for (int i = 0; i < stepAmount; i++)
    {
      psu_resistance_values[psu_pointer] = psu_resistance_values[psu_pointer] - 1;
      if (psu_resistance_values[psu_pointer] < 0)
      {
        psu_resistance_values[psu_pointer] = 0;
      }
      psu_pointer++;
      if (psu_pointer == psu_count)
      {
        psu_pointer = 0;
      }

    }
    writePowerValuesToPSUs();
  }
}

void decrementPower(boolean write, int stepAmount)
{ // means increasing resistance
  // Serial.println("DecrementPower");
  // 00000 , 00001 , 00011 , 11111 , 11112
  if (!isAtMinPower())
  {
    for (int i = 0; i < stepAmount; i++)
    {
      psu_pointer--;
      if (psu_pointer == -1)
      {
        psu_pointer = psu_count - 1;
      }
      psu_resistance_values[psu_pointer] = psu_resistance_values[psu_pointer] + 1;
      if (psu_resistance_values[psu_pointer] > range)
      {
        psu_resistance_values[psu_pointer] = range;
      }

    }
    writePowerValuesToPSUs();
  }
}

void setupTest()
{
  turnPowerOn();
  turnAfterburnerOn();
}
void goBottom()
{

  for (int i = 0; i < psu_count; i++)
  {
    psu_resistance_values[i] = 0;
  }
  writePowerValuesToPSUs();
}
void goMid()
{
  for (int i = 0; i < psu_count; i++)
  {
    psu_resistance_values[i] = range / 2;
  }
  writePowerValuesToPSUs();
}
void goTop()
{
  for (int i = 0; i < psu_count; i++)
  {
    psu_resistance_values[i] = range;
  }
  writePowerValuesToPSUs();
}
// Returns true if chargerPLimit was hit, false if max power reached naturally
bool rampUp()
{
  for (int step = 0; step < (range * psu_count); step++)
  {
    incrementPower(true, 1);
    wifiLoop();
    readBattery();
    float cp = readCharger();
    Serial.println("RAMP UP step=" + (String)step + " chargerP=" + (String)cp + " batt=" + (String)batteryTotalVoltage);

    if (cp >= chargerPLimit)
    {
      Serial.println("CHARGER PLIMIT HIT at step=" + (String)step + " chargerP=" + (String)cp);
      return true;
    }
    if (voltageLimitReached2())
    {
      Serial.println("VOLTAGE LIMIT HIT during ramp up");
      return true;
    }
    delay(6);
  }
  return false;
}

void rampDown()
{
  while (!isAtMinPower())
  {
    decrementPower(true, 1);
    wifiLoop();
    readBattery();
    float cp = readCharger();
    Serial.println("RAMP DOWN chargerP=" + (String)cp + " batt=" + (String)batteryTotalVoltage);
    delay(6);
  }
  Serial.println("RAMP DOWN complete - at min power");
}

void increaseChargerPower(float startingChargerPower)
{
  // here gridp is lower than the lowerChargerLimit.
  float vbattery = readBattery();
  float fakeGridp = grid.realPower + 10000; // cancel out -ve values
  float fakeLowerLimit = lowerChargerLimit + 10000;
  float increaseAmount = fakeLowerLimit - fakeGridp; // will always be +ve

  Serial.println("startingCpower=" + (String)startingChargerPower + (String)lowerChargerLimit + " - " + (String)grid.realPower + " = " + (String)increaseAmount);
  if (afterburnerOn)
    increaseAmount = increaseAmount * 0.7; // don't overshoot
  if (vbattery > 56)
  {
    if (increaseAmount > 50)
    {
      increaseAmount = 50;
    }
  }

  int stepAmount = (increaseAmount / (12800 / range)) + 1; // react faster to large change
  float target = startingChargerPower + increaseAmount;

  if (target > chargerPLimit)
  {
    if (chargerPowerCreep == 1)
      chargerPLimit = chargerPLimit + 5;
    target = chargerPLimit; //  pin it at chargerPLimit
  }

  Serial.println("increase amount = " + (String)increaseAmount);
  float chargerPower = startingChargerPower;
  // float gtiPower = readGti();
  int attemptCount = 0;
  while (chargerPower < target && (charger.Irms < current_limit) && !voltageLimitReached2() && !isAtMaxPower() && chargerPower < chargerPLimit && vbattery < (cheapChargeActive ? cheapChargeVoltageLimit : voltageLimit) && attemptCount < 50)
  {
    incrementPower(true, stepAmount);
    chargerPower = readCharger();
    vbattery = readBattery();
    attemptCount++;
  }
}

void reduceChargerPower(float startingChargerPower)
{
  float vbattery = readBattery();
  // for starters here gridp is higher than the upper limit
  decrementPower(true, 1);                  // always reduce by 1 in case vbatt is too high
  float fakeGridp = grid.realPower + 10000; // cancel out -ve values
  float fakeUpperLimit = upperChargerLimit + 10000;
  float reductionAmount = fakeGridp - fakeUpperLimit; // will always be +ve unless voltage too high may be -ve
  reductionAmount = reductionAmount * 0.7;            // don't overshoot
  if (vbattery > 55)
  {
    if (reductionAmount > 200)
    {
      reductionAmount = 200;
    }
  }
  int stepAmount = (reductionAmount / (12800 / range)) + 1; // react faster to large change
  float target = startingChargerPower - reductionAmount;
  if (reductionAmount > 0) // don't bother if its -ve
  {
    float chargerPower = startingChargerPower;
    Serial.println("decrease amount = " + (String)reductionAmount);
    // Serial.println("reduce target:" + String(target));
    while (chargerPower > target && !isAtMinPower())
    {
      chargerPower = readCharger();
      decrementPower(true, stepAmount);
      // delay(5);  // Damping coefficient, can be reduced if we don't overshoot too badly
    }
  }
}

static void saveCheapChargePLimit()
{
  if (cheapChargePLimitSaved)
    return;

  savedCheapChargePLimit = chargerPLimit;
  cheapChargePLimitSaved = true;
  Serial.println("CheapCharge: saved chargerPLimit=" + String(savedCheapChargePLimit));
}

static void restoreCheapChargePLimit()
{
  if (!cheapChargePLimitSaved)
    return;

  chargerPLimit = savedCheapChargePLimit;
  cheapChargePLimitSaved = false;
  Serial.println("CheapCharge: restored chargerPLimit=" + String(chargerPLimit));
}

// Set grid import target band and charger power cap used during cheap charge.
// At 00:01, grid import above 2.4 kW indicates that the car is charging. If not,
// retain normal cheap-rate limits. If the car later stops, the house charger will
// reach its power/current limit and this mode automatically falls back safely.
void applyCheapChargeLimits()
{
  saveCheapChargePLimit();

  if (isCarChargeDetectionPoint() && !carChargeDetectionComplete)
  {
    carChargeDetected = grid.realPower > carChargeDetectionWatts;
    carChargeDetectionComplete = true;
    Serial.println("CheapCharge: car detected=" + String(carChargeDetected ? 1 : 0) +
                   ", grid=" + String(grid.realPower));
  }

  if (carChargeDetected &&
      grid.realPower < 4800 &&
      (chargerPower >= chargerPLimit || charger.Irms >= current_limit))
  {
    carChargeDetected = false;
    Serial.println("CheapCharge: car load ended and house charger reached limit; using normal cheap limits");
  }

  if (carChargeDetected && isCarChargeWindow())
  {
    lowerChargerLimit = 4800;
    upperChargerLimit = 5300;
  }
  else
  {
    lowerChargerLimit = 2400;
    upperChargerLimit = 2900;
  }
  if (chargerPLimit != 2900)
  {
    Serial.println("CheapCharge: applying chargerPLimit=2900 (was " + String(chargerPLimit) + ")");
  }
  chargerPLimit = 2900;
}

// Restore the normal grid-following thresholds based on current charger state.
void restoreNormalChargeLimits()
{
  if (powerOn) {
    upperChargerLimit = 100;
    lowerChargerLimit = 0;
  } else {
    upperChargerLimit = 0;
    lowerChargerLimit = -100;
  }
}

// Exit cheap-charge state cleanly.
// voltageLimitExit == true : voltage limit was hit; ramp down and latch the exit flag.
// voltageLimitExit == false: the window ended naturally; restore limits and let normal
//                            logic continue with whatever the charger is already doing.
void exitCheapCharge(bool voltageLimitExit)
{
  cheapChargeActive = false;
  cheapChargeVoltageHigh = false;
  carChargeDetected = false;
  carChargeDetectionComplete = false;
  GTIenabled = true;
  if (voltageLimitExit)
  {
    cheapChargeVoltageExit = true;
    Serial.println("CheapCharge: exited by voltage limit");
    rampDown();
    turnPowerOff(); // restores limits to 0/-100 and calls turnGTIOn()
    restoreCheapChargePLimit();
  }
  else
  {
    Serial.println("CheapCharge: exited by window end");
    restoreCheapChargePLimit();
    restoreNormalChargeLimits();
    if (!powerOn)
      turnGTIOn();
  }
}

void adjustCharger()
{
  float vbatt = readBattery();
  float activeVoltageLimit = cheapChargeActive ? cheapChargeVoltageLimit : voltageLimit;
  bool vLimitHit = voltageLimitReached2();
  if (vbatt > activeVoltageLimit)
  {
    decrementPower(true, cheapChargeActive ? 2 : 30);
  }

  // Cheap-charge policy remains active for the full configured window.
  // At 58.8 V the charger now makes small downward corrections and resumes below
  // 58.55 V, keeping it in absorption mode rather than shutting down completely.
  if (cheapChargeActive)
  {
    GTIenabled = false;
    turnGTIOff();
    if (!powerOn)
    {
      turnPowerOn(); // resets limits to 100/0; re-applied below
      if (vbatt > 54)
        turnAfterburnerOn();
      readGrid();
      for (int i = 0; i < 10; i++) // stabilise readings after power-on
        readCharger();
    }
    applyCheapChargeLimits(); // always re-apply in case turnPowerOn or other code reset them
  }

  // Solis charger permission check (fail-closed) — skipped during cheap charge.
  // If the charger is already running and Solis permission has been revoked
  // (PV gone, poll failure, etc.), ramp down and switch off cleanly.
  if (powerOn && !solisChargerAllowed && !cheapChargeActive)
  {
    Serial.println("Solis charger permission revoked - ramping down AC charger");
    rampDown();
    turnPowerOff();
    return;
  }

  //  if (vbatt )
  //  {
  //    maintainVoltage();
  //  }
  //  else
  float presentChargerPower = readCharger();
  if (presentChargerPower > chargerPLimit)
  {
    Serial.println(" " + (String)presentChargerPower);
  }
  if (grid.realPower > upperChargerLimit ||
      (cheapChargeActive ? vLimitHit : vbatt > activeVoltageLimit) ||
      presentChargerPower > chargerPLimit)
  {
    bool atMinPower = isAtMinPower();
    if (atMinPower && powerOn && !cheapChargeActive)
    {
      Serial.println("turning off , setting pin HIGH");
      turnPowerOff(); // turn off outside cheap-charge hold mode
    }
    else if (!atMinPower)
    {
      reduceChargerPower(presentChargerPower);
    }
  }
  else if (SOC < 99 && grid.realPower < lowerChargerLimit && (solisChargerAllowed || cheapChargeActive))
  {
    if (!powerOn)
    {
      Serial.println("turning on , setting pin LOW");
      turnPowerOn(); // turn on
                     // allow spike
      if(vbatt > 54)
        turnAfterburnerOn();
      readGrid();
      for (int i = 0; i < 10; i++) // reading the charger a few times stops the power on spike
      {
        readCharger();
      }
      presentChargerPower = readCharger();
    }
    increaseChargerPower(presentChargerPower);
  }
  if (powerOn)
  {
    //balancePSUs();
  }
}

bool isAtMaxPower()
{
  for (int i = 0; i < psu_count; i++)
  {
    if (psu_resistance_values[i] > 0)
    {
      return false;
    }
  }
  Serial.println("MAX POWER");

  for (int i = 0; i < psu_count; i++)
  {
    psu_resistance_values[i] = range - 1;
  }
  writePowerValuesToPSUs();
  if (afterburnerOn)
  {
    wifiLoop();
    turnPowerOff();
    delay(3000);
    turnPowerOn();
    turnAfterburnerOn();
  }
  else
  {

    turnAfterburnerOn();
    delay(6000);
    return false;
  }
  return true;
}
