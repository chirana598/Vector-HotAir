// ============================================================================
//  Hot Air Station Controller — STM32F103 + MAX6675 + 858D   v2.0 (FreeRTOS)
//
//  platformio.ini:
//    lib_deps = stm32duino/STM32duino FreeRTOS
//               olikraus/U8g2, br3ttb/PID, mathertel/RotaryEncoder,
//               khoih-prog/FlashStorage_STM32, adafruit/MAX6675 library
//
//  TASKS
//   Control (prio 4)  250 ms frame. ONLY task that touches the MAX6675, the
//                     PID, the PROTECT relay ON edge and the triac enable.
//                     Feeds the hardware watchdog (only while Logic is alive).
//   Logic   (prio 3)  10 ms: buttons, START key, stand reed, sleep/off timers,
//                     fan (pot + cooldown), cooldown mode, LED, Control watch.
//                     ONLY task that touches the ADC and the fan PWM.
//   Buzzer  (prio 3)  plays beeps from a queue (BUZZ() never blocks).
//   UI      (prio 2)  display, menus, rotary encoder, flash saves.
//
//  Triac firing is done by TIM1 compare interrupts started from the zero-cross
//  ISR (no busy-wait in an ISR, no polling). The ISRs never call FreeRTOS.
//
//  TEMPERATURE CHAIN
//    raw MAX6675  ->  + TC offset (menu)  ->  tcTemp      (sensor side, used
//                                                          for safety/cooldown)
//    tcTemp       ->  calibrateTemp()     ->  tipTemp     (shown + controlled)
//
//    calibrateTemp(): <= 80 C  -> raw value, untouched
//                     >  80 C  -> airflow-cooled "real tip" value from the
//                                 CAL tables, blended by fan speed. Faded in
//                                 over CAL_BLEND_C so the display never jumps.
// ============================================================================
#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include <IWatchdog.h>
#include <U8g2lib.h>
#include <PID_v1.h>
#include <RotaryEncoder.h>
#include <FlashStorage_STM32.h>
#include <max6675.h>

// ============================================================================
//  PINS
// ============================================================================
#define ZC_PIN PA0
#define REED_PIN PA8
#define MAX6675_MISO PA6
#define MAX6675_SCK PA5
#define MAX6675_CS PA4

#define START_PIN PA3
#define FAN_POT_PIN PA2
#define ENC_DT_PIN PB3
#define ENC_CLK_PIN PA15
#define ENC_SW_PIN PB4

#define TRIAC_PIN PA1
#define FAN_PWM_PIN PA7 // TIM3_CH2
#define PROTECT_PIN PB0

#define LED_R_PIN PB12
#define LED_G_PIN PB13
#define LED_B_PIN PB14
#define BUZZ_PIN PB15

// ============================================================================
//  CONSTANTS
// ============================================================================
#define VERSION "v2.0"
#define DEG "\xc2\xb0"

#define TEMP_MIN 50
#define TEMP_MAX 425
#define TEMP_DEFAULT 235
#define TEMP_SLEEP 45
#define TEMP_STEP 5
#define TEMP_COOL_THRESHOLD 80 // fan keeps running until the TC is below this
#define TEMP_COOL_HYST 10

#define TIME2SLEEP 5 // minutes
#define TIME2OFF 15  // minutes

// ---- RTOS ------------------------------------------------------------------
#define WATCHDOG_ENABLE 1 // set 0 while debugging over SWD
#define WATCHDOG_US 2000000UL
#define STACK_CONTROL 384 // words
#define STACK_LOGIC 320
#define STACK_BUZZER 128
#define STACK_UI 768
#define PRIO_CONTROL 4
#define PRIO_LOGIC 3
#define PRIO_BUZZER 3
#define PRIO_UI 2

#define FRAME_MS 250
#define LOGIC_MS 10
#define DRAW_INTERVAL 100
#define CONTROL_STALL_MS 1000 // Logic cuts the heater if Control stops
#define LOGIC_STALL_MS 1000   // Control stops feeding the WDT if Logic stops

// ---- Triac phase control -----------------------------------------------------
#define TRIAC_TIMER TIM1 // must not be used by tone/servo/PWM in your variant
#define HALF_CYCLE_US 10000UL // 50 Hz mains
#define TRIAC_PULSE_US 500
#define ZC_BLANK_US 500

// ---- Sensor -----------------------------------------------------------------
#define SMOOTHIE 0.5f // light filter on the raw TC (1.0 = no filtering)
#define TC_FAULT_COUNT 2
#define RAW_CUTOFF 600.0f // hard limit on the RAW thermocouple reading

// ---- Fan --------------------------------------------------------------------
#define FAN_MIN 144
#define FAN_MAX 255
#define POT_FILTER 0.2f
bool FAN_INV = false;

// ---- Power -----------------------------------------------------------------
#define PREHEAT_GAP 100          // C: bigger gap -> limited power
#define PREHEAT_POWER_LIMIT 50   // %
#define PROTECT_SETTLE_FRAMES 2  // relay closed this many frames before triac

#define BEEP_ENABLE true
#define LONG_PRESS_TIME 650
#define DEBOUNCE_TIME 30
#define STAND_DEBOUNCE 5 // x LOGIC_MS

// ============================================================================
//  AIRFLOW CALIBRATION
//  X = what the MAX6675 reads, Y = real temperature at the nozzle.
//  Below CAL_START_C the raw reading is used as is. Above it the value is
//  replaced by the table value, interpolated between the low-fan and high-fan
//  columns according to the fan duty. Above the last point the table is
//  extrapolated with the slope of the last segment.
// ============================================================================
#define CAL_ENABLE true
#define CAL_START_C 80.0f
#define CAL_BLEND_C 30.0f // fade-in range above CAL_START_C (0 = hard switch)
#define CAL_N 11

const float CAL_SET[CAL_N] = {50, 80, 110, 140, 170, 200, 250, 300, 350, 400, 425};
const float CAL_ACT_LOWFAN[CAL_N] = {48, 70, 90, 108, 125, 145, 173, 204, 232, 267, 297};    // near FAN_MIN
const float CAL_ACT_HIGHFAN[CAL_N] = {53, 75, 98, 120, 140, 164, 199, 232, 268, 302, 324};   // at FAN_MAX

// ============================================================================
//  MODES / FAULTS
//   OFF = disarmed, SLEEP = heater off (stand/timer), RUN/HOLD = heating,
//   COOLDOWN = heater off, fan at max until the nozzle is cold
// ============================================================================
#define MODE_OFF 0
#define MODE_SLEEP 1
#define MODE_RUN 2
#define MODE_HOLD 3
#define MODE_COOLDOWN 4

#define FAULT_NONE 0
#define FAULT_OVERTEMP 1
#define FAULT_SENSOR 2

// ============================================================================
//  DATA STRUCTURES
// ============================================================================
const uint32_t EEPROM_IDENT = 0xDEAD8588;

struct Settings // layout unchanged -> saved settings are kept
{
  uint32_t signature;
  uint16_t DefaultTemp;
  uint16_t SleepTemp;
  uint8_t time2sleep;
  uint8_t time2off;
  bool beepEnable;
  float tempOffset;
};
Settings settings;

struct Telemetry
{
  float raw;   // filtered raw MAX6675
  float tc;    // raw + offset
  float tip;   // calibrated (shown / controlled)
  bool tcOK;
  uint8_t pct; // phase-angle power
};

struct BuzzCmd
{
  uint16_t ms;
  uint8_t count;
};

// ============================================================================
//  FORWARD DECLARATIONS
// ============================================================================
void BUZZ(long duration = 200, int buzzcount = 1);
void setMode(uint8_t m);
void heaterCut();
void menuEnter();
void menuExit();
void buttonFlush();
void saveSettings();
void SetupScreen();
void MessageScreen(const char *Items[], uint8_t n);
uint8_t MenuScreen(const char *Items[], uint8_t n, uint8_t selected);
float InputScreen(const char *Items[], bool isfloat = false);

// ============================================================================
//  HARDWARE OBJECTS
// ============================================================================
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g(U8G2_R0);
RotaryEncoder encoder(ENC_DT_PIN, ENC_CLK_PIN, RotaryEncoder::LatchMode::TWO03);
MAX6675 thermocouple(MAX6675_SCK, MAX6675_CS, MAX6675_MISO);
HardwareTimer *triacTimer = nullptr;

// ============================================================================
//  MENU STRINGS
// ============================================================================
const char *SetupItems[] = {"Setup Menu", "Temp Settings", "Timers", "Buzzer", "Information", "Return"};
const char *TempItems[] = {"Temp Settings", "Default Temp", "Sleep Temp", "TC Offset", "Return"};
const char *TimerItems[] = {"Timer Settings", "Sleep Timer", "Off Timer", "Return"};
const char *BuzzerItems[] = {"Buzzer", "Disable", "Enable"};
const char *DefaultTempItems[] = {"Default Temp", "deg C"};
const char *SleepTempItems[] = {"Sleep Temp", "deg C"};
const char *OffsetItems[] = {"TC Offset", "deg C"};
const char *SleepTimerItems[] = {"Sleep Timer", "Minutes"};
const char *OffTimerItems[] = {"Off Timer", "Minutes"};
const char *OverTEMPmessage[] = {"OVER TEMP", "CHECK SENSOR"};
const char *SensorMessage[] = {"SENSOR FAULT", "CHECK TC WIRE"};
const char *InternalError[] = {"INTERNAL ERROR", "CHECK MCU"};
const char *WdtMessage[] = {"WDT RESET!", "Task hung,", "heater cut."};

// ============================================================================
//  SHARED STATE
// ============================================================================
volatile uint8_t mode = MODE_OFF; // written via setMode()/modeCAS() only

// settings (UI writes, others read)
volatile uint16_t SetTemp = TEMP_DEFAULT;
volatile float TempOffset = 0;
uint16_t DefaultTemp = TEMP_DEFAULT;
uint16_t SleepTemp = TEMP_SLEEP; // kept in settings; heater is off in SLEEP
uint8_t time2sleep = TIME2SLEEP;
uint8_t time2off = TIME2OFF;
bool beepEnable = BEEP_ENABLE;

// measured temperatures (written by Control)
volatile float tcTemp = 0;  // raw + offset
volatile float tipTemp = 0; // calibrated
volatile bool tcValid = false;
volatile uint8_t outputPct = 0;

// Logic-owned
volatile bool onStand = false;
volatile bool standSleep = false;
volatile uint8_t fanDrive = 0; // logical fan duty, 0 = stopped
volatile uint32_t sleepmillis = 0;
volatile uint32_t idleSeconds = 0;
volatile bool userActivity = false;
volatile bool coolLatch = false; // sensor fault while hot: keep fan on

// inter-task flags
volatile uint8_t menuDepth = 0; // >0: triac forbidden (menus/messages)
volatile uint8_t faultPending = FAULT_NONE;
volatile bool setupRequested = false;
volatile bool uiOwnsButton = false;
volatile bool safetyOK = false;
volatile uint8_t protectFrames = 0;
volatile uint32_t controlBeat = 0;
volatile uint32_t logicBeat = 0;
bool wdtResetFlag = false;

// triac
volatile uint32_t firingDelayUS = HALF_CYCLE_US;
volatile bool triacArmed = false;
volatile bool zcFired = true;

// Control private
float SmoothedTEMP = 0;
bool tempInit = false;
uint8_t tcFaultCount = 0;
bool pidActive = false;
double Input = 0, Output = 0, Setpoint = 0;
double aggKp = 20, aggKi = 0.8, aggKd = 12;
double consKp = 8, consKi = 0.2, consKd = 15;
PID ctrl(&Input, &Output, &Setpoint, aggKp, aggKi, aggKd, DIRECT);

Telemetry tele = {0, 0, 0, false, 0};

// Logic private
uint8_t coolReturn = MODE_OFF;

TaskHandle_t controlTaskHandle = NULL;
QueueHandle_t buzzerQueue = NULL;

// ============================================================================
//  SMALL HELPERS
// ============================================================================
static inline TickType_t tms(uint32_t ms)
{
  TickType_t t = pdMS_TO_TICKS(ms);
  return t ? t : 1;
}

static inline bool activeMode(uint8_t m) { return m == MODE_RUN || m == MODE_HOLD; }

static inline void wdtFeed()
{
#if WATCHDOG_ENABLE
  IWatchdog.reload();
#endif
}

Telemetry teleGet()
{
  Telemetry t;
  taskENTER_CRITICAL();
  t = tele;
  taskEXIT_CRITICAL();
  return t;
}

bool takeEvent(volatile bool &flag)
{
  bool v;
  taskENTER_CRITICAL();
  v = flag;
  flag = false;
  taskEXIT_CRITICAL();
  return v;
}

void fatalHalt()
{
  digitalWrite(TRIAC_PIN, LOW);
  digitalWrite(PROTECT_PIN, LOW);
  for (;;)
  {
    for (volatile uint32_t i = 0; i < 300000; i++)
    {
    }
  }
}

extern "C" void vApplicationStackOverflowHook(TaskHandle_t, char *)
{
  fatalHalt();
}

// ============================================================================
//  AIRFLOW CALIBRATION
// ============================================================================
// Linear interpolation, extrapolating with the end segments' slope
static float interpLinear(const float *x, const float *y, uint8_t n, float v)
{
  uint8_t i = 0;
  while (i < n - 2 && v > x[i + 1])
    i++;
  float t = (v - x[i]) / (x[i + 1] - x[i]);
  return y[i] + t * (y[i + 1] - y[i]);
}

// tc  : what the thermocouple sees (raw + offset)
// fan : logical fan duty currently applied (0 = stopped)
// returns the temperature to display and to control
float calibrateTemp(float tc, uint8_t fan)
{
#if !CAL_ENABLE
  return tc;
#endif
  if (tc <= CAL_START_C)
    return tc; // below 80 C: raw MAX6675
  if (fan < FAN_MIN)
    return tc; // no airflow -> nothing cools the sensor

  float f = (float)((int)fan - FAN_MIN) / (float)(FAN_MAX - FAN_MIN);
  f = constrain(f, 0.0f, 1.0f);

  float lo = interpLinear(CAL_SET, CAL_ACT_LOWFAN, CAL_N, tc);
  float hi = interpLinear(CAL_SET, CAL_ACT_HIGHFAN, CAL_N, tc);
  float act = lo + f * (hi - lo);

  float w = 1.0f;
  if (CAL_BLEND_C > 0.0f)
    w = constrain((tc - CAL_START_C) / CAL_BLEND_C, 0.0f, 1.0f);

  return tc + w * (act - tc);
}

// ============================================================================
//  TRIAC  (zero-cross ISR starts a delay, compare interrupts fire the gate)
//  No FreeRTOS calls in any of these.
// ============================================================================
void triacFireCb() // TIM compare 1: gate ON, once per zero-cross
{
  if (triacArmed && !zcFired)
  {
    zcFired = true;
    digitalWrite(TRIAC_PIN, HIGH);
  }
}

void triacEndCb() // TIM compare 2: gate OFF (always safe)
{
  digitalWrite(TRIAC_PIN, LOW);
}

void zeroCrossISR()
{
  if (!triacArmed)
    return;
  zcFired = false;
  triacTimer->setCount(0);
  triacTimer->setCaptureCompare(1, firingDelayUS, TICK_COMPARE_FORMAT);
  triacTimer->setCaptureCompare(2, firingDelayUS + TRIAC_PULSE_US, TICK_COMPARE_FORMAT);
}

void triacOff()
{
  triacArmed = false;
  digitalWrite(TRIAC_PIN, LOW);
  outputPct = 0;
}

void setTriacPower(uint8_t pct) // Control task only
{
  if (pct == 0)
  {
    triacOff();
    return;
  }
  if (pct > 100)
    pct = 100;
  uint32_t range = HALF_CYCLE_US - ZC_BLANK_US - TRIAC_PULSE_US;
  firingDelayUS = ZC_BLANK_US + ((100 - pct) * range / 100);
  triacArmed = true;
  outputPct = pct;
}

// ============================================================================
//  HEATER SAFETY
// ============================================================================
// Callable from ANY task: triac and relay off right now
void heaterCut()
{
  triacArmed = false;
  digitalWrite(TRIAC_PIN, LOW);
  digitalWrite(PROTECT_PIN, LOW);
  protectFrames = 0;
  outputPct = 0;
}

// Relay may be closed
bool protectPermitted()
{
  return safetyOK && faultPending == FAULT_NONE && activeMode(mode);
}

// Triac may fire
bool heaterPermitted()
{
  return protectPermitted() && menuDepth == 0 && tcValid &&
         fanDrive >= FAN_MIN && !onStand;
}

// ============================================================================
//  MODE HANDLING
// ============================================================================
void setMode(uint8_t m)
{
  bool changed = false;
  taskENTER_CRITICAL();
  if (mode != m)
  {
    mode = m;
    changed = true;
  }
  taskEXIT_CRITICAL();
  if (!changed)
    return;

  if (!activeMode(m))
    heaterCut();
  if (m == MODE_RUN)
  {
    sleepmillis = millis();
    userActivity = true;
  }
}

// Atomic conditional change (RUN <-> HOLD done by Control)
bool modeCAS(uint8_t from, uint8_t to)
{
  bool ok = false;
  taskENTER_CRITICAL();
  if (mode == from)
  {
    mode = to;
    ok = true;
  }
  taskEXIT_CRITICAL();
  return ok;
}

void raiseFault(uint8_t f)
{
  heaterCut();
  coolLatch = true; // temperature unknown/too high: keep the fan on
  setMode(MODE_OFF);
  faultPending = f;
}

// ============================================================================
//  MENU / BUTTON OWNERSHIP
// ============================================================================
void menuEnter()
{
  taskENTER_CRITICAL();
  menuDepth++;
  taskEXIT_CRITICAL();
  triacArmed = false; // triac off at once; relay stays as is
  digitalWrite(TRIAC_PIN, LOW);
  outputPct = 0;
}

void menuExit()
{
  taskENTER_CRITICAL();
  if (menuDepth)
    menuDepth--;
  taskEXIT_CRITICAL();
}

// ============================================================================
//  BUTTON  (Logic task owns the state machine)
// ============================================================================
enum BtnState
{
  BTN_IDLE,
  BTN_PRESSED,
  BTN_HELD
};
volatile BtnState btnState = BTN_IDLE;
uint32_t btnPressTime = 0;
volatile bool shortPress = false;
volatile bool longPress = false;

void buttonFlush()
{
  taskENTER_CRITICAL();
  btnState = BTN_HELD;
  shortPress = false;
  longPress = false;
  taskEXIT_CRITICAL();
}

void handleButton()
{
  static uint32_t lastDebounce = 0;
  bool pressed = !digitalRead(ENC_SW_PIN);
  uint32_t now = millis();

  switch (btnState)
  {
  case BTN_IDLE:
    if (pressed && (now - lastDebounce > DEBOUNCE_TIME))
    {
      btnPressTime = now;
      btnState = BTN_PRESSED;
    }
    break;
  case BTN_PRESSED:
    if (!pressed)
    {
      lastDebounce = now;
      if (now - btnPressTime >= DEBOUNCE_TIME)
        shortPress = true;
      btnState = BTN_IDLE;
    }
    else if (now - btnPressTime >= LONG_PRESS_TIME)
    {
      longPress = true;
      btnState = BTN_HELD;
    }
    break;
  case BTN_HELD:
    if (!pressed)
    {
      lastDebounce = now;
      btnState = BTN_IDLE;
    }
    break;
  }
}

void processButton() // only when no menu is active
{
  if (takeEvent(shortPress))
  {
    userActivity = true;
    if (mode == MODE_SLEEP && !onStand) // wake from sleep; OFF needs START
    {
      standSleep = false;
      setMode(MODE_RUN);
      BUZZ(40, 1);
    }
  }

  if (takeEvent(longPress))
  {
    BUZZ(120, 2);
    menuEnter(); // released by SetupScreen() on exit
    setupRequested = true;
  }
}

// START key: toggles arm / disarm
void STARTCheck()
{
  static bool lastState = HIGH;
  static uint32_t lastDebounce = 0;
  bool state = digitalRead(START_PIN);
  uint32_t now = millis();

  if (state != lastState && (now - lastDebounce > DEBOUNCE_TIME))
  {
    lastDebounce = now;
    lastState = state;
    if (state == LOW)
    {
      standSleep = false;
      if (activeMode(mode)) // disarm is always allowed
      {
        setMode(MODE_OFF);
        BUZZ(200, 1);
      }
      else if (menuDepth == 0) // arm
      {
        setMode(MODE_RUN);
        BUZZ(80, 2);
      }
    }
  }
}

void StandCheck()
{
  static uint8_t cnt = 0;
  bool raw = !digitalRead(REED_PIN);
  if (raw != onStand)
  {
    if (++cnt >= STAND_DEBOUNCE)
    {
      onStand = raw;
      cnt = 0;
    }
  }
  else
    cnt = 0;
}

// ============================================================================
//  BUZZER  (queue + task, never blocks the caller)
// ============================================================================
void BUZZ(long duration, int buzzcount)
{
  if (!beepEnable || !buzzerQueue)
    return;
  BuzzCmd c;
  c.ms = (uint16_t)duration;
  c.count = (uint8_t)buzzcount;
  xQueueSend(buzzerQueue, &c, 0);
}

void BuzzerTask(void *)
{
  BuzzCmd c;
  for (;;)
  {
    if (xQueueReceive(buzzerQueue, &c, portMAX_DELAY) == pdTRUE)
    {
      for (uint8_t i = 0; i < c.count; i++)
      {
        digitalWrite(BUZZ_PIN, HIGH);
        vTaskDelay(tms(c.ms));
        digitalWrite(BUZZ_PIN, LOW);
        if (i + 1 < c.count)
          vTaskDelay(tms(c.ms));
      }
    }
  }
}

// ============================================================================
//  CONTROL TASK: sensor + thermostat
// ============================================================================
void SENSORCheck()
{
  float raw = thermocouple.readCelsius(); // NAN when the thermocouple is open
  bool valid = !isnan(raw) && raw >= 0.0f && raw <= 1023.75f;

  if (!valid)
  {
    if (tcFaultCount < 255)
      tcFaultCount++;
    if (tcFaultCount >= TC_FAULT_COUNT)
    {
      tcValid = false;
      tempInit = false;
      if (activeMode(mode))
        raiseFault(FAULT_SENSOR);
    }
    return; // never let NAN into the filter
  }

  tcFaultCount = 0;
  tcValid = true;

  if (!tempInit)
  {
    SmoothedTEMP = raw;
    tempInit = true;
  }
  else
    SmoothedTEMP += SMOOTHIE * (raw - SmoothedTEMP);

  float tc = SmoothedTEMP + TempOffset;
  tcTemp = tc;
  tipTemp = calibrateTemp(tc, fanDrive);

  // protection on BOTH the raw and the calibrated value
  if (activeMode(mode) && (tc > RAW_CUTOFF || tipTemp > TEMP_MAX + 20))
    raiseFault(FAULT_OVERTEMP);
}

void stopHeating()
{
  Output = 0;
  triacOff();
  if (pidActive)
  {
    ctrl.SetMode(MANUAL);
    pidActive = false;
  }
}

void Thermostat()
{
  // relay: HIGH is written here and nowhere else
  bool prot = protectPermitted();
  digitalWrite(PROTECT_PIN, prot ? HIGH : LOW);
  if (prot)
  {
    if (!protectPermitted()) // closes the race with a cut that arrived just now
      heaterCut();
    else if (protectFrames < 255)
      protectFrames++;
  }
  else
    protectFrames = 0;

  if (!heaterPermitted() || protectFrames < PROTECT_SETTLE_FRAMES)
  {
    stopHeating();
    return;
  }

  if (!pidActive)
  {
    ctrl.SetMode(AUTOMATIC);
    pidActive = true;
  }

  Setpoint = (SetTemp > TEMP_MAX) ? TEMP_MAX : SetTemp; // desired tip temp
  Input = tipTemp;                                      // calibrated tip temp

  float gap = fabsf((float)(Setpoint - Input));
  bool nearTarget = gap < 25;
  ctrl.SetTunings(nearTarget ? consKp : aggKp,
                  nearTarget ? consKi : aggKi,
                  nearTarget ? consKd : aggKd);

  double cap = 100.0;
  if ((Setpoint - Input) > PREHEAT_GAP)
    cap = PREHEAT_POWER_LIMIT;
  ctrl.SetOutputLimits(0, cap); // also anti-windup

  ctrl.Compute();

  if (gap <= 3)
    modeCAS(MODE_RUN, MODE_HOLD);
  else if (gap >= 6)
    modeCAS(MODE_HOLD, MODE_RUN);

  if (isnan(Output) || Output < 0)
    Output = 0;
  if (Output > cap)
    Output = cap;

  setTriacPower((uint8_t)(Output + 0.5));
  if (!heaterPermitted()) // cut that arrived while we were computing
    triacOff();
}

void publishTelemetry()
{
  Telemetry t;
  t.raw = SmoothedTEMP;
  t.tc = tcTemp;
  t.tip = tipTemp;
  t.tcOK = tcValid;
  t.pct = outputPct;
  taskENTER_CRITICAL();
  tele = t;
  taskEXIT_CRITICAL();
}

void ControlTask(void *)
{
  TickType_t lastWake = xTaskGetTickCount();

  for (;;)
  {
    controlBeat = millis();
    // feed the watchdog only while the Logic task is alive too
    if ((uint32_t)(millis() - logicBeat) < LOGIC_STALL_MS)
      wdtFeed();

    SENSORCheck();
    Thermostat();
    publishTelemetry();

    vTaskDelayUntil(&lastWake, tms(FRAME_MS));
  }
}

// ============================================================================
//  LOGIC TASK
// ============================================================================
// Is the nozzle hot enough that the fan must keep running?
bool needCool()
{
  static bool hot = false;

  if (coolLatch)
  {
    if (tcValid && tcTemp < TEMP_COOL_THRESHOLD - TEMP_COOL_HYST)
      coolLatch = false;
    else
      return true;
  }
  if (!tcValid)
    return false;

  float t = tcTemp; // conservative: sensor side, not the calibrated value
  if (hot)
    hot = t > (TEMP_COOL_THRESHOLD - TEMP_COOL_HYST);
  else
    hot = t > TEMP_COOL_THRESHOLD;
  return hot;
}

void CoolCheck()
{
  uint8_t m = mode;
  bool hot = needCool();
  if (hot && (m == MODE_OFF || m == MODE_SLEEP))
  {
    coolReturn = m;
    setMode(MODE_COOLDOWN);
  }
  else if (!hot && m == MODE_COOLDOWN)
    setMode(coolReturn);
}

void FanControl()
{
  static float pot = -1;
  uint16_t a = analogRead(FAN_POT_PIN);
  if (pot < 0)
    pot = a;
  else
    pot += POT_FILTER * (a - pot);

  uint8_t potPWM = (uint8_t)map((long)pot, 0, 4095, FAN_MIN, FAN_MAX);
  uint8_t m = mode;

  uint8_t drive = 0;
  if (activeMode(m) && !onStand)
    drive = potPWM;
  else if (needCool())
    drive = FAN_MAX;

  fanDrive = drive;
  uint8_t out = (drive == 0) ? 0 : drive;
  analogWrite(FAN_PWM_PIN, FAN_INV ? 255 - out : out);
}

void SLEEPCheck() // only when no menu is active
{
  uint8_t m = mode;

  if (userActivity)
  {
    userActivity = false;
    sleepmillis = millis();
  }
  idleSeconds = (millis() - sleepmillis) / 1000UL;
  uint32_t idleMin = idleSeconds / 60UL;

  // lifted from the stand -> wake
  if (standSleep && !onStand && (m == MODE_SLEEP || m == MODE_COOLDOWN))
  {
    standSleep = false;
    setMode(MODE_RUN);
    BUZZ(100, 1);
    return;
  }

  if (activeMode(m) && onStand)
  {
    standSleep = true;
    setMode(MODE_SLEEP);
    BUZZ(150, 1);
  }
  else if (activeMode(m) && time2sleep > 0 && idleMin >= time2sleep)
  {
    standSleep = false;
    setMode(MODE_SLEEP);
    BUZZ(400, 2);
  }
  else if (m == MODE_SLEEP && time2off > 0 && idleMin >= time2off)
  {
    standSleep = false;
    setMode(MODE_OFF);
    BUZZ(400, 1);
  }
}

// common-anode LED: LOW = on
static inline bool blinkPhase(uint32_t interval)
{
  if (interval < 50)
    interval = 50;
  return (millis() / interval) & 1;
}

void LED_Handler()
{
  bool r = false, g = false, b = false; // true = lit
  bool hot = tcTemp > 60;

  switch (mode)
  {
  case MODE_OFF:
    r = hot;
    break;
  case MODE_SLEEP:
    if (hot)
      r = true;
    else
      g = blinkPhase(1000);
    break;
  case MODE_RUN:
    r = blinkPhase((uint32_t)map((long)outputPct, 100, 0, 100, 3000));
    break;
  case MODE_HOLD:
    r = true;
    break;
  case MODE_COOLDOWN:
    b = blinkPhase((uint32_t)map((long)fanDrive, FAN_MAX, FAN_MIN, 100, 3000));
    break;
  }
  digitalWrite(LED_R_PIN, r ? LOW : HIGH);
  digitalWrite(LED_G_PIN, g ? LOW : HIGH);
  digitalWrite(LED_B_PIN, b ? LOW : HIGH);
}

void LogicTask(void *)
{
  TickType_t lastWake = xTaskGetTickCount();

  for (;;)
  {
    logicBeat = millis();

    StandCheck();
    handleButton();
    STARTCheck();

    if (menuDepth == 0)
    {
      processButton();
      SLEEPCheck();
    }
    else if (!uiOwnsButton)
    {
      shortPress = false; // plain menus poll the pin themselves
      longPress = false;
    }

    CoolCheck();
    FanControl();
    LED_Handler();

    // Control task stalled? kill the heater
    if ((uint32_t)(millis() - controlBeat) > CONTROL_STALL_MS)
      heaterCut();

    vTaskDelayUntil(&lastWake, tms(LOGIC_MS));
  }
}

// ============================================================================
//  ROTARY ENCODER  (UI task only)
// ============================================================================
float rotaryMin, rotaryMax, rotaryStep, rotaryOffset, rotaryBaseValue;

void rotaryISR() { encoder.tick(); }

void setRotary(float rmin, float rmax, float rstep, float rvalue)
{
  rotaryMin = rmin;
  rotaryMax = rmax;
  rotaryStep = rstep;
  rotaryBaseValue = rvalue;
  rotaryOffset = encoder.getPosition();
}

float getRotary()
{
  int16_t delta = (int16_t)(encoder.getPosition() - rotaryOffset);
  float value = rotaryBaseValue + delta * rotaryStep;
  if (value < rotaryMin)
  {
    value = rotaryMin;
    rotaryOffset = encoder.getPosition();
    rotaryBaseValue = rotaryMin;
  }
  if (value > rotaryMax)
  {
    value = rotaryMax;
    rotaryOffset = encoder.getPosition();
    rotaryBaseValue = rotaryMax;
  }
  return value;
}

void ROTARYCheck()
{
  static uint16_t lastSet = 0;
  uint16_t s = (uint16_t)getRotary();
  SetTemp = s;
  if (s != lastSet)
  {
    lastSet = s;
    userActivity = true;
  }
}

// ============================================================================
//  UI: faults
// ============================================================================
void UIFaultCheck()
{
  uint8_t f = faultPending;
  if (f == FAULT_NONE)
    return;

  menuEnter();
  faultPending = FAULT_NONE; // heater already cut, mode already OFF
  if (f == FAULT_OVERTEMP)
    MessageScreen(OverTEMPmessage, 2);
  else
    MessageScreen(SensorMessage, 2);
  menuExit();
  sleepmillis = millis();
}

// ============================================================================
//  MAIN SCREEN
// ============================================================================
void MainScreen()
{
  Telemetry t = teleGet();
  uint8_t m = mode;
  uint8_t fd = fanDrive;
  uint16_t setT = SetTemp;

  uint8_t fanPct = (fd < FAN_MIN) ? 0 : (uint8_t)map(fd, FAN_MIN, FAN_MAX, 1, 100);
  uint8_t pwrPct = (m == MODE_OFF) ? 0 : t.pct;

  int32_t remaining = (int32_t)time2sleep * 60 - (int32_t)idleSeconds;

  u8g.firstPage();
  do
  {
    u8g.setFont(u8g2_font_9x15_tf);
    u8g.setFontPosTop();

    // ── Top bar ─────────────────────────────────────────────────────────
    if (activeMode(m))
      u8g.drawButtonUTF8(0, 0, U8G2_BTN_INV, 15, 1, 1, "ARMED");
    else
      u8g.drawStr(0, 0, "DISARMED");

    if (activeMode(m) && time2sleep > 0 && remaining >= 0 && remaining <= 60)
    {
      u8g.setCursor(58, 0);
      u8g.print((int)remaining);
    }

    u8g.setCursor(90, 0);
    switch (m)
    {
    case MODE_OFF:
      u8g.print(F("OFF"));
      break;
    case MODE_SLEEP:
      u8g.print(F("STBY"));
      break;
    case MODE_HOLD:
      u8g.print(F("HOLD"));
      break;
    case MODE_RUN:
      u8g.print(F("HEAT"));
      break;
    case MODE_COOLDOWN:
      u8g.print(F("COOL"));
      break;
    default:
      u8g.print(F("-----"));
      break;
    }

    u8g.drawHLine(0, 14, 128);

    // ── Centre: large temperature (calibrated tip value) ───────────────
    u8g.setFont(u8g2_font_fub25_tf);
    u8g.setFontPosTop();
    if (!t.tcOK)
    {
      u8g.setCursor(35, 17);
      u8g.print(F("---"));
    }
    else if (t.tip > TEMP_MAX)
    {
      u8g.setCursor(35, 17);
      u8g.print(F("OVT"));
    }
    else
    {
      uint16_t v = (t.tip < 0) ? 0 : (uint16_t)t.tip;
      u8g.setCursor((v < 10) ? 85 : (v < 100) ? 68 : 48, 17);
      u8g.print(v);
    }

    u8g.setFont(u8g2_font_9x15_tf);
    u8g.setFontPosTop();
    u8g.setCursor(106, 30);
    u8g.print(DEG "C");

    // ── Left column: fan ────────────────────────────────────────────────
    u8g.setCursor(0, 18);
    u8g.print(F("FAN"));
    u8g.setCursor(0, 33);
    if (fanPct >= 99)
      u8g.drawButtonUTF8(0, 34, U8G2_BTN_INV, 5, 1, 1, "MAX");
    else if (fanPct == 0)
      u8g.drawButtonUTF8(0, 34, U8G2_BTN_INV, 5, 1, 1, "OFF");
    else
    {
      u8g.print(fanPct);
      u8g.print(F("%"));
    }

    // ── Bottom bar ──────────────────────────────────────────────────────
    u8g.drawHLine(0, 48, 128);
    u8g.setCursor(0, 51);
    u8g.print(pwrPct);
    u8g.print(F("%"));

    u8g.setCursor(43, 51);
    u8g.print(F("SET:"));
    u8g.setCursor((setT < 100) ? 89 : 80, 51);
    u8g.print(setT);
    u8g.print(DEG "C");

  } while (u8g.nextPage());
}

// ============================================================================
//  MENU SCREENS  (UI task; blocking loops are harmless in an RTOS)
// ============================================================================
uint8_t MenuScreen(const char *Items[], uint8_t n, uint8_t selected)
{
  uint8_t lastsel = selected;
  int8_t arrow = selected ? 1 : 0;
  setRotary(0, n - 2, 1, selected);
  bool lastbtn = !digitalRead(ENC_SW_PIN);

  do
  {
    selected = (uint8_t)getRotary();
    arrow = (int8_t)constrain(arrow + selected - lastsel, 0, 2);
    lastsel = selected;

    u8g.firstPage();
    do
    {
      u8g.setFont(u8g2_font_9x15_tf);
      u8g.setFontPosTop();
      u8g.drawStr(0, 0, Items[0]);
      u8g.drawStr(0, 16 * (arrow + 1), ">");
      for (uint8_t i = 0; i < 3; i++)
      {
        uint8_t idx = selected + i + 1 - arrow;
        if (idx < n)
          u8g.drawStr(12, 16 * (i + 1), Items[idx]);
      }
    } while (u8g.nextPage());

    if (lastbtn && digitalRead(ENC_SW_PIN))
    {
      vTaskDelay(tms(10));
      lastbtn = false;
    }
    vTaskDelay(tms(5));
  } while (digitalRead(ENC_SW_PIN) || lastbtn);

  BUZZ(60, 1);
  return selected;
}

// Waits for press AND release, then flushes the button state machine
void MessageScreen(const char *Items[], uint8_t n)
{
  bool lastbtn = !digitalRead(ENC_SW_PIN);
  u8g.firstPage();
  do
  {
    u8g.drawHLine(0, 0, 128);
    u8g.drawHLine(0, 63, 128);
    u8g.drawVLine(0, 0, 64);
    u8g.drawVLine(127, 0, 64);
    u8g.setFont(u8g2_font_9x15_tf);
    u8g.setFontPosTop();
    for (uint8_t i = 0; i < n; i++)
      u8g.drawStr(4, 4 + i * 15, Items[i]);
  } while (u8g.nextPage());

  do
  {
    if (lastbtn && digitalRead(ENC_SW_PIN))
    {
      vTaskDelay(tms(10));
      lastbtn = false;
    }
    vTaskDelay(tms(5));
  } while (digitalRead(ENC_SW_PIN) || lastbtn);

  while (!digitalRead(ENC_SW_PIN))
    vTaskDelay(tms(5));
  vTaskDelay(tms(20));
  buttonFlush();
}

float InputScreen(const char *Items[], bool isfloat)
{
  bool lastbtn = !digitalRead(ENC_SW_PIN);
  float value = 0;
  do
  {
    value = getRotary();
    u8g.firstPage();
    do
    {
      u8g.setFont(u8g2_font_9x15_tf);
      u8g.setFontPosTop();
      u8g.drawStr(0, 0, Items[0]);
      u8g.setCursor(0, 32);
      u8g.print(F("> "));
      if (!isfloat && value == 0.0f)
        u8g.print(F("Disabled"));
      else
      {
        if (isfloat)
          u8g.print(value, 1);
        else
          u8g.print((int)value);
        u8g.print(F(" "));
        u8g.print(Items[1]);
      }
    } while (u8g.nextPage());

    if (lastbtn && digitalRead(ENC_SW_PIN))
    {
      vTaskDelay(tms(10));
      lastbtn = false;
    }
    vTaskDelay(tms(5));
  } while (digitalRead(ENC_SW_PIN) || lastbtn);
  return value;
}

// Values come from telemetry; the triac is forbidden inside Setup
void InfoScreen()
{
  uiOwnsButton = true;
  buttonFlush();
  bool exiting = false;

  while (!exiting)
  {
    Telemetry t = teleGet();
    uint8_t fd = fanDrive;

    u8g.firstPage();
    do
    {
      u8g.setFont(u8g2_font_6x12_tf);
      u8g.setFontPosTop();

      u8g.setCursor(0, 0);
      u8g.print(F("FW:" VERSION));

      u8g.setCursor(0, 12);
      u8g.print(F("RAW:"));
      u8g.print(t.raw, 1);
      u8g.print(F(" TC:"));
      u8g.print((int)t.tc);

      u8g.setCursor(0, 24);
      u8g.print(F("TIP:"));
      if (t.tcOK)
        u8g.print((int)t.tip);
      else
        u8g.print(F("NOTC"));
      u8g.print(F(" CAL:"));
      u8g.print((t.tc > CAL_START_C && fd >= FAN_MIN) ? F("ON") : F("OFF"));

      u8g.setCursor(0, 36);
      u8g.print(F("PWR:"));
      u8g.print((int)t.pct);
      u8g.print(F("% FAN:"));
      u8g.print((int)fd);

      u8g.setCursor(0, 48);
      u8g.print(F("OFS:"));
      u8g.print(TempOffset, 1);
    } while (u8g.nextPage());

    if (takeEvent(shortPress) || takeEvent(longPress))
      exiting = true;
    vTaskDelay(tms(50));
  }

  uiOwnsButton = false;
  buttonFlush();
}

void TempScreen()
{
  uint8_t sel = 0;
  bool repeat = true;
  while (repeat)
  {
    sel = MenuScreen(TempItems, 5, sel);
    switch (sel)
    {
    case 0:
      setRotary(TEMP_MIN, TEMP_MAX, TEMP_STEP, DefaultTemp);
      DefaultTemp = (uint16_t)InputScreen(DefaultTempItems);
      break;
    case 1:
      setRotary(20, 200, TEMP_STEP, SleepTemp);
      SleepTemp = (uint16_t)InputScreen(SleepTempItems);
      break;
    case 2:
      setRotary(-100.0f, 100.0f, 0.1f, TempOffset);
      TempOffset = InputScreen(OffsetItems, true);
      break;
    default:
      repeat = false;
    }
  }
}

void TimerScreen()
{
  uint8_t sel = 0;
  bool repeat = true;
  while (repeat)
  {
    sel = MenuScreen(TimerItems, 4, sel);
    switch (sel)
    {
    case 0:
      setRotary(0, 30, 1, time2sleep);
      time2sleep = (uint8_t)InputScreen(SleepTimerItems);
      break;
    case 1:
      setRotary(0, 60, 5, time2off);
      time2off = (uint8_t)InputScreen(OffTimerItems);
      break;
    default:
      repeat = false;
    }
  }
}

// menuEnter() was done by the Logic task on the long press; released here.
void SetupScreen()
{
  uint16_t savedTemp = SetTemp;
  uint8_t sel = 0;
  bool repeat = true;

  while (repeat)
  {
    sel = MenuScreen(SetupItems, 6, sel);
    switch (sel)
    {
    case 0:
      TempScreen();
      break;
    case 1:
      TimerScreen();
      break;
    case 2:
      beepEnable = (bool)MenuScreen(BuzzerItems, 3, (uint8_t)beepEnable);
      break;
    case 3:
      InfoScreen();
      break;
    default:
      repeat = false;
    }
  }

  saveSettings(); // triac is off here (menuDepth > 0)
  userActivity = true;
  SetTemp = savedTemp;
  setRotary(TEMP_MIN, TEMP_MAX, TEMP_STEP, SetTemp);
  menuExit();
  buttonFlush(); // the "Return" press must not wake the gun
}

// ============================================================================
//  LOAD / SAVE
// ============================================================================
void loadSettings()
{
  EEPROM.get(0, settings);
  if (settings.signature != EEPROM_IDENT)
  {
    memset(&settings, 0, sizeof(settings));
    settings.signature = EEPROM_IDENT;
    settings.DefaultTemp = TEMP_DEFAULT;
    settings.SleepTemp = TEMP_SLEEP;
    settings.time2sleep = TIME2SLEEP;
    settings.time2off = TIME2OFF;
    settings.beepEnable = BEEP_ENABLE;
    settings.tempOffset = 0;
    EEPROM.put(0, settings);
    EEPROM.commit();
  }
  DefaultTemp = settings.DefaultTemp;
  SleepTemp = settings.SleepTemp;
  time2sleep = settings.time2sleep;
  time2off = settings.time2off;
  beepEnable = settings.beepEnable;
  TempOffset = settings.tempOffset;

  if (DefaultTemp < TEMP_MIN || DefaultTemp > TEMP_MAX)
    DefaultTemp = TEMP_DEFAULT;
  if (isnan(TempOffset) || TempOffset < -100.0f || TempOffset > 100.0f)
    TempOffset = 0;
}

void saveSettings()
{
  settings.signature = EEPROM_IDENT;
  settings.DefaultTemp = DefaultTemp;
  settings.SleepTemp = SleepTemp;
  settings.time2sleep = time2sleep;
  settings.time2off = time2off;
  settings.beepEnable = beepEnable;
  settings.tempOffset = TempOffset;
  EEPROM.put(0, settings);
  EEPROM.commit(); // stalls the whole MCU briefly: triac must be OFF here
}

// ============================================================================
//  UI TASK
// ============================================================================
void UITask(void *)
{
  if (wdtResetFlag)
  {
    menuEnter();
    MessageScreen(WdtMessage, 3);
    menuExit();
  }

  TickType_t lastWake = xTaskGetTickCount();

  for (;;)
  {
    if (setupRequested)
    {
      setupRequested = false;
      SetupScreen();
    }

    ROTARYCheck();
    UIFaultCheck();
    MainScreen();

    vTaskDelayUntil(&lastWake, tms(DRAW_INTERVAL));
  }
}

// ============================================================================
//  SETUP / LOOP
// ============================================================================
void setup()
{
  // Outputs safe before anything else
  pinMode(TRIAC_PIN, OUTPUT);
  pinMode(PROTECT_PIN, OUTPUT);
  digitalWrite(TRIAC_PIN, LOW);
  digitalWrite(PROTECT_PIN, LOW);

#if WATCHDOG_ENABLE
  wdtResetFlag = IWatchdog.isReset(true);
#endif

  pinMode(ZC_PIN, INPUT);
  pinMode(FAN_PWM_PIN, OUTPUT);
  pinMode(FAN_POT_PIN, INPUT_ANALOG);
  pinMode(START_PIN, INPUT_PULLUP);
  pinMode(REED_PIN, INPUT_PULLUP);
  pinMode(ENC_DT_PIN, INPUT_PULLUP);
  pinMode(ENC_CLK_PIN, INPUT_PULLUP);
  pinMode(ENC_SW_PIN, INPUT_PULLUP);
  pinMode(LED_R_PIN, OUTPUT);
  pinMode(LED_G_PIN, OUTPUT);
  pinMode(LED_B_PIN, OUTPUT);
  pinMode(BUZZ_PIN, OUTPUT);
  digitalWrite(BUZZ_PIN, LOW);
  digitalWrite(LED_R_PIN, HIGH);
  digitalWrite(LED_G_PIN, HIGH);
  digitalWrite(LED_B_PIN, HIGH);

  analogWriteFrequency(25000);
  analogWrite(FAN_PWM_PIN, FAN_INV ? 255 : 0);
  analogReadResolution(12);

  u8g.setBusClock(400000);
  u8g.begin();
  u8g.enableUTF8Print();

  safetyOK = (digitalRead(PROTECT_PIN) == LOW && digitalRead(TRIAC_PIN) == LOW);
  if (!safetyOK)
  {
    for (;;)
    {
      MessageScreen(InternalError, 2);
    }
  }

  loadSettings();

  // Triac timer: 1 MHz tick, two compare channels (gate on / gate off)
  triacTimer = new HardwareTimer(TRIAC_TIMER);
  triacTimer->setPrescaleFactor(triacTimer->getTimerClkFreq() / 1000000UL);
  triacTimer->setOverflow(0xFFFF, TICK_FORMAT);
  triacTimer->setMode(1, TIMER_OUTPUT_COMPARE);
  triacTimer->setMode(2, TIMER_OUTPUT_COMPARE);
  triacTimer->setCaptureCompare(1, 0xFFFF, TICK_COMPARE_FORMAT);
  triacTimer->setCaptureCompare(2, 0xFFFF, TICK_COMPARE_FORMAT);
  triacTimer->attachInterrupt(1, triacFireCb);
  triacTimer->attachInterrupt(2, triacEndCb);
  triacTimer->setInterruptPriority(1, 0);
  triacTimer->resume();

  attachInterrupt(digitalPinToInterrupt(ZC_PIN), zeroCrossISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(ENC_DT_PIN), rotaryISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_CLK_PIN), rotaryISR, CHANGE);
  // The ZC ISR never calls FreeRTOS, so it may sit above the syscall
  // priority and keep its timing even inside critical sections.
  HAL_NVIC_SetPriority(EXTI0_IRQn, 1, 0); // PA0

  ctrl.SetSampleTime(FRAME_MS - 20); // Compute() runs once per frame
  ctrl.SetOutputLimits(0, 100);
  ctrl.SetMode(MANUAL);
  pidActive = false;

  SetTemp = DefaultTemp;
  setRotary(TEMP_MIN, TEMP_MAX, TEMP_STEP, DefaultTemp);

  // Prime the temperature so cooldown is correct right after boot
  for (uint8_t i = 0; i < 3 && !tcValid; i++)
  {
    delay(250);
    SENSORCheck();
  }
  publishTelemetry();

  mode = MODE_OFF;
  sleepmillis = millis();
  controlBeat = millis();
  logicBeat = millis();

  buzzerQueue = xQueueCreate(4, sizeof(BuzzCmd));
  if (!buzzerQueue)
    fatalHalt();

  if (xTaskCreate(ControlTask, "ctl", STACK_CONTROL, NULL, PRIO_CONTROL, &controlTaskHandle) != pdPASS)
    fatalHalt();
  if (xTaskCreate(LogicTask, "log", STACK_LOGIC, NULL, PRIO_LOGIC, NULL) != pdPASS)
    fatalHalt();
  if (xTaskCreate(BuzzerTask, "buz", STACK_BUZZER, NULL, PRIO_BUZZER, NULL) != pdPASS)
    fatalHalt();
  if (xTaskCreate(UITask, "ui", STACK_UI, NULL, PRIO_UI, NULL) != pdPASS)
    fatalHalt();

  BUZZ(300, 2);

#if WATCHDOG_ENABLE
  IWatchdog.begin(WATCHDOG_US);
#endif

  vTaskStartScheduler(); // does not return
  fatalHalt();
}

void loop()
{
  // never reached: everything runs in tasks
}