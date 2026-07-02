#include <Wire.h>
#include <DHT.h>
#include <RTClib.h>

// ================= PIN DEFINITIONS =================
#define LIMIT_EAST  5        // Limit switch: panel facing East (NEMA34 homing)
#define LIMIT_UP    6        // Limit switch: wiper up (NEMA17)
#define LIMIT_DOWN  7        // Limit switch: wiper down (NEMA17)
#define BUZZER_PIN  8
#define NEMA34_PUL  10       // Azimuth stepper - pulse
#define NEMA34_DIR  11       // Azimuth stepper - direction
#define ACT_RPWM    13       // Actuator - elevation up
#define ACT_LPWM    14       // Actuator - elevation down
#define ACT_REN     15
#define ACT_LEN     16
#define NEMA17_STEP 17       // Wiper stepper - step
#define NEMA17_DIR  24       // Wiper stepper - direction
#define NEMA17_ENA  25       // Wiper stepper - enable
#define PUMP_PIN    26
#define COOLING_PIN 23
#define LDR_UR A0
#define LDR_UL A1
#define LDR_DR A2
#define LDR_DL A3
#define VOLTAGE_PIN A4
#define CURRENT_PIN A5

// ================= DHT22 =================
#define DHTPIN 22
#define DHTTYPE DHT22
DHT dht(DHTPIN, DHTTYPE);

// ================= RTC DS3231 =================
RTC_DS3231 rtc;

// ================= LOCATION - Mansoura University =================
const float LATITUDE     = 31.0409;   // degrees North
const float LONGITUDE    = 31.3785;   // degrees East
const float TZ_OFFSET    = 2.0;       // UTC+2 (Egypt)
const float REF_MERIDIAN = 30.0;      // TZ_OFFSET * 15

// ================= MATH CONSTANTS =================
const float DEG2RAD = PI / 180.0;
const float RAD2DEG = 180.0 / PI;

// ================= MOTOR CALIBRATION (معايرة فعلية) =================
float stepsPerDegree = 121.3235;
float actUpMsPerDegree   = 53.33;
float actDownMsPerDegree = 25.56;

// ================= SENSOR CALIBRATION =================
float VOLTAGE_FACTOR = 25.0;
float CURRENT_ZERO_VOLTAGE = 2.5;
float CURRENT_SENSITIVITY = 0.185;

// ================= SYSTEM MODE FLAGS =================
bool safeMode   = false;
bool manualMode = false;
bool nightMode  = false;
bool rtcMode    = false;

// ================= MANUAL CONTROL FLAGS =================
bool mRight = false, mLeft = false, mUp = false, mDown = false;

// ================= TIMING & STATE =================
bool commandPending = false;
unsigned long commandTime = 0;
unsigned long buzzerStartTime = 0, raiseStartTime = 0;
bool buzzerActive = false, raisingActive = false;
unsigned long lastTelemetry = 0;
bool powerSensorsEnabled = true;

// ================= RTC TRACKING STATE =================
float currentAzimuth   = 90.0;   // بعد Homing يصبح الشرق (90°)
float currentElevation = 90.0;   // بعد Homing يكون اللوح لأعلى نقطة (90°)
float targetAzimuth    = 0.0;
float targetElevation  = 0.0;
unsigned long lastRTCTrack = 0;
const unsigned long RTC_INTERVAL = 10000;  // 10 ثوان بين كل تحديث
bool rtcHomingDone = false;
const float DEADBAND = 2.0;      // درجتين كمنطقة لا حساسية

// ================= NON-BLOCKING ACTUATOR CONTROL =================
bool actMoving = false;         // هل هناك حركة جارية حالياً؟
bool actDirUp = false;          // true = رفع, false = خفض
unsigned long actStartTime = 0;
unsigned long actDuration = 0;

// ================= SERIAL BUFFERS =================
String espBuffer = "", pcBuffer = "";

// ================= TEMPERATURE READING THROTTLE =================
unsigned long lastDHTRead = 0;
float lastTemperature = 0.0;
bool tempValid = false;
bool pumpActive = false;
unsigned long pumpStartTime = 0;
const unsigned long PUMP_DURATION = 5000;


int night_mode_flag = 0;
// ================= PROTOTYPES =================

void moveNEMA34(bool dir, int steps);
void performLDRTracking();
void performRTCTracking();
void homeToEast();   // تم التعديل: homing إلى الشرق
int  dayOfYear(int year, int month, int day);
void calcSolarPosition(int year, int month, int day,
                       int hour, int minute, int second,
                       float &azimuth, float &elevation);
void sendTelemetry();
void processCommand(String cmd);
void receiveFromESP();
void checkSerialMonitor();
void runCleaningCycle();
void executeManualControl();
void moveActuatorUp();
void moveActuatorDown();
void stopActuator();
void stopAllMovement();
void updateActuatorMovement();
void cancelActuatorMovement();

// =================================================================
//                           SETUP
// =================================================================
void setup() 
{
  Serial.begin(115200);
  Serial1.begin(115200);
  Wire.begin();

  // --- Pin Modes ---
  pinMode(LIMIT_EAST, INPUT_PULLUP);
  pinMode(LIMIT_UP, INPUT_PULLUP);
  pinMode(LIMIT_DOWN, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(NEMA34_PUL, OUTPUT);
  pinMode(NEMA34_DIR, OUTPUT);
  pinMode(ACT_RPWM, OUTPUT);
  pinMode(ACT_LPWM, OUTPUT);
  pinMode(ACT_REN, OUTPUT);
  pinMode(ACT_LEN, OUTPUT);
  pinMode(NEMA17_STEP, OUTPUT);
  pinMode(NEMA17_DIR, OUTPUT);
  pinMode(NEMA17_ENA, OUTPUT);
  digitalWrite(NEMA17_ENA, LOW);
  pinMode(PUMP_PIN, OUTPUT);
  pinMode(COOLING_PIN, OUTPUT);

  // --- DHT22 ---
  dht.begin();

  // --- RTC DS3231 ---
  if (!rtc.begin()) 
  {
    Serial.println(F("[ERROR] DS3231 RTC not found! Check I2C wiring."));
  }
  else 
  {
    DateTime now = rtc.now();
    Serial.println(F("[RTC] DS3231 initialized OK."));
    Serial.print(F("[RTC] Time: "));
    char buf[20];
    sprintf(buf, "%04d/%02d/%02d %02d:%02d:%02d",
            now.year(), now.month(), now.day(),
            now.hour(), now.minute(), now.second());
    Serial.println(buf);
  }

  // --- Startup Banner ---
  Serial.println(F("============================================"));
  Serial.println(F("   Solar Tracker System - Mega Ready"));
  Serial.println(F("============================================"));
  Serial.println(F("Location : Mansoura Univ. (31.04N, 31.38E)"));
  Serial.println(F("Timezone : UTC+2"));
  Serial.print(F("Steps/deg: ")); Serial.println(stepsPerDegree, 4);
  Serial.print(F("Act Up ms/deg: ")); Serial.println(actUpMsPerDegree, 2);
  Serial.print(F("Act Down ms/deg: ")); Serial.println(actDownMsPerDegree, 2);
  Serial.println(F("--------------------------------------------"));
  Serial.println(F("MODE Commands:"));
  Serial.println(F("  MODE:LDR    - LDR sensor tracking"));
  Serial.println(F("  MODE:RTC    - RTC solar calculation tracking (starts homing)"));
  Serial.println(F("  MODE:MANUAL - Manual joystick control"));
  Serial.println(F("  MODE:SAFE   - Emergency safe mode"));
  Serial.println(F("  MODE:NIGHT  - Night / standby mode"));
  Serial.println(F("Calibration Commands:"));
  Serial.println(F("  CAL:AZ:xxx  - Set current azimuth (deg)"));
  Serial.println(F("  CAL:EL:xxx  - Set current elevation (deg)"));
  Serial.println(F("  CAL:SPD:xxx - Set steps/degree"));
  Serial.println(F("  CAL:ACT:xxx - Set actuator ms/degree (both up/down)"));
  Serial.println(F("  RTC:SET:YYYY:MM:DD:HH:MM:SS - Set RTC Date & Time"));
  Serial.println(F("============================================"));
  // بنبدا بالمانيوال
  manualMode = true;
  Serial.println(F("[INIT] Manual mode selected."));
}

// =================================================================
//                         MAIN LOOP
// =================================================================
void loop() 
{
  receiveFromESP();
  checkSerialMonitor();

  // تحديث حركة المُشغّل غير الحاجبة (خاصة بوضع RTC)
  updateActuatorMovement();

  // --- قراءة درجة الحرارة كل 2 ثانية فقط ---
  if (millis() - lastDHTRead >= 2000) 
  {
    lastDHTRead = millis();
    float t = dht.readTemperature();
    if (!isnan(t)) 
    {
      lastTemperature = t;
      tempValid = true;
    } 
    else 
    {
      tempValid = false;
    }
  }

  // --- Overheat protection ---
 // تشغيل الـ pump لو الحرارة عالية
  if (tempValid && lastTemperature > 50 && !pumpActive) 
  {
      digitalWrite(PUMP_PIN, HIGH);
      pumpActive = true;
      pumpStartTime = millis();
  }

  // إيقاف الـ pump بعد 5 ثواني
  if (pumpActive && millis() - pumpStartTime >= PUMP_DURATION) 
  {
      digitalWrite(PUMP_PIN, LOW);
      pumpActive = false;
  }

  // --- Telemetry scheduling ---
  if (commandPending && millis() - commandTime > 200) 
  {
    commandPending = false;
    sendTelemetry();
    lastTelemetry = millis();
  } 
  else if (!commandPending && millis() - lastTelemetry > 2000) 
  {
    sendTelemetry();
    lastTelemetry = millis();
  }

  // --- Mode execution ---
  if (safeMode) 
  {
    night_mode_flag=0;
    if (raisingActive && millis() - raiseStartTime >= 5000) 
    {
      stopActuator();
      raisingActive = false;
    }
    if (buzzerActive && millis() - buzzerStartTime >= 5000) 
    {
      digitalWrite(BUZZER_PIN, LOW);
      buzzerActive = false;
    }
  }
  else if (manualMode) 
  {
    night_mode_flag=0;
    executeManualControl();
  }
  else if (nightMode) 
  {
    if (night_mode_flag==0)
    {
      homeToEast();
      if (raisingActive && millis() - raiseStartTime >= 5000) 
      {
        stopActuator();
        raisingActive = false;
      }
      stopAllMovement();
      night_mode_flag=1;
    }
  }
  else if (rtcMode) 
  {
    night_mode_flag=0;
    if (millis() - lastRTCTrack >= RTC_INTERVAL) 
    {
      performRTCTracking();
      lastRTCTrack = millis();
    }
  }
  else 
  {
    night_mode_flag=0;
    // Default: LDR tracking
    performLDRTracking();
  }
}

// =================================================================
//         تحديث حركة المُشغّل بطريقة غير حاجبة (لـ RTC أساساً)
// =================================================================
void updateActuatorMovement() 
{
  if (actMoving) {
    if (millis() - actStartTime >= actDuration) 
    {
      // انتهى الوقت المطلوب
      stopActuator();
      actMoving = false;

      // تحديث الارتفاع الحالي إلى الهدف
      if (actDirUp) 
      {
        // كان رفعاً، نزيد الارتفاع الحالي
        currentElevation += (float)actDuration / actUpMsPerDegree;
        if (currentElevation > 90.0) currentElevation = 90.0;
      } 
      else 
      {
        // كان خفضاً، ننقص الارتفاع الحالي
        currentElevation -= (float)actDuration / actDownMsPerDegree;
        if (currentElevation < 0.0) currentElevation = 0.0;
      }

      Serial.print(F("[ACT] Movement finished. New elevation: "));
      Serial.println(currentElevation, 1);
    }
  }
}

// =================================================================
//                     DAY OF YEAR CALCULATION
// =================================================================
int dayOfYear(int year, int month, int day) 
{
  int daysInMonth[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  if ((year % 4 == 0 && year % 100 != 0) || (year % 400 == 0)) 
  {
    daysInMonth[1] = 29;
  }
  int doy = 0;
  for (int i = 0; i < month - 1; i++) 
  {
    doy += daysInMonth[i];
  }
  doy += day;
  return doy;
}

// =================================================================
//               SOLAR POSITION CALCULATION (SPA)
// =================================================================
void calcSolarPosition(int year, int month, int day,
                       int hour, int minute, int second,
                       float &azimuth, float &elevation)
{

  int N = dayOfYear(year, month, day);
  float B = (360.0 / 365.0) * (float)(N - 81);
  float B_rad = B * DEG2RAD;
  float declination = 23.45 * sin(B_rad);
  float decl_rad = declination * DEG2RAD;
  float EoT = 9.87 * sin(2.0 * B_rad) - 7.53 * cos(B_rad) - 1.5 * sin(B_rad);
  float clockTime = (float)hour + (float)minute / 60.0 + (float)second / 3600.0;
  float timeCorrection = (EoT / 60.0) + ((REF_MERIDIAN - LONGITUDE) / 15.0);
  float solarTime = clockTime + timeCorrection;
  float hourAngle = 15.0 * (solarTime - 12.0);
  float ha_rad = hourAngle * DEG2RAD;
  float lat_rad = LATITUDE * DEG2RAD;

  float sinElev = sin(lat_rad) * sin(decl_rad)
                + cos(lat_rad) * cos(decl_rad) * cos(ha_rad);
  if (sinElev >  1.0) sinElev =  1.0;
  if (sinElev < -1.0) sinElev = -1.0;
  elevation = asin(sinElev) * RAD2DEG;

  float cosElev = cos(elevation * DEG2RAD);
  float cosLat  = cos(lat_rad);
  if (cosElev * cosLat > 0.001) 
  {
    float cosAzSouth = (sin(lat_rad) * sin(elevation * DEG2RAD) - sin(decl_rad))
                     / (cosLat * cosElev);
    if (cosAzSouth >  1.0) cosAzSouth =  1.0;
    if (cosAzSouth < -1.0) cosAzSouth = -1.0;
    float azFromSouth = acos(cosAzSouth) * RAD2DEG;
    if (hourAngle > 0) 
    {
      azimuth = 180.0 + azFromSouth;
    } 
    else 
    {
      azimuth = 180.0 - azFromSouth;
    }
  } 
  else 
  {
    azimuth = 180.0;
  }

  // Debug print every minute
  static unsigned long lastDebug = 0;
  if (millis() - lastDebug > 60000) 
  {
    lastDebug = millis();
    Serial.print(F("Solar: EL=")); Serial.print(elevation,1);
    Serial.print(F("°, AZ=")); Serial.print(azimuth,1);
    Serial.println(F("°"));
  }
}

// =================================================================
//                      HOMING SEQUENCE (East then full up)
// =================================================================
void homeToEast() 
{
  Serial.println(F(""));
  Serial.println(F("┌─────────────────────────────────┐"));
  Serial.println(F("│     HOMING SEQUENCE STARTED     │"));
  Serial.println(F("│     Homing to EAST (90°)        │"));
  Serial.println(F("└─────────────────────────────────┘"));

  // ---- Step 1: Rotate to East limit switch (CCW) ----
  Serial.println(F("[HOME] Step 1: Rotating towards East limit switch (CCW)..."));
  if (digitalRead(LIMIT_EAST) == LOW) 
  {
    Serial.println(F("[HOME] Already at East limit switch!"));
  } 
  else 
  {
    // التحرك عكس اتجاه عقارب الساعة (CCW) للوصول إلى الشرق
    // LOW = CCW يزيد السمت في النظام الجديد
    digitalWrite(NEMA34_DIR, HIGH);
    int stepCount = 0;
    unsigned long homeStart = millis();
    while (digitalRead(LIMIT_EAST) == HIGH) 
    {
      digitalWrite(NEMA34_PUL, HIGH);
      delayMicroseconds(800);
      digitalWrite(NEMA34_PUL, LOW);
      delayMicroseconds(800);
      stepCount++;
      if (stepCount % 1000 == 0) 
      {
        Serial.print(F("[HOME] ... ")); Serial.print(stepCount); Serial.println(F(" steps"));
      }
      if (stepCount > 60000) 
      {
        Serial.println(F("[HOME] ERROR: East limit not reached!"));
        return;
      }
    }
    Serial.print(F("[HOME] East limit reached after "));
    Serial.print(stepCount); Serial.print(F(" steps ("));
    Serial.print(millis() - homeStart); Serial.println(F(" ms)"));
  }
  currentAzimuth = 90.0;
  Serial.println(F("[HOME] ✓ Azimuth set to 90° (East)"));

  // ---- Step 2: Raise actuator fully up (towards sky, elevation = 90°) ----
  Serial.println(F("[HOME] Step 2: Raising actuator to FULL UP (sky position)..."));
  moveActuatorUp();
  unsigned long raiseDuration = 4800;  // 4.8 sec
  unsigned long raiseStart = millis();
  while (millis() - raiseStart < raiseDuration) 
  {
    delay(100);
  }
  stopActuator();
  currentElevation = 90.0;
  Serial.print(F("[HOME] ✓ Elevation set to 90° (fully up)"));

  rtcHomingDone = true;
  Serial.println(F(""));
  Serial.println(F("┌─────────────────────────────────────┐"));
  Serial.println(F("│    ✓ HOMING COMPLETE                │"));
  Serial.print(F("│    AZ = ")); Serial.print(currentAzimuth,1);
  Serial.print(F("°  EL = ")); Serial.print(currentElevation,1); Serial.println(F("°       │"));
  Serial.println(F("│    Ready for RTC tracking!          │"));
  Serial.println(F("└─────────────────────────────────────┘"));
}

// =================================================================
//                     RTC SOLAR TRACKING
// =================================================================
void performRTCTracking() 
{
  // ---- First time: run homing ----
  if (!rtcHomingDone) 
  {
    homeToEast();   // استدعاء Homing الجديد للشرق
    if (!rtcHomingDone) return;
    lastRTCTrack = millis();
    return;
  }

  // إذا كان هناك حركة جارية للمُشغّل، لا نبدأ حركة جديدة حتى تنتهي
  if (actMoving) 
  {
    Serial.println(F("[RTC] Actuator still moving, skipping this update."));
    return;
  }

  DateTime now = rtc.now();
  calcSolarPosition(now.year(), now.month(), now.day(),
                    now.hour(), now.minute(), now.second(),
                    targetAzimuth, targetElevation);

  if (targetElevation < 0) 
  {
    Serial.println(F("[RTC] Sun below horizon — no movement."));
    return;
  }

  float azDiff = targetAzimuth - currentAzimuth;
  float elDiff = targetElevation - currentElevation;

  Serial.println(F("┌──────── RTC TRACKING UPDATE ────────┐"));
  Serial.print(F("│ Target  AZ: ")); Serial.print(targetAzimuth,2);
  Serial.print(F("°  EL: ")); Serial.print(targetElevation,2); Serial.println(F("°"));
  Serial.print(F("│ Current AZ: ")); Serial.print(currentAzimuth,2);
  Serial.print(F("°  EL: ")); Serial.print(currentElevation,2); Serial.println(F("°"));
  Serial.print(F("│ Diff    AZ: ")); Serial.print(azDiff,2);
  Serial.print(F("°  EL: ")); Serial.print(elDiff,2); Serial.println(F("°"));

  // ---- Azimuth correction (NON-BLOCKING, CCW for positive diff) ----
  if (fabs(azDiff) > DEADBAND) 
  {
    int steps = (int)round(fabs(azDiff) * stepsPerDegree);
    if (steps < 1) steps = 1;

    // تعديل الاتجاه: LOW = CCW = زيادة السمت (لأننا نتحرك عكس عقارب الساعة)
    // عند زيادة السمت نتحرك CCW (LOW) ، عند النقصان CW (HIGH)
    bool dir = (azDiff > 0) ? LOW : HIGH;

    Serial.print(F("│ [AZ MOVE] Dir: "));
    Serial.print(dir == LOW ? F("CCW (increase)") : F("CW (decrease)"));
    Serial.print(F("  Steps: ")); Serial.println(steps);

    moveNEMA34(dir, steps);
    float degreesMoved = (float)steps / stepsPerDegree;

    // LOW = CCW => يزيد السمت
    if (dir == LOW) 
    {
      currentAzimuth += degreesMoved;
    } 
    else 
    {
      currentAzimuth -= degreesMoved;
    }

    // لف القيم بين 0-360
    if (currentAzimuth >= 360.0) currentAzimuth -= 360.0;
    if (currentAzimuth < 0.0) currentAzimuth += 360.0;

    Serial.print(F("│ New AZ: ")); Serial.println(currentAzimuth,2);
  } 
  else 
  {
    Serial.println(F("│ [AZ] Within deadband"));
  }

  // ---- Elevation correction (NON-BLOCKING) ----
  if (fabs(elDiff) > DEADBAND) 
  {
    unsigned long duration;
    bool dirUp = (elDiff > 0);
    if (dirUp) 
    {
      duration = (unsigned long)(elDiff * actUpMsPerDegree);
    } 
    else 
    {
      duration = (unsigned long)(fabs(elDiff) * actDownMsPerDegree);
    }
    if (duration < 50) duration = 50;

    // بدء الحركة غير الحاجبة
    actMoving = true;
    actDirUp = dirUp;
    actStartTime = millis();
    actDuration = duration;

    if (dirUp) 
    {
      moveActuatorUp();
      Serial.print(F("│ [EL MOVE] UP ↑   "));
    } 
    else 
    {
      moveActuatorDown();
      Serial.print(F("│ [EL MOVE] DOWN ↓ "));
    }
    Serial.print(duration);
    Serial.println(F(" ms (non-blocking)"));
  } 
  else 
  {
    Serial.println(F("│ [EL] Within deadband"));
  }
  Serial.println(F("└─────────────────────────────────────┘"));
}

// =================================================================
//                    NEMA34 MOTOR CONTROL
// =================================================================
void moveNEMA34(bool dir, int steps) 
{
  digitalWrite(NEMA34_DIR, dir);
  delayMicroseconds(10);
  for (int i = 0; i < steps; i++) 
  {
    digitalWrite(NEMA34_PUL, HIGH);
    delayMicroseconds(800);
    digitalWrite(NEMA34_PUL, LOW);
    delayMicroseconds(800);
  }
}

// =================================================================
//                     LDR TRACKING
// =================================================================
void performLDRTracking() 
{
  int ur = analogRead(LDR_UR), ul = analogRead(LDR_UL);
  int dr = analogRead(LDR_DR), dl = analogRead(LDR_DL);
  int lrDiff = (ur + dr) / 2 - (ul + dl) / 2;
  int udDiff = (ur + ul) / 2 - (dr + dl) / 2;
  if (abs(lrDiff) > 50) 
  {
    moveNEMA34(lrDiff > 0, 15);
  }
  if (abs(udDiff) > 50) 
  {
    if (udDiff > 0) moveActuatorUp();
    else moveActuatorDown();
  } 
  else stopActuator();
}

// =================================================================
//                       TELEMETRY
// =================================================================
void sendTelemetry() 
{
  float voltage = 0.0, current = 0.0, power = 0.0;
  if (powerSensorsEnabled) 
  {
    int rawV = analogRead(VOLTAGE_PIN);
    voltage = rawV * (VOLTAGE_FACTOR / 1023.0);
    int rawI = analogRead(CURRENT_PIN);
    float voltageAtPin = rawI * (5.0 / 1023.0);
    current = (voltageAtPin - CURRENT_ZERO_VOLTAGE) / CURRENT_SENSITIVITY;
    if (current < 0) current = 0;
    power = voltage * current;
  }
  String tempStr = tempValid ? String(lastTemperature, 1) : "ERR";

  String modeStr;
  if      (safeMode)   modeStr = "SAFE";
  else if (manualMode) modeStr = "MANUAL";
  else if (nightMode)  modeStr = "NIGHT";
  else if (rtcMode)    modeStr = "RTC";
  else                 modeStr = "LDR";

  String line = "V:" + String(voltage,2) + ",I:" + String(current,2) + ",P:" + String(power,1)
                + ",T:" + tempStr + ",M:" + modeStr;
  if (rtcMode) {
    line += ",AZ:" + String(targetAzimuth,1) + ",EL:" + String(targetElevation,1)
            + ",CAZ:" + String(currentAzimuth,1) + ",CEL:" + String(currentElevation,1);
  }
  Serial1.print(line); Serial1.write('\n');
  Serial.println("[TEL] " + line);
}

// =================================================================
//                    COMMAND HANDLER
// =================================================================
void processCommand(String cmd) 
{
  Serial.println("[CMD] >> " + cmd);

  if (cmd == "MODE:SAFE") 
  {
    safeMode = true; manualMode = false; nightMode = false; rtcMode = false;
    cancelActuatorMovement();
    stopAllMovement();
    raisingActive = true; raiseStartTime = millis(); moveActuatorUp();
    buzzerActive = true; buzzerStartTime = millis(); digitalWrite(BUZZER_PIN, HIGH);
  }
  else if (cmd == "MODE:MANUAL") 
  {
    safeMode = false; manualMode = true; nightMode = false; rtcMode = false;
    cancelActuatorMovement();
    raisingActive = false; buzzerActive = false; digitalWrite(BUZZER_PIN, LOW);
    mUp = mDown = mLeft = mRight = false; stopActuator();
  }
  else if (cmd == "MODE:NIGHT") 
  {
    raisingActive = true; raiseStartTime = millis(); moveActuatorUp();
    safeMode = false; manualMode = false; nightMode = true; rtcMode = false;
    cancelActuatorMovement();
    stopAllMovement();
  }
  else if (cmd == "MODE:LDR") 
  {
    safeMode = false; manualMode = false; nightMode = false; rtcMode = false;
    cancelActuatorMovement();
    stopAllMovement();
  }
  else if (cmd == "MODE:RTC") 
  {
    safeMode = false; manualMode = false; nightMode = false; rtcMode = true;
    rtcHomingDone = false;
    lastRTCTrack = 0;
    cancelActuatorMovement();
    stopAllMovement();
    Serial.println(F("[MODE] RTC mode activated. Homing will start."));
  }
  else if (cmd == "ACT:CLEAN") 
  {
    runCleaningCycle();
  }
  else if (cmd == "ACT:COOLING") 
  {
    digitalWrite(PUMP_PIN, HIGH); delay(5000); digitalWrite(PUMP_PIN, LOW);
  }
  else if (cmd == "WIPER:UP") 
  {
    digitalWrite(NEMA17_ENA, LOW); 
    digitalWrite(NEMA17_DIR, HIGH);
    while (digitalRead(LIMIT_UP) == HIGH) 
    {
      digitalWrite(NEMA17_STEP, HIGH); 
      delayMicroseconds(800);
      digitalWrite(NEMA17_STEP, LOW); 
      delayMicroseconds(800);
    }
    digitalWrite(NEMA17_ENA, HIGH);
  }
  else if (cmd == "WIPER:DOWN") 
  {
    digitalWrite(NEMA17_ENA, LOW);
    digitalWrite(NEMA17_DIR, LOW);
    while (digitalRead(LIMIT_DOWN) == HIGH) 
    {
      digitalWrite(NEMA17_STEP, HIGH); 
      delayMicroseconds(800);
      digitalWrite(NEMA17_STEP, LOW); 
      delayMicroseconds(800);
    }
    digitalWrite(NEMA17_ENA, HIGH);
  }
  else if (cmd == "POWER_SENSORS:ON")  
  { 
    powerSensorsEnabled = true;  
  }
  else if (cmd == "POWER_SENSORS:OFF") 
  { 
    powerSensorsEnabled = false; 
  }
  else if (cmd.startsWith("CAL:AZ:")) 
  {
    currentAzimuth = cmd.substring(7).toFloat();
  }
  else if (cmd.startsWith("CAL:EL:")) 
  {
    currentElevation = cmd.substring(7).toFloat();
  }
  else if (cmd.startsWith("CAL:SPD:")) 
  {
    float val = cmd.substring(8).toFloat();
    if (val > 0) stepsPerDegree = val;
  }
  else if (cmd.startsWith("CAL:ACT:")) 
  {
    float val = cmd.substring(8).toFloat();
    if (val > 0) 
    { 
      actUpMsPerDegree = val; actDownMsPerDegree = val; 
    }
  }
  else if (cmd.startsWith("RTC:SET:")) 
  {
    if (cmd.length() >= 25) 
    {
      int y = cmd.substring(8,12).toInt();
      int m = cmd.substring(13,15).toInt();
      int d = cmd.substring(16,18).toInt();
      int hr = cmd.substring(19,21).toInt();
      int mn = cmd.substring(22,24).toInt();
      int sc = cmd.substring(25,27).toInt();
      rtc.adjust(DateTime(y, m, d, hr, mn, sc));
    }
  }

  // Manual controls
  if (manualMode) 
  {
    if (cmd == "DIR:UP")    
    { 
      mUp = true; mDown = false; 
    }
    else if (cmd == "DIR:DOWN")  
    { 
      mDown = true; mUp = false; 
    }
    else if (cmd == "DIR:RIGHT") 
    { 
      mRight = true; mLeft = false; 
    }
    else if (cmd == "DIR:LEFT")  
    { 
      mLeft = true; mRight = false; 
    }
    else if (cmd == "DIR:STOP")  
    { 
      mUp = mDown = mLeft = mRight = false; stopActuator(); 
    }
  }

  commandPending = true;
  commandTime = millis();
}

// =================================================================
//                  SERIAL COMMUNICATION
// =================================================================
void receiveFromESP() 
{
  while (Serial1.available()) 
  {
    char c = Serial1.read();
    if (c == '\n') 
    { 
      if (espBuffer.length()) processCommand(espBuffer); espBuffer = ""; 
    }
    else if (c != '\r') espBuffer += c;
  }
}
void checkSerialMonitor() 
{
  while (Serial.available()) 
  {
    char c = Serial.read();
    if (c == '\n' || c == '\r') 
    { 
      if (pcBuffer.length()) processCommand(pcBuffer); pcBuffer = ""; 
    }
    else pcBuffer += c;
  }
}

// =================================================================
//                    CLEANING CYCLE
// =================================================================
void runCleaningCycle() 
{
  digitalWrite(PUMP_PIN, HIGH); delay(1000); digitalWrite(PUMP_PIN, LOW);
  digitalWrite(NEMA17_ENA, LOW); digitalWrite(NEMA17_DIR, LOW);
  while (digitalRead(LIMIT_DOWN) == HIGH) 
  {
    digitalWrite(NEMA17_STEP, HIGH); delayMicroseconds(800);
    digitalWrite(NEMA17_STEP, LOW); delayMicroseconds(800);
  }
  digitalWrite(NEMA17_DIR, HIGH);
  while (digitalRead(LIMIT_UP) == HIGH) 
  {
    digitalWrite(NEMA17_STEP, HIGH); delayMicroseconds(800);
    digitalWrite(NEMA17_STEP, LOW); delayMicroseconds(800);
  }
  digitalWrite(NEMA17_ENA, HIGH);
}

// =================================================================
//             MANUAL CONTROL & ACTUATOR FUNCTIONS
// =================================================================
void executeManualControl() 
{
  if (mRight) moveNEMA34(HIGH, 60);
  if (mLeft)  moveNEMA34(LOW, 60);
  if (mUp)    moveActuatorUp();
  if (mDown)  moveActuatorDown();
  if (!mUp && !mDown) stopActuator();
}

void moveActuatorUp() 
{
  digitalWrite(ACT_REN, HIGH); digitalWrite(ACT_LEN, HIGH);
  analogWrite(ACT_RPWM, 150);  analogWrite(ACT_LPWM, 0);
}
void moveActuatorDown() 
{
  digitalWrite(ACT_REN, HIGH); digitalWrite(ACT_LEN, HIGH);
  analogWrite(ACT_RPWM, 0);    analogWrite(ACT_LPWM, 150);
}
void stopActuator() 
{
  digitalWrite(ACT_REN, LOW); digitalWrite(ACT_LEN, LOW);
  analogWrite(ACT_RPWM, 0);   analogWrite(ACT_LPWM, 0);
}
void stopAllMovement() 
{
  stopActuator();
  mUp = mDown = mLeft = mRight = false;
}

void cancelActuatorMovement() 
{
  if (actMoving) 
  {
    stopActuator();
    actMoving = false;
    Serial.println(F("[ACT] Movement cancelled."));
  }
}
