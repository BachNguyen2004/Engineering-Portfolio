// ===============================================================
// ESI SMART WALKER: MPU6050 + VL53L5CX + LCD + BUZZER
// Arduino Nano ESP32, 115200 baud, prototype testing ONLY.
// Ground plane estimated from near ToF zones, extrapolated to far zones.
// MPU pitch helps report world-referenced ground incline.
//
// Source notes:
// - ToF classifier is retained from supplied 'EDGE DETECTION v2'.
// - Detailed ToF serial reporting limited to once per second (or 'v').
// - MPU complementary filter reconstructed from earlier working settings;
//   original Walker_ESP32_MPU_Filter source was not attached.
// - Hall speed sensing on D6; A0 battery monitor is not implemented.
// - Portfolio revision 2026-12-10: interval speed estimate, smoothing and stop timeout.
//   Reconstructed improvement; NOT the original tested team revision.
// - Physical master power switch controls supply; no software enable switch.
// - This is NOT a validated mobility safety device; no brake control.
// ===============================================================
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <SparkFun_VL53L5CX_Library.h>
#include <LiquidCrystal.h>
#include <math.h>
#include <string.h>

// Existing LCD wiring: RS=D12 E=D11 D4=D5 D5=D4 D6=D3 D7=D2
LiquidCrystal lcd(D12, D11, D5, D4, D3, D2);
Adafruit_MPU6050 mpu;

constexpr int BUZZER_PIN = D8; // D8 -> 1k base resistor -> NPN buzzer driver
// Hall sensor: D2 is occupied by LCD data; connect Hall OUT to D6 instead.
constexpr int HALL_PIN = D6;
// Master power switch is wired in the power supply path; no digital enable input.
constexpr float WHEEL_RADIUS_M = 0.095f;
constexpr uint8_t MAGNETS_PER_REV = 4;
// Update speed independently of IMU/ToF state. Log at a slower rate.
constexpr uint32_t SPEED_PERIOD_MS = 50UL;
constexpr uint32_t HALL_LOG_PERIOD_MS = 1000UL;
constexpr float SPEED_WARNING_MPS = 1.0f; // Prototype test setting only.
constexpr float SPEED_CLEAR_MPS = SPEED_WARNING_MPS * 0.85f;
constexpr float HALL_DISTANCE_PER_PULSE_M = (2.0f * PI * WHEEL_RADIUS_M) / MAGNETS_PER_REV;
constexpr uint32_t HALL_MIN_PULSE_US = 15000UL;
constexpr uint32_t HALL_MAX_INTERVAL_US = 2500000UL;
constexpr uint32_t HALL_MIN_STOP_US = 350000UL;
constexpr float SPEED_FILTER_ALPHA = 0.5f;
bool speedWarningActive = false;

// ESP32 critical sections protect shared ISR data on both cores.
portMUX_TYPE hallMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t hallPulseCount = 0;
volatile uint32_t hallRejectedCount = 0;
volatile uint32_t lastHallPulseUs = 0;
volatile uint32_t hallPeriodUs = 0;
volatile bool hallHasPulse = false;
uint32_t lastSpeedMs = 0;
uint32_t lastHallLogMs = 0;
uint32_t lastProcessedPulse = 0;
float wheelSpeedMps = 0.0f;
bool speedFilterReady = false;

void IRAM_ATTR magnetDetected() {
  const uint32_t nowUs = micros();
  portENTER_CRITICAL_ISR(&hallMux);
  const uint32_t interval = nowUs - lastHallPulseUs;
  if (!hallHasPulse || interval >= HALL_MIN_PULSE_US) {
    hallPeriodUs = (hallHasPulse && interval <= HALL_MAX_INTERVAL_US)
                       ? interval : 0;
    lastHallPulseUs = nowUs;
    hallHasPulse = true;
    ++hallPulseCount;
  } else {
    ++hallRejectedCount;
  }
  portEXIT_CRITICAL_ISR(&hallMux);
}

void serviceWheelSpeed() {
  const uint32_t now = millis();
  if (now - lastSpeedMs < SPEED_PERIOD_MS) return;
  lastSpeedMs = now;

  portENTER_CRITICAL(&hallMux);
  const uint32_t pulses = hallPulseCount;
  const uint32_t rejected = hallRejectedCount;
  const uint32_t period = hallPeriodUs;
  const uint32_t age = micros() - lastHallPulseUs;
  const bool hasPulse = hallHasPulse;
  // Adaptive stop timeout: allow slow pulses, but clear promptly at high speed.
  uint32_t timeout = period ? period * 3UL : HALL_MAX_INTERVAL_US;
  if (timeout < HALL_MIN_STOP_US) timeout = HALL_MIN_STOP_US;
  if (timeout > HALL_MAX_INTERVAL_US) timeout = HALL_MAX_INTERVAL_US;
  const bool stale = !hasPulse || age >= timeout;
  if (stale) {
    hallHasPulse = false;
    hallPeriodUs = 0;
  }
  portEXIT_CRITICAL(&hallMux);

  if (stale) {
    wheelSpeedMps = 0.0f;
    speedFilterReady = false;
    lastProcessedPulse = pulses;
  } else if (pulses != lastProcessedPulse) {
    lastProcessedPulse = pulses;
    if (period != 0) {
      const float rawSpeed = HALL_DISTANCE_PER_PULSE_M * 1000000.0f / period;
      wheelSpeedMps = speedFilterReady
          ? SPEED_FILTER_ALPHA * rawSpeed + (1.0f - SPEED_FILTER_ALPHA) * wheelSpeedMps
          : rawSpeed;
      speedFilterReady = true;
    } else {
      // The first pulse after startup or a long gap is not a speed measurement.
      wheelSpeedMps = 0.0f;
      speedFilterReady = false;
    }
  }

  // Independent of slope and ToF state. Existing warning priority is unchanged.
  if (!speedWarningActive && wheelSpeedMps >= SPEED_WARNING_MPS) {
    speedWarningActive = true;
    Serial.println("WARNING: EXCESSIVE WHEEL SPEED");
  } else if (speedWarningActive && wheelSpeedMps <= SPEED_CLEAR_MPS) {
    speedWarningActive = false;
    Serial.println("Wheel speed back below warning threshold.");
  }

  if (now - lastHallLogMs >= HALL_LOG_PERIOD_MS) {
    lastHallLogMs = now;
    Serial.print("HALL | total pulses="); Serial.print(pulses);
    Serial.print(" | noise rejected="); Serial.print(rejected);
    Serial.print(" | input="); Serial.print(digitalRead(HALL_PIN));
    Serial.print(" | period us="); Serial.print(period);
    Serial.print(" | speed="); Serial.print(wheelSpeedMps, 3);
    Serial.println(" m/s");
  }
}

constexpr uint8_t MPU_ADDR = 0x68;
constexpr float COMPLEMENTARY_ALPHA = 0.98f;
constexpr float SLOPE_WARNING_DEG = 15.0f; // temporary test threshold
constexpr uint32_t MPU_PERIOD_MS = 20;
constexpr uint32_t DISPLAY_PERIOD_MS = 150;
constexpr uint32_t MPU_HEALTH_PERIOD_MS = 250;
constexpr uint32_t TOF_STALE_MS = 2500;

bool mpuReady = false;
bool mpuResponding = false;
bool tofReady = false;
float pitchDeg = 0.0f;
float gyroBiasYRadPerSec = 0.0f;
float referencePitchDeg = 0.0f;
float relativePitchDeg = 0.0f;
uint32_t lastMpuUs = 0;
uint32_t lastMpuCheckMs = 0;
uint32_t lastMpuSampleMs = 0;
uint32_t lastDisplayMs = 0;
uint32_t lastStatusMs = 0;
int lastAlarmFrequency = -1;

bool i2cResponding(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

float accelerometerPitch(float ax, float ay, float az) {
  return atan2f(-ax, sqrtf(ay * ay + az * az)) * 180.0f / PI;
}

void lcdLine(uint8_t row, const char *message) {
  lcd.setCursor(0, row);
  size_t length = strlen(message);
  for (int i = 0; i < 16; ++i) {
    lcd.print((i < (int)length) ? message[i] : ' ');
  }
}

void setBuzzerFrequency(int frequencyHz) {
  if (frequencyHz == lastAlarmFrequency) return;
  if (frequencyHz == 0) noTone(BUZZER_PIN);
  else tone(BUZZER_PIN, frequencyHz);
  lastAlarmFrequency = frequencyHz;
}

void initMPU() {
  lcdLine(0, "MPU INITIALIZING");
  lcdLine(1, "KEEP IT STILL");
  if (!mpu.begin(MPU_ADDR, &Wire)) {
    Serial.println("ERROR: MPU6050 not found at 0x68; continuing ToF.");
    mpuReady = false;
    mpuResponding = false;
    return;
  }
  mpuReady = true;
  mpuResponding = true;
  mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  gyroBiasYRadPerSec = 0;
  sensors_event_t a, g, temp;
  for (int i = 0; i < 200; ++i) {
    mpu.getEvent(&a, &g, &temp);
    gyroBiasYRadPerSec += g.gyro.y;
    delay(5);
  }
  gyroBiasYRadPerSec /= 200.0f;
  mpu.getEvent(&a, &g, &temp);
  pitchDeg = accelerometerPitch(a.acceleration.x, a.acceleration.y,
                                a.acceleration.z);
  referencePitchDeg = pitchDeg;
  relativePitchDeg = 0;
  lastMpuUs = micros();
  lastMpuSampleMs = millis();
  lastMpuCheckMs = millis();
  Serial.print("MPU ready. Relative pitch reference (deg): ");
  Serial.println(referencePitchDeg, 2);
}

void serviceMPU() {
  if (!mpuReady) return;
  uint32_t nowMs = millis();
  if (nowMs - lastMpuCheckMs >= MPU_HEALTH_PERIOD_MS) {
    lastMpuCheckMs = nowMs;
    mpuResponding = i2cResponding(MPU_ADDR);
    if (!mpuResponding) {
      Serial.println("MPU6050 COMMUNICATION FAULT");
      return;
    }
  }
  if (!mpuResponding || nowMs - lastMpuSampleMs < MPU_PERIOD_MS) return;
  lastMpuSampleMs = nowMs;
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  uint32_t nowUs = micros();
  float dt = (nowUs - lastMpuUs) / 1000000.0f;
  lastMpuUs = nowUs;
  // Re-anchor timing after stalls, without integrating an unrealistic interval.
  if (dt <= 0.0f || dt > 0.5f) {
    dt = MPU_PERIOD_MS / 1000.0f;
  }
  float accelPitch = accelerometerPitch(a.acceleration.x,
                                       a.acceleration.y, a.acceleration.z);
  float gyroRateDeg = (g.gyro.y - gyroBiasYRadPerSec) * 180.0f / PI;
  pitchDeg = COMPLEMENTARY_ALPHA * (pitchDeg + gyroRateDeg * dt)
           + (1.0f - COMPLEMENTARY_ALPHA) * accelPitch;
  relativePitchDeg = pitchDeg - referencePitchDeg;

}

// Original ToF v2 8x8 classifier and calibration, namespaced to avoid
// colliding with the MPU code. Warning thresholds and classifiers unchanged.
namespace Edge {
SparkFun_VL53L5CX tof;
VL53L5CX_ResultsData frame;

const uint8_t ROWS = 8, COLS = 8, ZONES = 64;
const uint8_t RANGING_HZ = 5;
const uint8_t INTEGRATION_MS = 20;

// ---------- Calibration ----------
const uint16_t CAL_FRAMES = 100;
// -------- Local ground plane: experimental geometry --------
// IMPORTANT: Verify the physical zone orientation (columns toward forward
// travel), mounting pitch, and optical frame before depending on results.
// This model assumes columns 0..7 scan from NEAR to FAR, and rows scan
// left/right. Change orientation mapping below if your real matrix differs.
const float SENSOR_HEIGHT_MM = 750.0f; // measured sensor height above nearby level ground
const float SENSOR_DOWNWARD_DEG = 60.0f; // centre ray down from horizontal
const float VERTICAL_FOV_DEG = 45.0f;     // approximate, verify with targets
const float HORIZONTAL_FOV_DEG = 45.0f;   // approximate, verify with targets
const bool REVERSE_DEPTH_COLUMNS = false;
const bool REVERSE_LATERAL_ROWS = false;
// Near, presumed intact surface provides the fit. Never use far anomalies
// to fit the reference plane (prevents absorbing a drop ahead).
const uint8_t FIT_LAST_NEAR_COL = 3;
const uint8_t FIT_MIN_ZONES = 9;
const uint8_t FIT_MIN_DISTINCT_COLS = 3;
const uint8_t FIT_MIN_DISTINCT_ROWS = 3;
const float FIT_INLIER_VERTICAL_MM = 75.0f;
const float FIT_MAX_RMS_MM = 45.0f;
const float FIT_MAX_SLOPE_DEG = 25.0f;
const float FIT_MAX_INTERCEPT_SHIFT_MM = 220.0f;
// Plane is reconstructed every frame; no multi-second slope recalibration.
const bool ENABLE_AUTOMATIC_SLOPE_RECAL = false;
struct GroundPlane { float a, b, c, rms, relativeSlope, worldSlope; bool valid; uint8_t inliers; };
GroundPlane ground = {0,0,0,0,0,0,false,0};
float framePitchDeltaDeg = 0.0f;
bool pitchModelOutsideRange = false; // repurposed: unavailable ground fit
uint8_t pitchCompensatedZones = 0;   // zones evaluated against plane
// Points use local coordinates: x forward, y lateral, z UP, mm.
struct Point3 { float x, y, z; bool valid; };
Point3 localPoint[ZONES];
int sensorIndex(uint8_t row, uint8_t col);
bool isValidDistance(int idx);
extern bool trustedBaseline[ZONES];
extern uint16_t baselineMM[ZONES];

void mapBeam(uint8_t row, uint8_t col, float &ux, float &uy, float &uz) {
  float depthPosition = (REVERSE_DEPTH_COLUMNS ? 7.0f-col : float(col));
  float lateralPosition = (REVERSE_LATERAL_ROWS ? 7.0f-row : float(row));
  // Increasing depth position means ray becomes more horizontal = farther.
  float elevDown = SENSOR_DOWNWARD_DEG +
                    (3.5f-depthPosition) * (VERTICAL_FOV_DEG/8.0f);
  float azimuth = (lateralPosition-3.5f) * (HORIZONTAL_FOV_DEG/8.0f);
  float e = elevDown * PI/180.0f, az = azimuth * PI/180.0f;
  ux = cosf(e)*cosf(az);
  uy = cosf(e)*sinf(az);
  uz = -sinf(e);
}

bool solve3x3(float m[3][4], float out[3]) {
  for (uint8_t k=0; k<3; ++k) {
    uint8_t best=k;
    for (uint8_t i=k+1; i<3; ++i)
      if (fabsf(m[i][k])>fabsf(m[best][k])) best=i;
    if (fabsf(m[best][k])<1e-5f) return false;
    if (best!=k) for(uint8_t j=k;j<4;++j){float t=m[k][j];m[k][j]=m[best][j];m[best][j]=t;}
    float d=m[k][k]; for(uint8_t j=k;j<4;++j) m[k][j]/=d;
    for(uint8_t i=0;i<3;++i) if(i!=k){float factor=m[i][k];
      for(uint8_t j=k;j<4;++j) m[i][j]-=factor*m[k][j];}
  }
  for(uint8_t i=0;i<3;++i) out[i]=m[i][3];
  return true;
}

bool fitNearPlane(const bool selected[ZONES], float out[3], uint8_t &count) {
  float xx=0,xy=0,x=0, yy=0,y=0, xz=0,yz=0,zsum=0;
  count=0;
  for(uint8_t r=0;r<ROWS;++r) for(uint8_t c=0;c<=FIT_LAST_NEAR_COL;++c) {
    int i=r*COLS+c;
    if(!selected[i]) continue;
    const Point3 &p=localPoint[i];
    ++count; xx+=p.x*p.x; xy+=p.x*p.y; x+=p.x;
    yy+=p.y*p.y; y+=p.y; xz+=p.x*p.z; yz+=p.y*p.z; zsum+=p.z;
  }
  if(count<FIT_MIN_ZONES) return false;
  float eq[3][4]={{xx,xy,x,xz},{xy,yy,y,yz},{x,y,float(count),zsum}};
  return solve3x3(eq,out);
}

void estimateGroundPlane() {
  ground.valid=false;
  pitchCompensatedZones=0;
  bool selected[ZONES]={false};
  int nearCount=0;
  uint8_t rowMask=0,colMask=0;
  for(uint8_t r=0;r<ROWS;++r) for(uint8_t c=0;c<COLS;++c) {
    int z=r*COLS+c;
    int idx=sensorIndex(r,c);
    localPoint[z].valid=isValidDistance(idx) && trustedBaseline[z];
    if(!localPoint[z].valid) continue;
    float ux,uy,uz; mapBeam(r,c,ux,uy,uz);
    float d=frame.distance_mm[idx];
    localPoint[z]={ux*d,uy*d,uz*d,true};
    if(c<=FIT_LAST_NEAR_COL) {
      selected[z]=true; ++nearCount;rowMask|=1u<<r;colMask|=1u<<c;
    }
  }
  uint8_t nrows=0,ncols=0;
  for(uint8_t i=0;i<8;++i) {nrows+=(rowMask>>i)&1u;ncols+=(colMask>>i)&1u;}
  if(nearCount<FIT_MIN_ZONES || nrows<FIT_MIN_DISTINCT_ROWS ||
     ncols<FIT_MIN_DISTINCT_COLS) return;
  float coeff[3];uint8_t n=0;
  if(!fitNearPlane(selected,coeff,n)) return;
  // Robust pass: reject near-zone outliers before fitting again.
  rowMask=colMask=0;
  for(uint8_t r=0;r<ROWS;++r) for(uint8_t c=0;c<=FIT_LAST_NEAR_COL;++c) {
    int z=r*COLS+c;
    if(!selected[z])continue;
    const Point3 &p=localPoint[z];
    if(fabsf(p.z-(coeff[0]*p.x+coeff[1]*p.y+coeff[2]))>FIT_INLIER_VERTICAL_MM)
      selected[z]=false;
    else {rowMask|=1u<<r;colMask|=1u<<c;}
  }
  nrows=ncols=0;
  for(uint8_t i=0;i<8;++i){nrows+=(rowMask>>i)&1u;ncols+=(colMask>>i)&1u;}
  if(nrows<FIT_MIN_DISTINCT_ROWS || ncols<FIT_MIN_DISTINCT_COLS ||
     !fitNearPlane(selected,coeff,n))return;
  float ss=0;
  for(uint8_t i=0;i<ZONES;++i) if(selected[i]) {
    const Point3 &p=localPoint[i];
    float e=p.z-(coeff[0]*p.x+coeff[1]*p.y+coeff[2]); ss+=e*e;
  }
  ground.a=coeff[0];ground.b=coeff[1];ground.c=coeff[2];
  ground.inliers=n;ground.rms=sqrtf(ss/n);
  ground.relativeSlope=atanf(coeff[0])*180.0f/PI;
  // MPU pitch is an orientation reference, not ground-angle measurement.
  ground.worldSlope=ground.relativeSlope+framePitchDeltaDeg;
  ground.valid=ground.rms<=FIT_MAX_RMS_MM &&
    fabsf(ground.relativeSlope)<=FIT_MAX_SLOPE_DEG &&
    fabsf(ground.c+SENSOR_HEIGHT_MM)<=FIT_MAX_INTERCEPT_SHIFT_MM;
  // The intercept constraint assumes the sensor remains roughly 750 mm
  // above a nearby surface. It MUST be validated on the real walker.
}

int expectedGroundMM(int z) {
  if(!ground.valid) return baselineMM[z]; // used only by legacy fallback
  int r=z/COLS,c=z%COLS;
  float ux,uy,uz;mapBeam(r,c,ux,uy,uz);
  float denom=uz-ground.a*ux-ground.b*uy;
  if(denom>=-0.05f)return 0;
  float range=ground.c/denom;
  if(!isfinite(range)||range<50.0f||range>4000.0f)return 0;
  ++pitchCompensatedZones;
  return int(lroundf(range));
}

// Automatic slope baseline update (experimental): 25 frames ~= 5 seconds at 5 Hz.
// A slope change is measured relative to the pitch of the current ToF baseline.
const uint16_t SLOPE_CAL_FRAMES = 25;
const float SLOPE_TRIGGER_DEG = 5.0f;
const float SLOPE_STABILITY_BAND_DEG = 1.5f;
const uint32_t SLOPE_STABLE_MS = 2000;
const uint32_t SLOPE_RECAL_COOLDOWN_MS = 10000;
const uint32_t SLOPE_RECAL_TIMEOUT_MS = 15000;
const float SLOPE_CAL_MAX_SPREAD_DEG = 2.0f;
const uint8_t SLOPE_MIN_TRUSTED_PERCENT = 70;
const uint8_t SLOPE_MIN_VISIBLE_PERCENT = 80;
const uint16_t MIN_PROVISIONAL_SAMPLES = 10; // diagnostic baseline ONLY
const uint16_t MIN_TRUSTED_SAMPLES = 70;     // may count as E
const uint16_t MIN_NORMALLY_VISIBLE = 80;    // may count as M when status 255

// ---------- Edge decisions (tune using experiments) ----------
const int DROP_THRESHOLD_MM = 150;          // SLANT distance, not vertical drop
const uint8_t MIN_CONNECTED_E = 3;
const uint8_t MIN_CONNECTED_M = 3;
const uint8_t MIN_MATCHED_ZONES = 2;        // spatial matches between frames
const uint8_t CONFIRM_FRAMES = 2;
// Silence an edge-alert buzzer only after 2 s of continuously reliable
// ground observations. The LCD alert stays latched until Serial 'r'.
const uint32_t SAFE_GROUND_SILENCE_MS = 2000UL;
// Early warnings can clear with sufficient OBSERVED ground, even when the
// strict far-column coverage gate is limited. Limited coverage remains a warning.
const uint8_t MIN_EARLY_CLEAR_NEAR_TRUSTED = 20;
const uint8_t MIN_EARLY_CLEAR_FORWARD_TRUSTED = 8;
const uint8_t MIN_EARLY_CLEAR_FAR_TRUSTED = 1;
const uint32_t MAX_SAFE_FRAME_GAP_MS = 500UL; // 5 Hz nominal: 200 ms
// Count M and mixed E/M evidence only in the forward-facing portion.
// Zero-based col 4 = displayed column 5.
const uint8_t FIRST_FORWARD_COL = 4;

// Coverage diagnostic, NOT a proof of safety.
const uint8_t MIN_BASELINE_FAR_PER_COL = 3;
const uint8_t MIN_LIVE_FAR_PER_COL = 2;
// A column is part of the usable detection envelope only when >=4 of its
// eight zones were trusted in the initial 100-frame calibration.
const uint8_t MIN_TRUSTED_PER_USABLE_COL = 4;
const uint32_t RANGE_SPLASH_MS = 4500UL;
uint8_t furthestUsableCol = 0; // 0-based, valid only with usableRangeValid
bool usableRangeValid = false;
float estimatedForwardReachM = 0.0f;
uint32_t rangeSplashStartMs = 0;
bool withinRangeCoverageOK = false;
// Treat major live loss within the established range separately from normal
// missing returns beyond it; this is not proof the ground is safe.
const uint8_t MIN_LIVE_WITHIN_FAR = 3;

// Slope calibration operates in the background; detection keeps its old baseline.
uint32_t slopeSum[ZONES];
uint16_t slopeCount[ZONES];
bool slopeCalibrating = false;
uint16_t slopeFrames = 0;
float slopeCalMinPitch = 0.0f;
float slopeCalMaxPitch = 0.0f;
float slopeBaselinePitch = 0.0f;
float stablePitchAnchor = 0.0f;
uint32_t stablePitchSinceMs = 0;
uint32_t slopeCalStartedMs = 0;
uint32_t lastSlopeAttemptMs = 0;
bool slopeBaselinePitchValid = false;
bool edgeCandidatePresent = false;
bool frameHasTrustedAnomaly = false;
uint32_t distanceSum[ZONES];
uint16_t validCount[ZONES];
uint16_t baselineMM[ZONES];

bool provisionalBaseline[ZONES];
bool trustedBaseline[ZONES];
bool normallyVisible[ZONES];
char zoneState[ZONES];

bool currentEMask[ZONES];
bool currentEarlyMask[ZONES];
bool previousEMask[ZONES];
bool previousEarlyMask[ZONES];
bool previousECandidate = false;
bool previousEarlyCandidate = false;

uint16_t calibrationFrames = 0;
uint32_t analysedFrames = 0;
bool calibrated = false;
uint8_t eStreak = 0;
uint8_t earlyStreak = 0;
bool latchedDistance = false;
bool latchedEarly = false;
bool edgeBuzzerMuted = false;
uint32_t safeGroundSinceMs = 0;
uint32_t previousSafeFrameMs = 0;
bool firstEarlyPrinted = false;
bool firstDistancePrinted = false;

// Read-only results consumed by the integrated walker interface.
bool distanceActive = false;
bool earlyActive = false;
bool forwardCoverageOK = false;
uint32_t lastFrameMs = 0;
uint32_t lastDetailedReportMs = 0;
bool requestDetailedReport = false;


int sensorIndex(uint8_t row, uint8_t col) {
  return row * COLS + (COLS - 1 - col);
}

bool isValidDistance(int idx) {
  return frame.target_status[idx] == 5 && frame.distance_mm[idx] > 0;
}

void resetAlerts() {
  eStreak = 0;
  earlyStreak = 0;
  previousECandidate = false;
  previousEarlyCandidate = false;
  latchedDistance = false;
  latchedEarly = false;
  edgeBuzzerMuted = false;
  safeGroundSinceMs = 0;
  previousSafeFrameMs = 0;
  firstEarlyPrinted = false;
  firstDistancePrinted = false;
  analysedFrames = 0;
  distanceActive = false;
  earlyActive = false;
  forwardCoverageOK = false;
  withinRangeCoverageOK = false;

  for (int i = 0; i < ZONES; ++i) {
    previousEMask[i] = false;
    previousEarlyMask[i] = false;
  }
}

void cancelSlopeCalibration(const char* reason) {
  if (slopeCalibrating) {
    Serial.print("SLOPE BASELINE UPDATE CANCELLED: "); Serial.println(reason);
  }
  slopeCalibrating = false;
  slopeFrames = 0;
  lastSlopeAttemptMs = millis();
  stablePitchSinceMs = millis();
  stablePitchAnchor = relativePitchDeg;
}

void beginCalibration() {
  cancelSlopeCalibration("manual/startup calibration");
  slopeBaselinePitchValid = false;
  calibrationFrames = 0;
  calibrated = false;
  usableRangeValid = false;
  estimatedForwardReachM = 0.0f;
  rangeSplashStartMs = 0;
  resetAlerts();
  for (int z = 0; z < ZONES; ++z) {
    distanceSum[z] = 0;
    validCount[z] = 0;
    baselineMM[z] = 0;
    provisionalBaseline[z] = false;
    trustedBaseline[z] = false;
    normallyVisible[z] = false;
    zoneState[z] = '?';
  }
  Serial.println();
  Serial.println("CALIBRATION: WALKER STATIONARY, FLAT GROUND ONLY");
  Serial.println("Collecting 100 frames (~20 s at 5 Hz)");
}

void printCalibration() {
  uint8_t nProvisional = 0, nTrusted = 0;
  Serial.println("\nBASELINE MATRIX (mm; x=provisional, X=no baseline):");
  for (int r = 0; r < ROWS; ++r) {
    for (int c = 0; c < COLS; ++c) {
      int z = r * COLS + c;
      if (trustedBaseline[z]) {
        Serial.print(baselineMM[z]);
        nTrusted++;
      } else if (provisionalBaseline[z]) {
        Serial.print(baselineMM[z]);
        Serial.print('x');
        nProvisional++;
      } else {
        Serial.print('X');
      }
      Serial.print('\t');
    }
    Serial.println();
  }
  Serial.print("\nVALID SAMPLES OUT OF "); Serial.print(calibrationFrames); Serial.println(":");
  for (int r = 0; r < ROWS; ++r) {
    for (int c = 0; c < COLS; ++c) {
      Serial.print(validCount[r * COLS + c]);
      Serial.print('\t');
    }
    Serial.println();
  }
  Serial.print("Trusted baseline zones: ");
  Serial.println(nTrusted);
  Serial.print("Provisional-only zones: ");
  Serial.println(nProvisional);
  Serial.println("A 10-sample baseline is for diagnostics, never primary confirmation.");
}

void collectCalibrationFrame() {
  ++calibrationFrames;
  for (int r = 0; r < ROWS; ++r) {
    for (int c = 0; c < COLS; ++c) {
      int z = r * COLS + c;
      int idx = sensorIndex(r, c);
      if (isValidDistance(idx)) {
        distanceSum[z] += frame.distance_mm[idx];
        ++validCount[z];
      }
    }
  }
  if (calibrationFrames % 20 == 0) {
    Serial.print("Calibration "); Serial.print(calibrationFrames);
    Serial.print('/'); Serial.println(CAL_FRAMES);
  }
  if (calibrationFrames < CAL_FRAMES) return;

  for (int z = 0; z < ZONES; ++z) {
    provisionalBaseline[z] = validCount[z] >= MIN_PROVISIONAL_SAMPLES;
    trustedBaseline[z] = validCount[z] >= MIN_TRUSTED_SAMPLES;
    normallyVisible[z] = validCount[z] >= MIN_NORMALLY_VISIBLE;
    if (provisionalBaseline[z]) {
      baselineMM[z] = distanceSum[z] / validCount[z];
    }
  }
  // Derive a conservative usable range from the startup calibration.
  // The furthest trusted column is used only if every intervening column
  // also has adequate trusted returns (contiguous near-to-far coverage).
  usableRangeValid = false;
  estimatedForwardReachM = 0.0f;
  for (uint8_t c = 0; c < COLS; ++c) {
    uint8_t trusted = 0;
    for (uint8_t r = 0; r < ROWS; ++r)
      if (trustedBaseline[r * COLS + c]) ++trusted;
    if (trusted < MIN_TRUSTED_PER_USABLE_COL) break;
    furthestUsableCol = c;
    usableRangeValid = true;
  }
  if (usableRangeValid) {
    // Report a median of trusted baseline ground projections in the last
    // usable column; approximate horizontal reach, NOT a verified hazard
    // detection range. Uses measured ranges and the configured ray geometry.
    float projected[ROWS];
    uint8_t n = 0;
    for (uint8_t r = 0; r < ROWS; ++r) {
      const int z = r * COLS + furthestUsableCol;
      if (!trustedBaseline[z]) continue;
      float ux, uy, uz;
      mapBeam(r, furthestUsableCol, ux, uy, uz);
      projected[n++] = baselineMM[z] * ux;
    }
    for (uint8_t i = 1; i < n; ++i) {
      float v = projected[i];
      int j = i - 1;
      while (j >= 0 && projected[j] > v) {
        projected[j + 1] = projected[j]; --j;
      }
      projected[j + 1] = v;
    }
    if (n) estimatedForwardReachM = projected[n / 2] / 1000.0f;
  }
  rangeSplashStartMs = millis();
  calibrated = true;
  Serial.print("CALIBRATED USABLE FAR COLUMN: ");
  if (usableRangeValid) {
    Serial.print(furthestUsableCol + 1);
    Serial.print("; estimated forward ground reach ~");
    Serial.print(estimatedForwardReachM, 2);
    Serial.println(" m (NOT validated edge detection distance)");
    if (estimatedForwardReachM < 1.0f)
      Serial.println("CAUTION: calibrated reach below 1.0 m project target.");
  } else Serial.println("NONE - ground coverage unverified");
  if (mpuReady && mpuResponding) {
    slopeBaselinePitch = relativePitchDeg;
    slopeBaselinePitchValid = true;
    stablePitchAnchor = relativePitchDeg;
    stablePitchSinceMs = millis();
    lastSlopeAttemptMs = millis();
  }
  Serial.println("\nCALIBRATION COMPLETE");
  printCalibration();
  Serial.println("\nMonitoring. Send 'r' to reset alerts, 'c' to recalibrate.");
}

// Returns the largest 8-connected component of a mask.
int largestComponent(const bool mask[ZONES]) {
  bool seen[ZONES] = {false};
  int largest = 0;
  for (int start = 0; start < ZONES; ++start) {
    if (!mask[start] || seen[start]) continue;
    int queue[ZONES], head = 0, tail = 0, count = 0;
    queue[tail++] = start;
    seen[start] = true;
    while (head < tail) {
      int z = queue[head++];
      ++count;
      int r = z / COLS, c = z % COLS;
      for (int dr = -1; dr <= 1; ++dr) {
        for (int dc = -1; dc <= 1; ++dc) {
          if (dr == 0 && dc == 0) continue;
          int nr = r + dr, nc = c + dc;
          if (nr < 0 || nr >= ROWS || nc < 0 || nc >= COLS) continue;
          int next = nr * COLS + nc;
          if (mask[next] && !seen[next]) {
            seen[next] = true;
            queue[tail++] = next;
          }
        }
      }
    }
    if (count > largest) largest = count;
  }
  return largest;
}

// Does any forward connected component contain >=2 missing zones
// and >=1 valid longer-distance zone? This is CAUTION evidence only.
bool hasMixedForwardCluster() {
  bool seen[ZONES] = {false};
  for (int start = 0; start < ZONES; ++start) {
    if (!currentEarlyMask[start] || seen[start]) continue;
    int queue[ZONES], head = 0, tail = 0;
    queue[tail++] = start;
    seen[start] = true;
    int e = 0, m = 0;
    while (head < tail) {
      int z = queue[head++];
      if (zoneState[z] == 'E') ++e;
      if (zoneState[z] == 'M') ++m;
      int r = z / COLS, c = z % COLS;
      for (int dr = -1; dr <= 1; ++dr) {
        for (int dc = -1; dc <= 1; ++dc) {
          if (!dr && !dc) continue;
          int nr = r + dr, nc = c + dc;
          if (nr < 0 || nr >= ROWS || nc < 0 || nc >= COLS) continue;
          int next = nr * COLS + nc;
          if (currentEarlyMask[next] && !seen[next]) {
            seen[next] = true;
            queue[tail++] = next;
          }
        }
      }
    }
    if (m >= 2 && e >= 1) return true;
  }
  return false;
}

// Spatial persistence: at least two current candidate zones must be
// at or adjacent to a candidate zone from the previous frame.
int matchedNearby(const bool nowMask[ZONES], const bool beforeMask[ZONES]) {
  int matches = 0;
  for (int z = 0; z < ZONES; ++z) {
    if (!nowMask[z]) continue;
    int r = z / COLS, c = z % COLS;
    bool found = false;
    for (int dr = -1; dr <= 1 && !found; ++dr) {
      for (int dc = -1; dc <= 1; ++dc) {
        int nr = r + dr, nc = c + dc;
        if (nr < 0 || nr >= ROWS || nc < 0 || nc >= COLS) continue;
        if (beforeMask[nr * COLS + nc]) { found = true; break; }
      }
    }
    if (found) ++matches;
  }
  return matches;
}

void analyseFrame() {
  ++analysedFrames;
  // Snapshot the MPU measurement once for this complete ToF frame.
  framePitchDeltaDeg = relativePitchDeg - slopeBaselinePitch;
  estimateGroundPlane();
  pitchModelOutsideRange = !ground.valid;
  int nGoodTrusted = 0, nE = 0, nEProvisional = 0, nM = 0, n255 = 0;
  int calibratedFar[2] = {0, 0}, validFar[2] = {0, 0};
  int clearNearTrusted = 0, clearForwardTrusted = 0;
  bool missingOnly[ZONES];

  for (int r = 0; r < ROWS; ++r) {
    for (int c = 0; c < COLS; ++c) {
      int z = r * COLS + c;
      int idx = sensorIndex(r, c);
      uint8_t status = frame.target_status[idx];
      bool good = isValidDistance(idx);
      if (status == 255) ++n255;

      if (c >= 6 && trustedBaseline[z]) {
        ++calibratedFar[c - 6];
        if (good) ++validFar[c - 6];
      }

      zoneState[z] = '?';
      currentEMask[z] = false;
      currentEarlyMask[z] = false;
      missingOnly[z] = false;

      if (good && provisionalBaseline[z]) {
        int expectation=expectedGroundMM(z);
        int change = (ground.valid && expectation>0)
          ? ((int)frame.distance_mm[idx]-expectation) : 0;
        if (trustedBaseline[z]) {
          ++nGoodTrusted;
          if (c < FIRST_FORWARD_COL) ++clearNearTrusted;
          else ++clearForwardTrusted;
          if (change >= DROP_THRESHOLD_MM) {
            zoneState[z] = 'E';
            currentEMask[z] = true;
            ++nE;
          } else {
            zoneState[z] = '.';
          }
        } else {
          if (change >= DROP_THRESHOLD_MM) {
            zoneState[z] = 'e'; // diagnostic; NOT confirmation
            ++nEProvisional;
          } else {
            zoneState[z] = 'p'; // provisional baseline, currently observed
          }
        }
      } else if (normallyVisible[z] && status == 255 &&
                 usableRangeValid && c <= furthestUsableCol) {
        zoneState[z] = 'M';
        ++nM;
      }

      // Forward early-warning evidence; exclude provisional 'e' zones.
      if (c >= FIRST_FORWARD_COL) {
        if (zoneState[z] == 'E' || zoneState[z] == 'M')
          currentEarlyMask[z] = true;
        if (zoneState[z] == 'M') missingOnly[z] = true;
      }
    }
  }

  int largestE = largestComponent(currentEMask);
  int largestMForward = largestComponent(missingOnly);
  bool mixed = hasMixedForwardCluster();
  bool eCandidate = ground.valid && largestE >= MIN_CONNECTED_E;
  bool earlyCandidate = (largestMForward >= MIN_CONNECTED_M) || mixed;
  edgeCandidatePresent = eCandidate || earlyCandidate;
  // Even a *single* longer trusted zone can mean the surface is changing.
  // Do not let an automatic recalibration absorb such a signal.
  frameHasTrustedAnomaly = (nE > 0 || nM > 0);

  int matchedE = previousECandidate ?
    matchedNearby(currentEMask, previousEMask) : 0;
  int matchedEarly = previousEarlyCandidate ?
    matchedNearby(currentEarlyMask, previousEarlyMask) : 0;

  if (eCandidate) {
    eStreak = (previousECandidate && matchedE >= MIN_MATCHED_ZONES)
      ? (uint8_t)(eStreak + (eStreak < 250)) : 1;
  } else {
    eStreak = 0;
  }
  if (earlyCandidate) {
    earlyStreak = (previousEarlyCandidate && matchedEarly >= MIN_MATCHED_ZONES)
      ? (uint8_t)(earlyStreak + (earlyStreak < 250)) : 1;
  } else {
    earlyStreak = 0;
  }

  for (int z = 0; z < ZONES; ++z) {
    previousEMask[z] = currentEMask[z];
    previousEarlyMask[z] = currentEarlyMask[z];
  }
  previousECandidate = eCandidate;
  previousEarlyCandidate = earlyCandidate;

  bool distanceConfirmedNow = (eStreak >= CONFIRM_FRAMES);
  bool earlyConfirmedNow = (earlyStreak >= CONFIRM_FRAMES);
  if (distanceConfirmedNow) latchedDistance = true;
  if (earlyConfirmedNow) latchedEarly = true;
  distanceActive = distanceConfirmedNow;
  earlyActive = earlyConfirmedNow;


  // Determine current coverage within the *calibrated* envelope.
  // Missing observations beyond this envelope are expected, not a fault.
  int trustedUsableFar = 0, liveUsableFar = 0;
  if (usableRangeValid) {
    const uint8_t checkedStart = (furthestUsableCol > 0) ? furthestUsableCol - 1 : 0;
    for (uint8_t c = checkedStart; c <= furthestUsableCol; ++c)
      for (uint8_t r = 0; r < ROWS; ++r) {
        int z = r * COLS + c;
        if (!trustedBaseline[z]) continue;
        ++trustedUsableFar;
        if (isValidDistance(sensorIndex(r, c))) ++liveUsableFar;
      }
  }
  withinRangeCoverageOK = usableRangeValid && ground.valid &&
      trustedUsableFar >= MIN_LIVE_WITHIN_FAR &&
      liveUsableFar >= MIN_LIVE_WITHIN_FAR;
  // Retain the original name as a separate live-coverage signal, not a
  // demand for column 8 outside the established calibrated range.
  const bool farCoverage = withinRangeCoverageOK;
  forwardCoverageOK = farCoverage;

  // Two different clear conditions: a confirmed distance edge requires
  // A confirmed distance edge needs healthy sensing within the established
  // range; an early caution needs adequate live ground and no current hazard.
  // Clearing an alert does not verify ground beyond the calibrated range.
  const uint32_t frameNowMs = millis();
  const bool noCurrentHazardEvidence = nE == 0 && !edgeCandidatePresent &&
      !distanceActive && !earlyActive;
  const bool clearConfirmedDistance = ground.valid && farCoverage &&
      nGoodTrusted >= 8 && nM == 0 && noCurrentHazardEvidence;
  const bool clearEarlyCaution = ground.valid &&
      clearNearTrusted >= MIN_EARLY_CLEAR_NEAR_TRUSTED &&
      clearForwardTrusted >= MIN_EARLY_CLEAR_FORWARD_TRUSTED &&
      withinRangeCoverageOK &&
      noCurrentHazardEvidence && largestMForward < MIN_CONNECTED_M && !mixed;
  const bool reliableClearFrame = latchedDistance
      ? clearConfirmedDistance : clearEarlyCaution;

  if (!latchedDistance && !latchedEarly) {
    safeGroundSinceMs = 0;
    previousSafeFrameMs = 0;
    edgeBuzzerMuted = false;
  } else if (reliableClearFrame) {
    // Reject gaps in sensing: elapsed time without observations is not
    // counted as verified clear time.
    if (safeGroundSinceMs == 0 || previousSafeFrameMs == 0 ||
        frameNowMs - previousSafeFrameMs > MAX_SAFE_FRAME_GAP_MS) {
      safeGroundSinceMs = frameNowMs;
    }
    previousSafeFrameMs = frameNowMs;
    if (frameNowMs - safeGroundSinceMs >= SAFE_GROUND_SILENCE_MS) {
      if (!edgeBuzzerMuted) Serial.println("EDGE ALERT CLEARED: 2 s of reliable clear ground; buzzer and LCD return to current status.");
      edgeBuzzerMuted = true; // Both edge alert outputs are suppressed until a new hazard is observed.
    }
  } else {
    // Any new edge evidence or uncertainty restarts the countdown and
    // reactivates the buzzer while an alert is latched.
    safeGroundSinceMs = 0;
    previousSafeFrameMs = 0;
    edgeBuzzerMuted = false;
  }

  if (earlyCandidate && !firstEarlyPrinted) {
    firstEarlyPrinted = true;
    Serial.print("*** FIRST EARLY CANDIDATE at monitor frame ");
    Serial.print(analysedFrames);
    Serial.print(", uptime ms "); Serial.println(millis());
  }
  if (distanceConfirmedNow && !firstDistancePrinted) {
    firstDistancePrinted = true;
    Serial.print("*** FIRST CONFIRMED DISTANCE PATTERN at frame ");
    Serial.print(analysedFrames);
    Serial.print(", uptime ms "); Serial.println(millis());
  }

  const char *result;
  if (distanceConfirmedNow) {
    result = "DISTANCE EDGE DETECTED (CURRENT, experimental)";
  } else if (earlyConfirmedNow) {
    result = "POSSIBLE EDGE AHEAD (CURRENT missing/mixed pattern)";
  } else if (eCandidate) {
    result = "DISTANCE EDGE CANDIDATE (FIRST/PENDING frame)";
  } else if (earlyCandidate) {
    result = "EARLY CAUTION CANDIDATE (FIRST/PENDING frame)";
  } else if (latchedDistance) {
    result = "DISTANCE EDGE ALERT LATCHED (no current confirmation)";
  } else if (latchedEarly && !edgeBuzzerMuted) {
    result = "EARLY CAUTION LATCHED (no current confirmation)";
  } else if (!farCoverage) {
    result = "COVERAGE LIMITED - forward ground NOT verified";
  } else if (latchedEarly && edgeBuzzerMuted) {
    result = "EARLY ALERT SILENCED - observed ground clear for 2 s";
  } else {
    result = "NO EDGE EVIDENCE in observed zones (NOT verified safe)";
  }

  if (requestDetailedReport || millis() - lastDetailedReportMs >= 1000UL) {
    requestDetailedReport = false;
    lastDetailedReportMs = millis();
    Serial.println("\n========== ToF EDGE TEST v2 ==========");
    Serial.print("RESULT: "); Serial.println(result);
    Serial.print("Pitch delta from baseline: "); Serial.print(framePitchDeltaDeg, 2);
    Serial.print(" deg | geometry model: ");
    Serial.println(pitchModelOutsideRange ? "INVALID: DISTANCE EDGE UNAVAILABLE" : "ACTIVE (near-zone ground plane)");
    Serial.print("Ground fit: zones="); Serial.print(ground.inliers);
    Serial.print(" RMS(mm)="); Serial.print(ground.rms,1);
    Serial.print(" local incline(deg)="); Serial.print(ground.relativeSlope,1);
    Serial.print(" approx world incline(deg)=");Serial.println(ground.worldSlope,1);
    Serial.print("Plane-predicted zones: "); Serial.println(pitchCompensatedZones);
    Serial.print("Monitor frame: "); Serial.println(analysedFrames);
    Serial.print("Trusted currently observed zones: "); Serial.println(nGoodTrusted);
    Serial.print("E trusted longer: "); Serial.print(nE);
    Serial.print(" | e provisional longer: "); Serial.println(nEProvisional);
    Serial.print("Largest connected E: "); Serial.print(largestE);
    Serial.print(" | E streak: "); Serial.print(eStreak);
    Serial.print(" | spatial matches: "); Serial.println(matchedE);
    Serial.print("New missing M (all zones): "); Serial.print(nM);
    Serial.print(" | largest forward M: "); Serial.println(largestMForward);
    Serial.print("Mixed forward E+M cluster: "); Serial.println(mixed ? "YES" : "NO");
    Serial.print("Early streak: "); Serial.print(earlyStreak);
    Serial.print(" | spatial matches: "); Serial.println(matchedEarly);
    Serial.print("Total status 255: "); Serial.println(n255);
    Serial.print("Far trusted baseline zones (col 7/8): ");
    Serial.print(calibratedFar[0]); Serial.print(" / "); Serial.println(calibratedFar[1]);
    Serial.print("Far CURRENT trusted valid (col 7/8): ");
    Serial.print(validFar[0]); Serial.print(" / "); Serial.println(validFar[1]);
    Serial.print("Calibrated usable column: ");
    if (usableRangeValid) Serial.println(furthestUsableCol + 1);
    else Serial.println("NONE");
    Serial.print("Estimated calibrated reach (m): ");
    Serial.println(estimatedForwardReachM, 2);
    Serial.print("In-range live/trusted coverage: ");
    Serial.print(liveUsableFar); Serial.print(" / "); Serial.println(trustedUsableFar);
    Serial.print("Forward coverage gate: ");
    Serial.println(farCoverage ? "PASS (diagnostic only)" : "LIMITED");
    Serial.print("Early clear observations [near, forward, far]: ");
    Serial.print(clearNearTrusted); Serial.print(" / ");
    Serial.print(clearForwardTrusted); Serial.print(" / ");
    Serial.println(validFar[0] + validFar[1]);
    Serial.print("Early-clear frame qualifies: "); Serial.println(clearEarlyCaution ? "YES" : "NO");
    Serial.print("Alert auto-silenced: "); Serial.println(edgeBuzzerMuted ? "YES" : "NO");
    Serial.print("Latched alerts [early, distance]: ");
    Serial.print(latchedEarly); Serial.print(" / "); Serial.println(latchedDistance);
    Serial.println("ZONE MAP: . trusted ground, E trusted longer, M newly missing");
    Serial.println("          p provisional ground, e provisional longer, ? unknown");
    for (int r = 0; r < ROWS; ++r) {
      for (int c = 0; c < COLS; ++c) {
        Serial.print(zoneState[r * COLS + c]);
        Serial.print(' ');
      }
      Serial.println();
    }
    Serial.println("======================================");
  }
}

// Keep monitoring with the original baseline during an attempted slope update.
// Do not accept data while any edge evidence is present or coverage is limited.
void startSlopeCalibration() {
  if (!calibrated || slopeCalibrating || !slopeBaselinePitchValid) return;
  slopeCalibrating = true;
  slopeFrames = 0;
  slopeCalStartedMs = millis();
  slopeCalMinPitch = slopeCalMaxPitch = relativePitchDeg;
  for (int z = 0; z < ZONES; ++z) { slopeSum[z] = 0; slopeCount[z] = 0; }
  Serial.println("SLOPE: collecting 25 candidate frames; old baseline remains active");
}

void collectSlopeCandidateFrame() {
  if (!slopeCalibrating) return;
  if (!mpuReady || !mpuResponding || !forwardCoverageOK ||
      latchedDistance || latchedEarly || edgeCandidatePresent || frameHasTrustedAnomaly) {
    cancelSlopeCalibration("edge evidence, fault, or insufficient coverage");
    return;
  }
  if (millis() - slopeCalStartedMs > SLOPE_RECAL_TIMEOUT_MS ||
      fabsf(relativePitchDeg - stablePitchAnchor) > SLOPE_STABILITY_BAND_DEG) {
    cancelSlopeCalibration("timeout or pitch moving");
    return;
  }
  if (relativePitchDeg < slopeCalMinPitch) slopeCalMinPitch = relativePitchDeg;
  if (relativePitchDeg > slopeCalMaxPitch) slopeCalMaxPitch = relativePitchDeg;
  if (slopeCalMaxPitch - slopeCalMinPitch > SLOPE_CAL_MAX_SPREAD_DEG) {
    cancelSlopeCalibration("pitch varies too much");
    return;
  }
  ++slopeFrames;
  for (int r = 0; r < ROWS; ++r) {
    for (int c = 0; c < COLS; ++c) {
      const int z = r * COLS + c, idx = sensorIndex(r, c);
      if (isValidDistance(idx)) { slopeSum[z] += frame.distance_mm[idx]; ++slopeCount[z]; }
    }
  }
  if (slopeFrames < SLOPE_CAL_FRAMES) return;

  // Require sufficient valid coverage of the same zones before swapping.
  int trusted = 0;
  const uint16_t minTrusted = (SLOPE_CAL_FRAMES * SLOPE_MIN_TRUSTED_PERCENT + 99) / 100;
  const uint16_t minVisible = (SLOPE_CAL_FRAMES * SLOPE_MIN_VISIBLE_PERCENT + 99) / 100;
  for (int z = 0; z < ZONES; ++z) {
    if (trustedBaseline[z]) {
      if (slopeCount[z] < minTrusted) {
        cancelSlopeCalibration("existing trusted zone no longer reliable"); return;
      }
      ++trusted;
    }
  }
  if (trusted < MIN_CONNECTED_E) { cancelSlopeCalibration("too few trusted zones"); return; }
  // Atomic from loop perspective: no sensor read or other function interleaves.
  for (int z = 0; z < ZONES; ++z) {
    provisionalBaseline[z] = slopeCount[z] >= 3;
    trustedBaseline[z] = slopeCount[z] >= minTrusted;
    normallyVisible[z] = slopeCount[z] >= minVisible;
    baselineMM[z] = provisionalBaseline[z] ? slopeSum[z] / slopeCount[z] : 0;
  }
  slopeBaselinePitch = relativePitchDeg;
  slopeBaselinePitchValid = true;
  slopeCalibrating = false;
  slopeFrames = 0;
  lastSlopeAttemptMs = millis();
  stablePitchSinceMs = millis();
  stablePitchAnchor = relativePitchDeg;
  // Clear frame history but not previously latched alerts (latched ones prevent update).
  eStreak = earlyStreak = 0;
  previousECandidate = previousEarlyCandidate = false;
  for (int z = 0; z < ZONES; ++z) {
    previousEMask[z] = false; previousEarlyMask[z] = false;
  }
  Serial.print("SLOPE BASELINE UPDATED at pitch "); Serial.print(slopeBaselinePitch, 1);
  Serial.println(" deg (relative to startup)");
}

void serviceSlopeTrigger() {
  if (!calibrated || slopeCalibrating || !slopeBaselinePitchValid ||
      !mpuReady || !mpuResponding || !forwardCoverageOK ||
      latchedDistance || latchedEarly || edgeCandidatePresent || frameHasTrustedAnomaly) {
    stablePitchSinceMs = millis();
    stablePitchAnchor = relativePitchDeg;
    return;
  }
  if (fabsf(relativePitchDeg - stablePitchAnchor) > SLOPE_STABILITY_BAND_DEG) {
    stablePitchAnchor = relativePitchDeg;
    stablePitchSinceMs = millis();
  }
  if (fabsf(relativePitchDeg - slopeBaselinePitch) >= SLOPE_TRIGGER_DEG &&
      millis() - stablePitchSinceMs >= SLOPE_STABLE_MS &&
      millis() - lastSlopeAttemptMs >= SLOPE_RECAL_COOLDOWN_MS) {
    startSlopeCalibration();
  }
}

}  // namespace Edge

// Returns true when a ranging frame has arrived recently.
bool tofHasFreshData() {
  return tofReady && Edge::lastFrameMs != 0 &&
         (millis() - Edge::lastFrameMs < TOF_STALE_MS);
}

void initToF() {
  lcdLine(0, "TOF INITIALIZING");
  lcdLine(1, "WAIT / FLAT FLOOR");
  if (!Edge::tof.begin()) {
    tofReady = false;
    Serial.println("ERROR: VL53L5CX not found at 0x29; MPU remains active.");
    return;
  }
  if (!Edge::tof.setResolution(64) ||
      !Edge::tof.setRangingFrequency(Edge::RANGING_HZ) ||
      !Edge::tof.setIntegrationTime(Edge::INTEGRATION_MS) ||
      !Edge::tof.startRanging()) {
    tofReady = false;
    Serial.println("ERROR: ToF configuration/ranging failed.");
    return;
  }
  tofReady = true;
  Edge::lastFrameMs = millis();
  Edge::beginCalibration();
}

void serviceToF() {
  if (!tofReady) return;
  if (Edge::tof.isDataReady()) {
    if (Edge::tof.getRangingData(&Edge::frame)) {
      Edge::lastFrameMs = millis();
      if (Edge::calibrated) {
        Edge::analyseFrame();
        if (Edge::ENABLE_AUTOMATIC_SLOPE_RECAL) {
          Edge::collectSlopeCandidateFrame();
          Edge::serviceSlopeTrigger();
        }
      } else Edge::collectCalibrationFrame();
    }
  }
}

void handleSerialCommands() {
  while (Serial.available()) {
    char command = Serial.read();
    if (command == 'c' || command == 'C') {
      if (tofReady) {
        Serial.println("ToF recalibration requested: HOLD STILL ON FLAT GROUND");
        Edge::beginCalibration();
        Edge::lastFrameMs = millis();
      } else Serial.println("ToF offline. Reboot after checking wiring.");
    } else if (command == 'r' || command == 'R') {
      Edge::resetAlerts();
      Serial.println("ToF alerts cleared; baseline retained.");
    } else if (command == 'v' || command == 'V') {
      Edge::requestDetailedReport = true;
      Serial.println("Full ToF report requested for next valid frame.");
    }
  }
}

void updateLCDAndAlarm() {
  if (millis() - lastDisplayMs < DISPLAY_PERIOD_MS) return;
  lastDisplayMs = millis();

  const char *top = "SYSTEM NORMAL";
  const char *bottom = "MPU OK  TOF OK";
  int frequency = 0;

  if (!mpuReady || !mpuResponding) {
    top = "MPU SENSOR FAULT";
    bottom = "CHECK MPU WIRING";
    frequency = 1500;
  } else if (!tofReady || !tofHasFreshData()) {
    top = "TOF SENSOR FAULT";
    bottom = "CHECK TOF WIRING";
    frequency = 1500;
  } else if (Edge::calibrated && !Edge::edgeBuzzerMuted && (Edge::latchedDistance || Edge::distanceActive)) {
    top = "EDGE DETECTED!";
    bottom = "STOP / RESET r";
    frequency = 1800;
  } else if (speedWarningActive) {
    static char speedMessage[17];
    top = "EXCESSIVE SPEED!";
    snprintf(speedMessage, sizeof(speedMessage), "SPEED %.2f m/s", wheelSpeedMps);
    bottom = speedMessage;
    frequency = 1600;
  } else if (Edge::calibrated && (Edge::earlyActive || (Edge::latchedEarly && !Edge::edgeBuzzerMuted))) {
    top = "POSSIBLE EDGE!";
    bottom = "STOP / RESET r";
    frequency = 0; // Possible-edge is visual-only; confirmed edge still sounds.
  } else if (fabsf(relativePitchDeg) >= SLOPE_WARNING_DEG) {
    top = "SLOPE WARNING";
    bottom = "CHECK INCLINE";
    frequency = 1000;
  } else if (!Edge::calibrated) {
    static char calibrationMessage[17];
    top = "TOF CALIBRATING";
    snprintf(calibrationMessage, sizeof(calibrationMessage), "FRAME %3u/%3u",
             (unsigned)Edge::calibrationFrames, (unsigned)Edge::CAL_FRAMES);
    bottom = calibrationMessage;
    frequency = 0;
  } else if (Edge::rangeSplashStartMs != 0 &&
             millis() - Edge::rangeSplashStartMs < Edge::RANGE_SPLASH_MS) {
    static char rangeMessage[17];
    top = "TOF CAL RANGE";
    if (Edge::usableRangeValid) {
      snprintf(rangeMessage, sizeof(rangeMessage), "REACH ~%.2f m", Edge::estimatedForwardReachM);
    } else {
      snprintf(rangeMessage, sizeof(rangeMessage), "RANGE UNVERIFIED");
    }
    bottom = rangeMessage;
    frequency = 0;
  } else if (Edge::slopeCalibrating) {
    static char slopeMessage[17];
    top = "SLOPE BASELINE";
    snprintf(slopeMessage, sizeof(slopeMessage), "UPDATE %2u/%2u",
             (unsigned)Edge::slopeFrames, (unsigned)Edge::SLOPE_CAL_FRAMES);
    bottom = slopeMessage;
    frequency = 1300; // Audible caution: baseline update is not verified safe.
  } else if (Edge::pitchModelOutsideRange) {
    top = "GROUND FIT LOW";
    bottom = "CHECK GROUND";
    frequency = 1300;
  } else if (!Edge::withinRangeCoverageOK) {
    top = "TOF SIGNAL LOW";
    bottom = "CHECK GROUND";
    frequency = 1300;
  }
  lcdLine(0, top);
  lcdLine(1, bottom);
  setBuzzerFrequency(frequency);
}

void serialHeartbeat() {
  if (millis() - lastStatusMs < 1000UL) return;
  lastStatusMs = millis();
  Serial.print("WALKER | MPU ");
  Serial.print((mpuReady && mpuResponding) ? "OK" : "FAULT");
  Serial.print(" | pitch rel="); Serial.print(relativePitchDeg, 1);
  Serial.print(" deg | speed="); Serial.print(wheelSpeedMps, 2);
  Serial.print(" m/s | speed warn="); Serial.print(speedWarningActive ? "YES" : "NO");
  Serial.print(" | pitch model ");
  Serial.print(Edge::pitchModelOutsideRange ? "LIMIT" : "ACTIVE");
  Serial.print(" | ToF ");
  if (!tofReady || !tofHasFreshData()) Serial.print("FAULT");
  else if (!Edge::calibrated) {
    Serial.print("CAL "); Serial.print(Edge::calibrationFrames);
    Serial.print("/"); Serial.print(Edge::CAL_FRAMES);
  } else if (Edge::latchedDistance) Serial.print(Edge::edgeBuzzerMuted ? "EDGE LATCHED (SILENT)" : "EDGE LATCHED");
  else if (Edge::latchedEarly) Serial.print(Edge::edgeBuzzerMuted ? "CAUTION LATCHED (SILENT)" : "CAUTION LATCHED");
  else Serial.print("MONITORING");
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  pinMode(HALL_PIN, INPUT_PULLUP); // Active-low Hall output; use external 3.3V pull-up if required.
  attachInterrupt(digitalPinToInterrupt(HALL_PIN), magnetDetected, FALLING);
  lastSpeedMs = millis();
  pinMode(BUZZER_PIN, OUTPUT);
  noTone(BUZZER_PIN);
  lcd.begin(16, 2);
  lcdLine(0, "SMART WALKER");
  lcdLine(1, "STARTING...");
  delay(500);

  Wire.begin(); // Nano ESP32: SDA=A4, SCL=A5
  Wire.setClock(400000);
  Wire.setTimeOut(50);  // Prevent indefinite wait on a dead I2C transaction
  Serial.println("SMART WALKER INTEGRATED MPU + ToF (EXPERIMENTAL)");
  Serial.println("Keep stationary on a level floor during startup.");
  Serial.println("Experimental near-zone 3D ground-plane estimation enabled.");
  Serial.println("Automatic baseline learning disabled; calibrated forward range learned at startup.");
  Serial.println("WARNING: Verify zone row/col orientation, 750-mm height, 60-degree mounting angle and FOV.");
  Serial.println("Commands: c=recalibrate ToF, r=clear ToF alerts, v=full ToF report");
  Serial.println("Hall sensor: D6 input, four magnets per revolution, 0.095 m wheel radius.");
  Serial.println("Speed warning: >=1.00 m/s; clears <=0.85 m/s; LCD and 1600 Hz buzzer.");
  Serial.println("POSSIBLE EDGE is LCD-only (no buzzer). CONFIRMED EDGE still sounds.");
  Serial.println("Hall filter: 15 ms pulse rejection, interval estimation, smoothing, stop timeout.");
  Serial.println("Master power switch: fresh startup and full calibration on power ON.");
  Serial.println("WARNING: IMU cannot prove zero translation; turns may still count as speed.");
  initMPU();
  initToF();
  portENTER_CRITICAL(&hallMux);
  hallHasPulse = false;
  hallPeriodUs = 0;
  hallPulseCount = 0;
  hallRejectedCount = 0;
  portEXIT_CRITICAL(&hallMux);
  lastSpeedMs = millis();
  lastHallLogMs = lastSpeedMs;
  lastDisplayMs = millis() - DISPLAY_PERIOD_MS;
}

void loop() {
  handleSerialCommands();
  serviceMPU();
  serviceToF();
  serviceWheelSpeed();
  updateLCDAndAlarm();
  serialHeartbeat();
  delay(2);
}
