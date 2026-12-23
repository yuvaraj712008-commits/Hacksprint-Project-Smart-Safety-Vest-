// ============================================================
// ESP32 - FIREFIGHTER SAFETY VEST (HARDWARE SENSORS)
// ============================================================
//
// HARDWARE CONNECTIONS (ESP32):
// ------------------------------------------------------------
// 1. Radar input & Telemetry: Raspberry Pi <-> USB Serial (UART0 @ 115200 baud)
// 2. SmartElex 1.8" TFT (ST7735): SPI (SCLK=18, MOSI=23, CS=10*, DC=9*, RST=8*)
//    *Verify GPIO 8/9/10 are free on your ESP32 variant (avoid flash pins on classic ESP32).
// 3. MLX90614 IR Temp: SDA GPIO 3, SCL GPIO 4 on Wire1 (Adafruit_MLX90614)
// 4. MQ-135 Gas Sensor: Analog GPIO 34 (ADC1, 12-bit 0-4095; use divider if AO > 3.3V)
// 5. MPU6050 6-DOF IMU: I2C Address 0x68/0x69 on Wire (SDA=21, SCL=22) or Wire1
// 6. DFPlayer Mini Audio: UART2 (RX=26, TX=27 @ 9600 baud)
// 7. HC-05 Bluetooth: UART1 (RX=16, TX=17 @ 9600 baud)
//
// RADAR INPUT FORMAT (from Raspberry Pi):
// ------------------------------------------------------------
// Human:    H,count,distance,angle,velocity\n
// No human: N,0,0,0,0\n
//
// USB SERIAL TELEMETRY TO RASPBERRY PI:
// ------------------------------------------------------------
// V,temp,mqRaw,fallDetected,possibleFall,pitch,roll,impact,mlxOk,mpuOk,mqOk\n
// ============================================================

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <Adafruit_MLX90614.h>
#include <DFRobotDFPlayerMini.h>
#include <math.h>

#ifndef ST77XX_ORANGE
#define ST77XX_ORANGE 0xFD20
#endif

// ============================================================
// TFT DISPLAY (SmartElex 1.8" ST7735 160x128)
// ============================================================

#define TFT_SCLK 18
#define TFT_MOSI 23
#define TFT_CS   10
#define TFT_DC    9
#define TFT_RST   8

Adafruit_ST7735 tft = Adafruit_ST7735(TFT_CS, TFT_DC, TFT_RST);

// ============================================================
// MLX90614 TEMPERATURE SENSOR (Wire1: GPIO 3, 4)
// ============================================================

#define MLX_SDA 3
#define MLX_SCL 4

Adafruit_MLX90614 mlx;

float temperature = 0.0;
bool mlxConnected = false;

// ============================================================
// MQ-135 AIR QUALITY / GAS SENSOR (ADC1: GPIO 34)
// ============================================================

#define MQ135_PIN 34
#define ADC_MAX_VALUE 4095.0f

int mq135Raw = 0;
float airQualityPPM = 0.0;
float displayAirPPM = 0.0;
bool displayAirWarning = false;
bool mqConnected = false;

#define AIR_WARNING_PPM 1000.0
#define MQ135_R0_KOHM 10.0
#define MQ135_RL_KOHM 10.0

// ============================================================
// MPU6050 6-DOF IMU (Wire: GPIO 21, 22 / Probes Wire & Wire1)
// ============================================================

#define MPU_SDA 21
#define MPU_SCL 22

#define MPU_PWR_MGMT_1   0x6B
#define MPU_SMPLRT_DIV   0x19
#define MPU_CONFIG       0x1A
#define MPU_ACCEL_CONFIG 0x1C
#define MPU_GYRO_CONFIG  0x1B
#define MPU_ACCEL_XOUT_H 0x3B
#define MPU_WHO_AM_I     0x75

bool mpuConnected = false;
uint8_t mpuAddress = 0x68;
TwoWire* mpuWire = &Wire;

float accelX = 0.0, accelY = 0.0, accelZ = 1.0;
float gyroX = 0.0, gyroY = 0.0, gyroZ = 0.0;
float pitch = 0.0;
float roll = 0.0;
float impactMagnitude = 1.0;

// Fall Detection State Machine
enum FallDetectionState
{
  FALL_STATE_NORMAL,
  FALL_STATE_FREE_FALL,
  FALL_STATE_IMPACT,
  FALL_STATE_ORIENTATION_CHECK,
  FALL_STATE_DETECTED
};

FallDetectionState fallState = FALL_STATE_NORMAL;
unsigned long freeFallStartTime = 0;
unsigned long impactTime = 0;
unsigned long orientationStartTime = 0;
unsigned long uprightStartTime = 0;

const float THRESHOLD_FREE_FALL      = 0.5;
const float THRESHOLD_IMPACT         = 2.5;
const float THRESHOLD_TILT_DEG       = 60.0;
const unsigned long FREE_FALL_TIMEOUT_MS   = 800;
const unsigned long IMPACT_TIMEOUT_MS      = 1000;
const unsigned long ORIENTATION_CONFIRM_MS = 1500;
const unsigned long RECOVERY_UPRIGHT_MS    = 1200;

bool possibleFall = false;
bool fallDetected = false;

// ============================================================
// HC-05 BLUETOOTH (UART1) & DFPLAYER MINI (UART2)
// ============================================================

#define BT_RX 16
#define BT_TX 17

#define DF_RX 26
#define DF_TX 27

HardwareSerial Bluetooth(1);
HardwareSerial DFSerial(2);
DFRobotDFPlayerMini dfPlayer;
bool dfPlayerReady = false;

// ============================================================
// RADAR VARIABLES (from Raspberry Pi)
// ============================================================

bool humanDetected = false;
int humanCount = 0;
float distance = 0.0;
float angle = 0.0;
float velocity = 0.0;

bool displayHumanDetected = false;
int displayHumanCount = 0;
float displayDistance = 0.0;
float displayAngle = 0.0;
float displayVelocity = 0.0;

// ============================================================
// AUDIO STATE MACHINE
// ============================================================

bool previousHighTemperature = false;
bool previousPoorAir = false;
bool previousFallDetected = false;

enum AudioState
{
  AUDIO_IDLE,
  AUDIO_HUMAN,
  AUDIO_COUNT,
  AUDIO_DISTANCE_WHOLE,
  AUDIO_DISTANCE_POINT,
  AUDIO_DISTANCE_DECIMAL1,
  AUDIO_DISTANCE_DECIMAL2,
  AUDIO_DISTANCE_METER,
  AUDIO_NO_HUMAN
};

AudioState audioState = AUDIO_IDLE;
unsigned long lastAudioAction = 0;
int audioHumanCount = 0;
float audioDistance = 0.0;

// ============================================================
// SERIAL BUFFERS & TIMERS
// ============================================================

String radarBuffer = "";

unsigned long lastSensorRead = 0;
unsigned long lastTelemetrySend = 0;
unsigned long lastDisplayPage = 0;
unsigned long lastBluetooth = 0;
unsigned long lastRadarSnapshot = 0;

int currentPage = 0;

#define SENSOR_INTERVAL       200
#define TELEMETRY_INTERVAL    250
#define DISPLAY_PAGE_TIME     2500
#define BLUETOOTH_INTERVAL    1000
#define RADAR_UPDATE_INTERVAL 10000
#define AUDIO_STEP_INTERVAL   1000

// ============================================================
// FUNCTION DECLARATIONS
// ============================================================

void initMPU6050();
void readMPU6050();
void processFallDetection();
void readTemperature();
void readAirQuality();
void sendTelemetryToPi();
void readRadarData();
void playTrack(uint16_t track);
void speakNumber(int number);
void speakDistance(float d);
void startRadarAudio();
void updateRadarSnapshot();
void processRadarAudio();
void playTemperatureWarning();
void playAirWarning();
void playFallWarning();
void processWarningAudio();
void showHumanPage();
void showMotionPage();
void showEnvironmentPage();
void showStatusPage();
void showStartup();

// ============================================================
// MPU6050 INITIALIZATION & READING
// ============================================================

bool probeMpu(TwoWire* bus, uint8_t addr)
{
  bus->beginTransmission(addr);
  bus->write(MPU_WHO_AM_I);
  if (bus->endTransmission() != 0) return false;

  bus->requestFrom((uint8_t)addr, (uint8_t)1);
  if (bus->available())
  {
    byte who = bus->read();
    if (who == 0x68 || who == 0x70 || who == 0x72)
    {
      return true;
    }
  }
  return false;
}

void initMPU6050()
{
  Serial.println("[MPU6050] Initializing...");
  mpuConnected = false;

  if (probeMpu(&Wire, 0x68)) {
    mpuWire = &Wire;
    mpuAddress = 0x68;
    mpuConnected = true;
  } else if (probeMpu(&Wire, 0x69)) {
    mpuWire = &Wire;
    mpuAddress = 0x69;
    mpuConnected = true;
  } else if (probeMpu(&Wire1, 0x68)) {
    mpuWire = &Wire1;
    mpuAddress = 0x68;
    mpuConnected = true;
  } else if (probeMpu(&Wire1, 0x69)) {
    mpuWire = &Wire1;
    mpuAddress = 0x69;
    mpuConnected = true;
  }

  if (!mpuConnected)
  {
    Serial.println("[MPU6050] NOT DETECTED");
    return;
  }

  mpuWire->beginTransmission(mpuAddress);
  mpuWire->write(MPU_PWR_MGMT_1);
  mpuWire->write(0x00);
  mpuWire->endTransmission();
  delay(50);

  mpuWire->beginTransmission(mpuAddress);
  mpuWire->write(MPU_SMPLRT_DIV);
  mpuWire->write(0x07);
  mpuWire->endTransmission();

  mpuWire->beginTransmission(mpuAddress);
  mpuWire->write(MPU_CONFIG);
  mpuWire->write(0x03);
  mpuWire->endTransmission();

  mpuWire->beginTransmission(mpuAddress);
  mpuWire->write(MPU_ACCEL_CONFIG);
  mpuWire->write(0x00);
  mpuWire->endTransmission();

  mpuWire->beginTransmission(mpuAddress);
  mpuWire->write(MPU_GYRO_CONFIG);
  mpuWire->write(0x00);
  mpuWire->endTransmission();

  Serial.println("[MPU6050] Connected");
}

void readMPU6050()
{
  if (!mpuConnected)
  {
    static unsigned long lastRetry = 0;
    if (millis() - lastRetry > 3000)
    {
      lastRetry = millis();
      initMPU6050();
    }
    return;
  }

  mpuWire->beginTransmission(mpuAddress);
  mpuWire->write(MPU_ACCEL_XOUT_H);
  if (mpuWire->endTransmission() != 0)
  {
    mpuConnected = false;
    Serial.println("[MPU6050] NOT DETECTED");
    return;
  }

  mpuWire->requestFrom((uint8_t)mpuAddress, (uint8_t)14);
  if (mpuWire->available() < 14)
  {
    return;
  }

  int16_t rawAx = (mpuWire->read() << 8) | mpuWire->read();
  int16_t rawAy = (mpuWire->read() << 8) | mpuWire->read();
  int16_t rawAz = (mpuWire->read() << 8) | mpuWire->read();
  (void)mpuWire->read(); (void)mpuWire->read();
  int16_t rawGx = (mpuWire->read() << 8) | mpuWire->read();
  int16_t rawGy = (mpuWire->read() << 8) | mpuWire->read();
  int16_t rawGz = (mpuWire->read() << 8) | mpuWire->read();

  accelX = rawAx / 16384.0f;
  accelY = rawAy / 16384.0f;
  accelZ = rawAz / 16384.0f;

  impactMagnitude = sqrtf(accelX * accelX + accelY * accelY + accelZ * accelZ);

  gyroX = rawGx / 131.0f;
  gyroY = rawGy / 131.0f;
  gyroZ = rawGz / 131.0f;

  pitch = atan2f(-accelX, sqrtf(accelY * accelY + accelZ * accelZ)) * 57.2957795f;
  roll  = atan2f(accelY, accelZ) * 57.2957795f;

  processFallDetection();
}

void processFallDetection()
{
  if (!mpuConnected)
  {
    fallState = FALL_STATE_NORMAL;
    fallDetected = false;
    possibleFall = false;
    return;
  }

  unsigned long now = millis();
  bool isTilted = (fabsf(pitch) >= THRESHOLD_TILT_DEG || fabsf(roll) >= THRESHOLD_TILT_DEG);
  bool isUpright = (fabsf(pitch) < 35.0f && fabsf(roll) < 35.0f);

  switch (fallState)
  {
    case FALL_STATE_NORMAL:
      fallDetected = false;
      possibleFall = false;
      if (impactMagnitude < THRESHOLD_FREE_FALL)
      {
        fallState = FALL_STATE_FREE_FALL;
        freeFallStartTime = now;
        possibleFall = true;
      }
      break;

    case FALL_STATE_FREE_FALL:
      possibleFall = true;
      if (impactMagnitude > THRESHOLD_IMPACT)
      {
        fallState = FALL_STATE_IMPACT;
        impactTime = now;
      }
      else if (now - freeFallStartTime > FREE_FALL_TIMEOUT_MS)
      {
        fallState = FALL_STATE_NORMAL;
        possibleFall = false;
      }
      break;

    case FALL_STATE_IMPACT:
      possibleFall = true;
      if (isTilted)
      {
        fallState = FALL_STATE_ORIENTATION_CHECK;
        orientationStartTime = now;
      }
      else if (now - impactTime > IMPACT_TIMEOUT_MS)
      {
        fallState = FALL_STATE_NORMAL;
        possibleFall = false;
      }
      break;

    case FALL_STATE_ORIENTATION_CHECK:
      possibleFall = true;
      if (!isTilted)
      {
        fallState = FALL_STATE_NORMAL;
        possibleFall = false;
      }
      else if (now - orientationStartTime >= ORIENTATION_CONFIRM_MS)
      {
        fallState = FALL_STATE_DETECTED;
        fallDetected = true;
        possibleFall = false;
        uprightStartTime = 0;
      }
      break;

    case FALL_STATE_DETECTED:
      fallDetected = true;
      possibleFall = false;
      if (isUpright)
      {
        if (uprightStartTime == 0)
        {
          uprightStartTime = now;
        }
        else if (now - uprightStartTime >= RECOVERY_UPRIGHT_MS)
        {
          fallState = FALL_STATE_NORMAL;
          fallDetected = false;
          uprightStartTime = 0;
        }
      }
      else
      {
        uprightStartTime = 0;
      }
      break;
  }
}

// ============================================================
// MLX90614 TEMPERATURE
// ============================================================

void readTemperature()
{
  float rawTemp = mlx.readAmbientTempC();

  if (!isnan(rawTemp) && rawTemp >= -40.0f && rawTemp <= 125.0f)
  {
    temperature = rawTemp;
    mlxConnected = true;
  }
  else
  {
    mlxConnected = false;
  }
}

// ============================================================
// MQ-135 AIR QUALITY (12-bit ADC 0-4095)
// ============================================================

void readAirQuality()
{
  long total = 0;
  const int samples = 10;
  for (int i = 0; i < samples; i++)
  {
    total += analogRead(MQ135_PIN);
    delay(2);
  }
  float adc = (float)total / samples;
  mq135Raw = (int)roundf(adc);

  if (adc < 1.0f) adc = 1.0f;
  float RS = MQ135_RL_KOHM * ((ADC_MAX_VALUE / adc) - 1.0f);
  float ratio = RS / MQ135_R0_KOHM;
  float ppm = 116.6020682f * powf(ratio, -2.769034857f);
  if (ppm < 0.0f) ppm = 0.0f;

  displayAirPPM = ppm;
  airQualityPPM = displayAirPPM;
  displayAirWarning = (airQualityPPM > AIR_WARNING_PPM);
  mqConnected = (mq135Raw >= 0 && mq135Raw <= 4095);
}

float readMQ135PPM()
{
  return displayAirPPM;
}

// ============================================================
// TELEMETRY TO RASPBERRY PI (UART0 USB @ 115200)
// ============================================================

void sendTelemetryToPi()
{
  Serial.print("V,");
  Serial.print(mlxConnected ? temperature : -999.0f, 1);
  Serial.print(",");

  if (mqConnected)
  {
    Serial.print((int)roundf(displayAirPPM > 0 ? displayAirPPM : mq135Raw));
  }
  else
  {
    Serial.print("-1");
  }
  Serial.print(",");

  Serial.print(fallDetected ? "1" : "0");
  Serial.print(",");
  Serial.print(possibleFall ? "1" : "0");
  Serial.print(",");

  if (mpuConnected)
  {
    Serial.print(pitch, 1);
    Serial.print(",");
    Serial.print(roll, 1);
    Serial.print(",");
    Serial.print(impactMagnitude, 2);
  }
  else
  {
    Serial.print("0.0,0.0,0.00");
  }
  Serial.print(",");

  Serial.print(mlxConnected ? "1" : "0");
  Serial.print(",");
  Serial.print(mpuConnected ? "1" : "0");
  Serial.print(",");
  Serial.println(mqConnected ? "1" : "0");

  Serial.print("TEMP:");
  Serial.print(mlxConnected ? temperature : -999.0f, 1);
  Serial.print(",AIR_PPM:");
  Serial.print((int)roundf(displayAirPPM > 0 ? displayAirPPM : mq135Raw));
  Serial.print(",AIR_STATUS:");
  Serial.print(displayAirWarning ? "WARNING" : "NORMAL");
  Serial.print(",FALL:");
  Serial.println(mpuConnected ? (fallDetected ? "DETECTED" : "NO_FALL") : "NO_DATA");
}

// ============================================================
// DFPLAYER TRACK PLAYER & AUDIO STATE MACHINE
// ============================================================

void playTrack(uint16_t track)
{
  if (!dfPlayerReady) return;
  dfPlayer.playMp3Folder(track);
}

void speakNumber(int number)
{
  if (number == 0) playTrack(14);
  else if (number >= 1 && number <= 9) playTrack(4 + number);
}

void speakDistance(float d)
{
  if (d < 0.0f) return;

  int wholeNumber = (int)d;
  int decimalNumber = (int)((d - wholeNumber) * 100.0f + 0.5f);
  if (decimalNumber >= 100) decimalNumber = 99;

  if (wholeNumber >= 0 && wholeNumber <= 9) speakNumber(wholeNumber);

  if (decimalNumber > 0)
  {
    playTrack(15);
    int tens = decimalNumber / 10;
    int ones = decimalNumber % 10;
    if (tens > 0) speakNumber(tens);
    speakNumber(ones);
  }
  playTrack(16);
}

void startRadarAudio()
{
  if (!dfPlayerReady || audioState != AUDIO_IDLE) return;

  audioHumanCount = displayHumanCount;
  audioDistance = displayDistance;
  audioState = displayHumanDetected ? AUDIO_HUMAN : AUDIO_NO_HUMAN;
  lastAudioAction = millis() - AUDIO_STEP_INTERVAL;
}

void updateRadarSnapshot()
{
  displayHumanDetected = humanDetected;
  displayHumanCount = humanCount;
  displayDistance = distance;
  displayAngle = angle;
  displayVelocity = velocity;

  if (currentPage == 0) showHumanPage();
  else if (currentPage == 1) showMotionPage();
  else if (currentPage == 2) showEnvironmentPage();
  else if (currentPage == 3) showStatusPage();

  startRadarAudio();
}

void processRadarAudio()
{
  if (!dfPlayerReady || audioState == AUDIO_IDLE) return;
  unsigned long now = millis();
  if (now - lastAudioAction < AUDIO_STEP_INTERVAL) return;
  lastAudioAction = now;

  if (audioState == AUDIO_HUMAN) { playTrack(1); audioState = AUDIO_COUNT; }
  else if (audioState == AUDIO_COUNT) {
    if (audioHumanCount >= 1 && audioHumanCount <= 9) speakNumber(audioHumanCount);
    audioState = AUDIO_DISTANCE_WHOLE;
  }
  else if (audioState == AUDIO_DISTANCE_WHOLE) {
    int whole = constrain((int)audioDistance, 0, 9);
    speakNumber(whole);
    audioState = AUDIO_DISTANCE_POINT;
  }
  else if (audioState == AUDIO_DISTANCE_POINT) { playTrack(15); audioState = AUDIO_DISTANCE_DECIMAL1; }
  else if (audioState == AUDIO_DISTANCE_DECIMAL1) {
    speakNumber(max(0, ((int)(audioDistance * 10.0f)) % 10));
    audioState = AUDIO_DISTANCE_DECIMAL2;
  }
  else if (audioState == AUDIO_DISTANCE_DECIMAL2) {
    speakNumber(max(0, ((int)(audioDistance * 100.0f)) % 10));
    audioState = AUDIO_DISTANCE_METER;
  }
  else if (audioState == AUDIO_DISTANCE_METER) { playTrack(16); audioState = AUDIO_IDLE; }
  else if (audioState == AUDIO_NO_HUMAN) { playTrack(2); audioState = AUDIO_IDLE; }
}

void playTemperatureWarning() { playTrack(4); }
void playAirWarning() { playTrack(3); }
void playFallWarning() { playTrack(4); }

void processWarningAudio()
{
  bool highTemp = (mlxConnected && temperature > 60.0f);
  bool poorAir  = (mqConnected && airQualityPPM > 1000.0f);

  if (audioState == AUDIO_IDLE)
  {
    if (fallDetected && !previousFallDetected) playFallWarning();
    else if (highTemp && !previousHighTemperature) playTemperatureWarning();
    else if (poorAir && !previousPoorAir) playAirWarning();
  }

  previousFallDetected = fallDetected;
  previousHighTemperature = highTemp;
  previousPoorAir = poorAir;
}

// ============================================================
// READ RADAR DATA FROM RASPBERRY PI
// ============================================================

void readRadarData()
{
  while (Serial.available())
  {
    char c = Serial.read();

    if (c == '\n' || c == '\r')
    {
      if (radarBuffer.length() > 0)
      {
        String data = radarBuffer;
        radarBuffer = "";

        if (data.startsWith("H,"))
        {
          int c1 = data.indexOf(',');
          int c2 = data.indexOf(',', c1 + 1);
          int c3 = data.indexOf(',', c2 + 1);
          int c4 = data.indexOf(',', c3 + 1);

          if (c1 > 0 && c2 > c1 && c3 > c2 && c4 > c3)
          {
            humanDetected = true;
            humanCount = data.substring(c1 + 1, c2).toInt();
            distance = data.substring(c2 + 1, c3).toFloat();
            angle = data.substring(c3 + 1, c4).toFloat();
            velocity = data.substring(c4 + 1).toFloat();
          }
        }
        else if (data.startsWith("N,"))
        {
          humanDetected = false;
          humanCount = 0;
          distance = 0.0f;
          angle = 0.0f;
          velocity = 0.0f;
        }
      }
    }
    else
    {
      radarBuffer += c;
      if (radarBuffer.length() > 100) radarBuffer = "";
    }
  }
}

// ============================================================
// ST7735 TFT DISPLAY PAGES (160x128 Landscape)
// ============================================================

void showHumanPage()
{
  tft.fillScreen(ST77XX_BLACK);
  tft.drawRect(2, 2, 156, 124, ST77XX_CYAN);

  if (displayHumanDetected && displayHumanCount > 0)
  {
    tft.setTextColor(ST77XX_GREEN);
    tft.setTextSize(2);
    tft.setCursor(12, 12);
    tft.println("HUMAN");
    tft.setCursor(12, 34);
    tft.println("DETECTED");

    tft.setTextColor(ST77XX_WHITE);
    tft.setCursor(12, 68);
    tft.print("COUNT: ");
    tft.println(displayHumanCount);

    tft.setCursor(12, 94);
    tft.print("DIST: ");
    tft.print(displayDistance, 2);
    tft.println("m");
  }
  else
  {
    tft.setTextColor(ST77XX_YELLOW);
    tft.setTextSize(2);
    tft.setCursor(12, 34);
    tft.println("NO HUMAN");
    tft.setCursor(12, 62);
    tft.println("DETECTED");
  }
}

void showMotionPage()
{
  tft.fillScreen(ST77XX_BLACK);
  tft.drawRect(2, 2, 156, 124, ST77XX_CYAN);

  tft.setTextColor(ST77XX_CYAN);
  tft.setTextSize(2);
  tft.setCursor(10, 10);
  tft.println("ANGLE");

  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(10, 32);
  tft.print(displayAngle, 2);
  tft.println(" deg");

  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(10, 68);
  tft.println("VELOCITY");

  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(10, 90);
  tft.print(displayVelocity, 2);
  tft.println(" m/s");
}

void showEnvironmentPage()
{
  tft.fillScreen(ST77XX_BLACK);
  tft.drawRect(2, 2, 156, 124, ST77XX_CYAN);

  tft.setTextColor(ST77XX_ORANGE);
  tft.setTextSize(1);
  tft.setCursor(10, 10);
  tft.println("TEMPERATURE");

  tft.setTextSize(3);
  tft.setCursor(10, 24);
  if (mlxConnected)
  {
    tft.setTextColor(temperature > 60.0f ? ST77XX_RED : ST77XX_WHITE);
    tft.print(temperature, 1);
    tft.println(" C");
  }
  else
  {
    tft.setTextColor(ST77XX_YELLOW);
    tft.setTextSize(2);
    tft.println("NO DATA");
  }

  tft.setTextColor(ST77XX_CYAN);
  tft.setTextSize(1);
  tft.setCursor(10, 68);
  tft.println("AIR QUALITY (RAW)");

  tft.setTextSize(3);
  tft.setCursor(10, 82);
  if (mqConnected)
  {
    tft.setTextColor(displayAirWarning ? ST77XX_RED : ST77XX_GREEN);
    tft.print(mq135Raw);
  }
  else
  {
    tft.setTextColor(ST77XX_YELLOW);
    tft.setTextSize(2);
    tft.println("NO DATA");
  }
}

void showStatusPage()
{
  tft.fillScreen(ST77XX_BLACK);
  tft.drawRect(2, 2, 156, 124, fallDetected ? ST77XX_RED : ST77XX_CYAN);

  tft.setTextColor(ST77XX_WHITE);
  tft.setTextSize(2);
  tft.setCursor(10, 10);
  tft.println("FALL STATUS");

  tft.setCursor(10, 42);
  if (!mpuConnected) { tft.setTextColor(ST77XX_YELLOW); tft.println("NO DATA"); }
  else if (fallDetected) { tft.setTextColor(ST77XX_RED); tft.println("! FALL !"); }
  else if (possibleFall) { tft.setTextColor(ST77XX_YELLOW); tft.println("CHECKING"); }
  else { tft.setTextColor(ST77XX_GREEN); tft.println("SAFE"); }

  tft.setTextSize(1);
  tft.setCursor(10, 88);
  if (fallDetected) { tft.setTextColor(ST77XX_RED); tft.println("EMERGENCY ALERT!"); }
  else if (mlxConnected && temperature > 60.0f) { tft.setTextColor(ST77XX_RED); tft.println("HIGH TEMP WARNING"); }
  else if (mqConnected && airQualityPPM > 1000.0f) { tft.setTextColor(ST77XX_RED); tft.println("AIR QUALITY HAZARD"); }
  else { tft.setTextColor(ST77XX_GREEN); tft.println("OVERALL: SAFE"); }
}

void showStartup()
{
  tft.fillScreen(ST77XX_BLACK);
  tft.drawRect(4, 4, 152, 120, ST77XX_YELLOW);

  tft.setTextColor(ST77XX_RED);
  tft.setTextSize(2);
  tft.setCursor(14, 24);
  tft.println("FIREFIGHTER");

  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(55, 50);
  tft.println("VEST");

  tft.setTextColor(ST77XX_CYAN);
  tft.setTextSize(1);
  tft.setCursor(50, 90);
  tft.println("ESP32");
}

// ============================================================
// SETUP
// ============================================================

void setup()
{
  Serial.begin(115200);
  delay(500);

  Serial.println("================================");
  Serial.println(" ESP32 FIREFIGHTER VEST");
  Serial.println("================================");

  // I2C buses
  Wire.begin(MPU_SDA, MPU_SCL);
  Wire1.begin(MLX_SDA, MLX_SCL);

  // SPI & TFT
  SPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);
  tft.initR(INITR_BLACKTAB);
  tft.setRotation(1);
  showStartup();
  Serial.println("TFT DISPLAY INITIALIZED");

  // MLX90614 on Wire1
  mlxConnected = mlx.begin(MLX90614_I2CADDR, &Wire1);
  Serial.println(mlxConnected ? "MLX90614 READY" : "MLX90614 NOT FOUND");

  // MPU6050
  initMPU6050();

  // HC-05 Bluetooth (UART1)
  Bluetooth.begin(9600, SERIAL_8N1, BT_RX, BT_TX);

  // DFPlayer Mini (UART2)
  DFSerial.begin(9600, SERIAL_8N1, DF_RX, DF_TX);
  delay(300);

  if (dfPlayer.begin(DFSerial, false, false))
  {
    dfPlayerReady = true;
    dfPlayer.volume(25);
    delay(200);
    dfPlayer.stop();
    Serial.println("DFPLAYER READY");
  }
  else
  {
    dfPlayerReady = false;
    Serial.println("DFPLAYER NOT FOUND");
  }

  // MQ-135 ADC setup
  analogReadResolution(12);
  analogSetPinAttenuation(MQ135_PIN, ADC_11db);

  readTemperature();
  readAirQuality();
  readMPU6050();

  delay(2000);
  lastRadarSnapshot = millis() - RADAR_UPDATE_INTERVAL;
  Serial.println("ESP32 SYSTEM INITIALIZED");
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop()
{
  readRadarData();

  unsigned long now = millis();
  if (now - lastSensorRead >= SENSOR_INTERVAL)
  {
    lastSensorRead = now;
    readTemperature();
    readAirQuality();
    readMPU6050();
  }

  if (now - lastTelemetrySend >= TELEMETRY_INTERVAL)
  {
    lastTelemetrySend = now;
    sendTelemetryToPi();
  }

  if (now - lastRadarSnapshot >= RADAR_UPDATE_INTERVAL)
  {
    lastRadarSnapshot = now;
    updateRadarSnapshot();
  }

  processRadarAudio();
  processWarningAudio();

  if (now - lastDisplayPage >= DISPLAY_PAGE_TIME)
  {
    lastDisplayPage = now;
    currentPage = (currentPage + 1) % 4;

    if (currentPage == 0) showHumanPage();
    else if (currentPage == 1) showMotionPage();
    else if (currentPage == 2) showEnvironmentPage();
    else if (currentPage == 3) showStatusPage();
  }

  if (now - lastBluetooth >= BLUETOOTH_INTERVAL)
  {
    lastBluetooth = now;

    Bluetooth.print("HUMAN:");
    Bluetooth.print(humanDetected ? "YES" : "NO");
    Bluetooth.print(",COUNT:");
    Bluetooth.print(humanCount);
    Bluetooth.print(",DIST:");
    Bluetooth.print(distance, 2);
    Bluetooth.print(",ANGLE:");
    Bluetooth.print(angle, 2);
    Bluetooth.print(",VELOCITY:");
    Bluetooth.print(velocity, 2);
    Bluetooth.print(",TEMP:");
    Bluetooth.print(mlxConnected ? temperature : -999.0f, 1);
    Bluetooth.print(",AIR_PPM:");
    Bluetooth.print((int)roundf(displayAirPPM > 0 ? displayAirPPM : mq135Raw));
    Bluetooth.print(",AIR_STATUS:");
    Bluetooth.print(displayAirWarning ? "WARNING" : "NORMAL");
    Bluetooth.print(",FALL:");
    if (!mpuConnected) Bluetooth.print("NO_DATA");
    else Bluetooth.print(fallDetected ? "DETECTED" : "NO_FALL");
    Bluetooth.print(",PITCH:");
    Bluetooth.print(pitch, 1);
    Bluetooth.print(",ROLL:");
    Bluetooth.print(roll, 1);
    Bluetooth.print(",IMPACT:");
    Bluetooth.println(impactMagnitude, 2);
  }
}