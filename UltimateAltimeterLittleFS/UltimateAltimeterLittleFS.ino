/*
 * File: UltimateAltimeterLittleFS0.8.ino
 * Description: Main firmware for Adafruit Feather ESP32-S3 TFT model rocketry altimeter.
 *              Measures barometric altitude, IMU acceleration, records flight data to LittleFS,
 *              and renders flight curves on onboard ST7789 TFT display.
 *              Accelerometer calibration (command j, see accelcal.h): the board is put on
 *              its 6 faces, the offsets and gains of the QMI8658 are saved in the ESP32
 *              Preferences and the corrected values are displayed, logged and sent in the
 *              telemetry (still in g x 1000).
 *              Version 0.8: gyroscope at +/-1024 dps integrated in the recording loop into
 *              the attitude of the rocket (attitude.h: started from the pad tilt, bias
 *              measured on the pad); each logged sample stores the body rates and the
 *              attitude quaternion, dumped after the accelerations (dps x 10, x 10000).
 *              Binary flight files (logger.h): the JSON document of 4 KB of the previous
 *              versions only kept about 30 samples of a flight.
 * Author: Boris du Reau
 * Copyright (c) 2012-2026 Boris du Reau
 */

#include <SPI.h>
#include <TFT_eSPI.h>
#include <Button2.h>
#include <TFT_eWidget.h>
#include <driver/rtc_io.h>
#include <Wire.h>
#include <EnvironmentCalculations.h>
#include "SensorQMI8658.hpp"
#include "accelcal.h"
#include "attitude.h"

#include <BMP280.h>
#include "kalman.h"
#include "logger.h"
#include "images/bear_altimeters128x128.h"

#define MAJOR_VERSION 0
#define MINOR_VERSION 8
#define BOARD_FIRMWARE "UltimateAltimeter"
#include <Preferences.h>
#include <WiFi.h>

// Comment out if you do not want to use sleep mode
#define USE_SLEEP_MODE
//#define DEBUG

struct bmpValues {
  float pressure;
  float temperature;
  float altitude;
};

BMP280 bmp280;

#ifndef SENSOR_SDA
#define SENSOR_SDA  42
#endif

#ifndef SENSOR_SCL
#define SENSOR_SCL  41
#endif

logger flightLogger;

#define STATUS_HEIGHT_BAR 10

// Built-in button GPIO - adjust for board configuration
#define BUTTON_GPIO GPIO_NUM_0

Button2 btn(BUTTON_GPIO);

TFT_eSPI tft = TFT_eSPI();
GraphWidget gr = GraphWidget(&tft);

// Flight curves rendered on TFT using GraphWidget instances
TraceWidget trAltitude    = TraceWidget(&gr);
TraceWidget trTemperature = TraceWidget(&gr);
TraceWidget trPressure    = TraceWidget(&gr);
TraceWidget trAccelX      = TraceWidget(&gr);
TraceWidget trAccelY      = TraceWidget(&gr);
TraceWidget trAccelZ      = TraceWidget(&gr);
TraceWidget trHumidity    = TraceWidget(&gr);

bool inGraph = false;

// Ground level altitude reference (meters)
long initialAltitude;

// Stop recording timeout (120 seconds maximum after liftoff)
long recordingTimeOut = 120 * 1000;
boolean canRecord = true;
boolean exitRecording = false;

long liftoffAltitude = 20;
long lastAltitude;
long currAltitude;
long diplayedFlightNbr = 0;
long currentCurveType = 0;
long apogeeAltitude;

// Consecutive decreasing readings required to confirm apogee detection
unsigned long measures = 5;
boolean liftOff = false;
unsigned long initialTime = 0;

// Telemetry streaming flags
boolean telemetryEnable = false;
long lastTelemetry = 0;

SensorQMI8658 qmi;
IMUdata acc;
IMUdata gyr;

Kalman KalmanAltitude;

int onoroff = 2;

// Function declarations
bmpValues ReadAltitude();
void drawFlightNbr(int flightNbr, int curveType);
void drawAxesXY(float minX, float maxX, float minY, float maxY, int flightNbr, char *curveName);
long roundUp(float val);
float round2dec(float var);
void recordAltitude();
void SendTelemetry(long sampleTime, int freq);
void interpretCommandBuffer(char *commandbuffer);
void printAltiConfig(char *altiName);
unsigned int msgChk(char *buffer, long length);

/*
 * Direct TFT bitmap renderer callback.
 */
bool tft_output(int16_t x, int16_t y, uint16_t w, uint16_t h, uint16_t* bitmap)
{
  if (y >= tft.height()) return 0;
  tft.pushImage(x, y, w, h, bitmap);
  return 1;
}

/*
 * Configures button click and long-press event handlers.
 */
void button_init()
{
  btn.setClickHandler([](Button2 & b) {
    if (inGraph) {
      long lastFlightNbr = flightLogger.getLastFlightNbr();
      currentCurveType++;

      if ((lastFlightNbr > diplayedFlightNbr) && (currentCurveType > 4)) {
        diplayedFlightNbr++;
        currentCurveType = 0;
      } else {
        if (lastFlightNbr >= 1) {
          if (currentCurveType > 4) {
            diplayedFlightNbr = 1;
            currentCurveType = 0;
          }
        }
      }
#ifdef DEBUG
      Serial.print("Flight:");
      Serial.println(diplayedFlightNbr);
      Serial.print("type:");
      Serial.println(currentCurveType);
#endif
      drawFlightNbr(diplayedFlightNbr, currentCurveType);
    }
  });

  btn.setLongClickHandler([](Button2 & b) {
    unsigned int time = b.wasPressedFor();

    // Medium press: enter/exit flight curve graphing view
    if (time >= 1000 && time < 3000) {
      if (!inGraph) {
        long lastFlightNbr = flightLogger.getLastFlightNbr();
#ifdef DEBUG
        Serial.print("lastFlightNbr:");
        Serial.println(lastFlightNbr);
#endif
        if (lastFlightNbr >= 1) {
          inGraph = true;
          diplayedFlightNbr = 1;
          drawFlightNbr(diplayedFlightNbr, currentCurveType);
        }
      } else {
        inGraph = false;
        tft.init();
        tft.fillScreen(TFT_BLACK);
        gr.createGraph(200, 100, tft.color565(5, 5, 5));
        gr.setGraphScale(0.0, 100.0, 0, 50.0);
      }
    }

    // Long press (> 10s): erase all stored flights
    if (time >= 10000) {
      inGraph = false;
      tft.init();
      tft.fillScreen(TFT_BLACK);
      gr.createGraph(200, 100, tft.color565(5, 5, 5));
      gr.setGraphScale(0.0, 100.0, 0, 50.0);
      Serial.println("Erasing flights!!!");
      flightLogger.clearFlightList();
    }
  });
}

void button_loop()
{
  btn.loop();
}

void setup() {
  Wire.begin();
  Serial.begin(38400);
  Serial.println(F("Starting"));

  if (!flightLogger.initFileSystem()) {
    Serial.println(F("Failed to initialize file system"));
  } else {
    Serial.println(F("initFileSystem Ok"));
  }

  WiFi.mode(WIFI_OFF);
  flightLogger.initFlight();

  // Enable TFT backlight
  pinMode(TFT_BACKLITE, OUTPUT);
  digitalWrite(TFT_BACKLITE, HIGH);

  // Enable TFT and I2C power rail
  pinMode(TFT_I2C_POWER, OUTPUT);
  digitalWrite(TFT_I2C_POWER, HIGH);
  delay(10);

#ifdef USE_SLEEP_MODE
  Preferences preferences;
  preferences.begin("alti", false);
  onoroff = preferences.getUInt("onoroff", 0);
  if (onoroff == 0) {
    preferences.putUInt("onoroff", 1);
    preferences.end();
  } else {
    preferences.putUInt("onoroff", 0);
    preferences.end();

    // Disable IMU sensors before entering deep sleep
    qmi.disableGyroscope();
    qmi.disableAccelerometer();

    pinMode(TFT_BACKLITE, OUTPUT);
    pinMode(TFT_I2C_POWER, OUTPUT);
    pinMode(4, OUTPUT);
    digitalWrite(TFT_BACKLITE, LOW);
    digitalWrite(TFT_I2C_POWER, LOW);
    pinMode(NEOPIXEL_POWER, OUTPUT);
    pinMode(41, OUTPUT);
    pinMode(42, OUTPUT);
    pinMode(26, OUTPUT);
    pinMode(7, OUTPUT);
    delay(100);
    digitalWrite(4, LOW);

    digitalWrite(TFT_BACKLITE, LOW);
    digitalWrite(TFT_I2C_POWER, LOW);
    digitalWrite(NEOPIXEL_POWER, LOW);

    // Keep pull-up states for external I2C bus and SPI CS lines
    digitalWrite(41, HIGH);
    digitalWrite(42, HIGH);
    digitalWrite(26, HIGH);
    digitalWrite(7, HIGH);
    delay(10);

    gpio_deep_sleep_hold_en();
    gpio_hold_en((gpio_num_t)TFT_BACKLITE);
    gpio_hold_en((gpio_num_t)TFT_I2C_POWER);
    gpio_hold_en((gpio_num_t)NEOPIXEL_POWER);
    gpio_hold_en((gpio_num_t)41);
    gpio_hold_en((gpio_num_t)42);
    gpio_hold_en((gpio_num_t)26);
    gpio_hold_en((gpio_num_t)7);
    delay(2000);
    esp_deep_sleep_start();
  }
#endif

  tft.init();
  tft.fillScreen(TFT_BLACK);
  tft.setSwapBytes(true);

  // Splash screen presentation
  tft.pushImage(6, 0, 128, 128, bear_altimeters128x128);
  tft.drawString("Ultimate Altimeter", 6, 135);
  tft.drawString("ver 1.0", 6, 145);
  tft.drawString("Copyright", 6, 155);
  tft.drawString("Boris du Reau", 6, 165);
  tft.drawString("2012-2026", 6, 175);
  tft.drawString("Initializing....", 6, 185);

  bmp280.begin();

  // Warm-up cycles to settle the Kalman filter estimate
  for (int i = 0; i < 50; i++) {
    ReadAltitude();
  }

  // Calculate baseline launchpad ground elevation
  float sum = 0;
  for (int i = 0; i < 10; i++) {
    sum += ReadAltitude().altitude;
    delay(50);
  }
  initialAltitude = (long)(sum / 10.0f);
  button_init();

  // Initialize QMI8658 6-axis IMU
  while (!qmi.begin(Wire, QMI8658_L_SLAVE_ADDRESS, SENSOR_SDA, SENSOR_SCL)) {
    tft.drawString("qmi error", 6, 195);
    delay(500);
  }
  delay(1000);

  tft.setRotation(1);
  tft.fillScreen(TFT_BLACK);
  tft.drawString("altitude", 6, 0);

  gr.createGraph(200, 100, tft.color565(5, 5, 5));
  gr.setGraphScale(0.0, 100.0, 0, 50.0);

  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.fillScreen(TFT_BLACK);
  tft.setSwapBytes(true);
  tft.setTextFont(2);

  // Configure IMU ranges and output data rate
  qmi.configAccelerometer(SensorQMI8658::ACC_RANGE_4G,
                          SensorQMI8658::ACC_ODR_1000Hz,
                          SensorQMI8658::LPF_MODE_0);

  // +/-1024 dps (the former +/-64 dps saturated with any roll of a rocket)
  attitudeConfigGyro();

  qmi.enableGyroscope();
  qmi.enableAccelerometer();

  // offsets and gains measured by the calibration (command j), if any
  accelCalLoad();
  Serial.println(accelCalibrated ? F("Accelerometer calibrated") : F("Accelerometer not calibrated (command j)"));
}

void loop() {
  char readVal = ' ';
  int i = 0;
  char commandbuffer[100];

  while (readVal != ';') {
    button_loop();

    bmpValues currentBmp = ReadAltitude();
    currAltitude = (long)currentBmp.altitude - initialAltitude;

    if (liftOff) {
      SendTelemetry(millis() - initialTime, 200);
    }

    if (!(currAltitude > liftoffAltitude)) {
      // Pad tilt, gyroscope bias, and attitude integrated since the last still instant
      attitudePadUpdate();
      if (!inGraph) {
        SendTelemetry(0, 500);
        tft.setCursor(0, STATUS_HEIGHT_BAR);
        char Altitude[40];

        snprintf(Altitude, sizeof(Altitude), "Altitude = %ld meters    ", currAltitude);
        tft.setCursor(0, STATUS_HEIGHT_BAR);
        tft.println("                                     ");
        tft.println(Altitude);

        char temp[25];
        // calibrated acceleration; SensorLib gives g (the former "m/s" label was wrong)
        if (accelReadCorrected(acc.x, acc.y, acc.z)) {
          snprintf(temp, sizeof(temp), "x=%3.2f g  ", (float)acc.x);
          tft.println("");
          tft.println(temp);
          snprintf(temp, sizeof(temp), "y=%3.2f g  ", (float)acc.y);
          tft.println(temp);
          snprintf(temp, sizeof(temp), "z=%3.2f g  ", (float)acc.z);
          tft.println(temp);
        }
      }

      while (Serial.available()) {
        readVal = Serial.read();
        if (readVal != ';') {
          if (readVal != '\n' && i < (int)sizeof(commandbuffer) - 1) {
            commandbuffer[i++] = readVal;
          }
        } else {
          commandbuffer[i] = '\0';
          break;
        }
      }
    } else {
      recordAltitude();
    }
  }

  interpretCommandBuffer(commandbuffer);
}

/*
 * Reads raw sensor measurements and passes barometric altitude to Kalman filter.
 */
bmpValues ReadAltitude() {
  bmpValues values;
  uint32_t pressure = bmp280.getPressure();
  float temperature = bmp280.getTemperature();
  values.pressure = pressure;
  values.temperature = temperature;
  values.altitude = KalmanAltitude.KalmanCalc(bmp280.calAltitude(pressure, 1013.0));
  return values;
}

/*
 * Draws graph frame, scaling axes, grids, and units.
 */
void drawAxesXY(float minX, float maxX, float minY, float maxY, int flightNbr, char *curveName) {
  tft.fillScreen(TFT_BLACK);

  gr.setGraphScale(minX, maxX, minY, maxY);
  gr.setGraphGrid(0.0, maxX / 5.0f, 0.0, maxY / 5.0f, TFT_BLUE);
  gr.drawGraph(30, 10);

  tft.setTextDatum(TC_DATUM);
  tft.drawNumber(minX, gr.getPointX(minX), gr.getPointY(0) + 3);

  if (maxX < 1000) {
    tft.drawNumber(maxX / 2, gr.getPointX(maxX / 2), gr.getPointY(0) + 3);
    tft.drawNumber(maxX, gr.getPointX(maxX), gr.getPointY(0) + 3);
    tft.drawString("time(ms)", gr.getPointX(maxX / 4), gr.getPointY(0) + 3);
  } else {
    char temp[16];
    snprintf(temp, sizeof(temp), "%3.1f", maxX / 2000.0f);
    tft.drawString(temp, gr.getPointX(maxX / 2), gr.getPointY(0) + 3);
    snprintf(temp, sizeof(temp), "%3.1f", maxX / 1000.0f);
    tft.drawString(temp, gr.getPointX(maxX) - 10, gr.getPointY(0) + 3);
    tft.drawString("time (s)", gr.getPointX(maxX / 4), gr.getPointY(0) + 3);
  }

  char flight[20];
  snprintf(flight, sizeof(flight), "Flight %d  ", flightNbr);
  tft.drawString(flight, gr.getPointX(maxX) - 10, gr.getPointY(maxY));
  tft.drawString(curveName, gr.getPointX(maxX / 3), gr.getPointY(maxY));

  tft.setTextDatum(MR_DATUM);
  if (maxY < 1000) {
    tft.drawNumber(maxY, gr.getPointX(0.0), gr.getPointY(maxY));
  } else {
    tft.drawNumber(round2dec(maxY / 1000.0f), gr.getPointX(0.0), gr.getPointY(maxY));
  }
}

long roundUp(float val) {
  long ret = (long)val;
  if (val > (float)ret) {
    return ret + 1;
  }
  return ret;
}

float round2dec(float var) {
  float value = (int)(var * 100.0f + 0.5f);
  return value / 100.0f;
}

/*
 * Plots selected flight curve (Altitude, Accelerations, Pressure, Temperature) on screen.
 */
void drawFlightNbr(int flightNbr, int curveType) {
  if (flightLogger.readFlight(flightNbr)) {
    FlightDataStruct* currentFlight = flightLogger.getFlightData();
    flightLogger.getFlightMinAndMax(flightNbr);

    // Altitude curve
    if (curveType == 0) {
      trAltitude.startTrace(TFT_GREEN);
      if ((float)flightLogger.getMaxAltitude() < 1000) {
        drawAxesXY(0.0, flightLogger.getFlightDuration(), 0, (float)flightLogger.getMaxAltitude(), flightNbr, (char*)"Altitude (meters)");
      } else {
        drawAxesXY(0.0, flightLogger.getFlightDuration(), 0, (float)flightLogger.getMaxAltitude(), flightNbr, (char*)"Altitude (km)");
      }
    }
    // Acceleration curves (X, Y, Z)
    else if (curveType == 1) {
      trAccelX.startTrace(TFT_RED);
      trAccelY.startTrace(TFT_PURPLE);
      trAccelZ.startTrace(TFT_YELLOW);

      float maxAccel = 0.0f;
      if (flightLogger.getMaxAccelX() > maxAccel) maxAccel = flightLogger.getMaxAccelX();
      if (flightLogger.getMaxAccelY() > maxAccel) maxAccel = flightLogger.getMaxAccelY();
      if (flightLogger.getMaxAccelZ() > maxAccel) maxAccel = flightLogger.getMaxAccelZ();

      drawAxesXY(0.0, flightLogger.getFlightDuration(), 0, (float)roundUp(maxAccel), flightNbr, (char*)"Accel X,Y,Z (m/s)");
    }
    // Pressure curve
    else if (curveType == 2) {
      trPressure.startTrace(TFT_GREY);
      drawAxesXY(0.0, flightLogger.getFlightDuration(), 0, (float)roundUp(flightLogger.getMaxPressure()), flightNbr, (char*)"Pressure (mBar)");
    }
    // Temperature curve
    else if (curveType == 3) {
      trTemperature.startTrace(TFT_BROWN);
      drawAxesXY(0.0, flightLogger.getFlightDuration(), 0, (float)roundUp(flightLogger.getMaxTemperature()), flightNbr, (char*)"Temp (°C)");
    }

    unsigned long currentTime = 0;
    for (long i = 0; i < flightLogger.getFlightSize(); i++) {
      currentTime += currentFlight[i].diffTime;

      if (curveType == 0) {
        trAltitude.addPoint(currentTime, currentFlight[i].altitude);
      } else if (curveType == 1) {
        trAccelX.addPoint(currentTime, currentFlight[i].accelX);
        trAccelY.addPoint(currentTime, currentFlight[i].accelY);
        trAccelZ.addPoint(currentTime, currentFlight[i].accelZ);
      } else if (curveType == 2) {
        trPressure.addPoint(currentTime, currentFlight[i].pressure);
      } else if (curveType == 3) {
        trTemperature.addPoint(currentTime, currentFlight[i].temperature);
      }
    }
  }
}

/*
 * Flight recording loop: logs sensor data continuously from liftoff to touchdown/timeout.
 */
void recordAltitude() {
  unsigned long timeToApogee = 0;
  exitRecording = false;
  lastAltitude = 0;

  while (!exitRecording) {
    attitudePadUpdate();
    bmpValues currentBmp = ReadAltitude();
    currAltitude = (long)currentBmp.altitude - initialAltitude;

    if ((currAltitude > liftoffAltitude) && !liftOff) {
      liftOff = true;
      // keep the attitude integrated since the real start, freeze the gyroscope bias
      attitudeStart();
      SendTelemetry(0, 200);
      initialTime = millis();

      if (canRecord) {
        flightLogger.initFlight();
      }
    }

    unsigned long prevTime = 0;

    while (liftOff) {
      unsigned long currentTime = millis() - initialTime;
      unsigned long diffTime;

      // the attitude is integrated between each slow operation of the loop
      attitudeUpdate();
      currentBmp = ReadAltitude();
      currAltitude = (long)currentBmp.altitude - initialAltitude;
      attitudeUpdate();

      SendTelemetry(currentTime, 200);
      attitudeUpdate();

      char Altitude[32];
      snprintf(Altitude, sizeof(Altitude), "Altitude = %ld meters    ", currAltitude);
      tft.setCursor(0, STATUS_HEIGHT_BAR);
      tft.println("Recording in progress .....");
      tft.println(Altitude);

      // Apogee detection logic
      if (currAltitude < lastAltitude) {
        if (measures > 0) {
          measures--;
          if (measures == 0) {
            apogeeAltitude = lastAltitude;
            timeToApogee = currentTime;
          }
        }
      } else {
        lastAltitude = currAltitude;
        measures = 5;
      }

      // calibrated acceleration (g)
      if (accelReadCorrected(acc.x, acc.y, acc.z)) {
        char temp[25];
        snprintf(temp, sizeof(temp), "x=%3.2f g  ", (float)acc.x);
        tft.println("");
        tft.println(temp);
        snprintf(temp, sizeof(temp), "y=%3.2f g  ", (float)acc.y);
        tft.println(temp);
        snprintf(temp, sizeof(temp), "z=%3.2f g  ", (float)acc.z);
        tft.println(temp);
      }
      attitudeUpdate();

      // Record sample at ~150 ms intervals
      if (canRecord && ((currentTime - prevTime) > 150)) {
        diffTime = currentTime - prevTime;
        prevTime = currentTime;

        flightLogger.setFlightTimeData(diffTime);
        flightLogger.setFlightAltitudeData(currAltitude);
        flightLogger.setFlightTemperatureData((long)currentBmp.temperature);
        flightLogger.setFlightPressureData((long)currentBmp.pressure);

        // calibrated acceleration (g), dumped as g x 1000
        if (accelReadCorrected(acc.x, acc.y, acc.z)) {
          flightLogger.setAccelX(acc.x);
          flightLogger.setAccelY(acc.y);
          flightLogger.setAccelZ(acc.z);
        }
        // body rates (dps) and attitude quaternion
        flightLogger.setGyro(attGyro[0], attGyro[1], attGyro[2]);
        flightLogger.setAttitude(attQ);
        flightLogger.addToCurrentFlight();
      }

      // Check termination conditions: landing or recording timeout
      if ((canRecord && (timeToApogee > 0) && (currAltitude < 10) && ((millis() - timeToApogee) > 2000)) ||
          (canRecord && ((millis() - initialTime) > recordingTimeOut))) {
        liftOff = false;
        flightLogger.writeFastFlight();
        exitRecording = true;
      }
    }
  }
}

/*
 * Interprets serial commands received from the host or Android console.
 */
void interpretCommandBuffer(char *commandbuffer) {
  if (commandbuffer[0] == 'a') {
    Serial.print(F("$start;\n"));
    for (int i = 0; i < flightLogger.getLastFlightNbr(); i++) {
      flightLogger.printFlightData(i);
    }
    Serial.print(F("$end;\n"));
  }
  else if (commandbuffer[0] == 'b') {
    Serial.print(F("$start;\n"));
    printAltiConfig((char *)"UltimateAltimeter");
    Serial.print(F("$end;\n"));
  }
  else if (commandbuffer[0] == 'c') {
    // Continuity toggle (placeholder)
  }
  else if (commandbuffer[0] == 'd') {
    // Reset config (placeholder)
  }
  else if (commandbuffer[0] == 'e') {
    Serial.println(F("Erase\n"));
    flightLogger.clearFlightList();
  }
  else if (commandbuffer[0] == 'h') {
    Serial.print(F("$OK;\n"));
  }
  // accelerometer calibration on the 6 faces of the board (see accelcal.h)
  // nothing else is answered: the progress and the result are text lines
  else if (commandbuffer[0] == 'j') {
    accelCalibrate();
  }
  else if (commandbuffer[0] == 'm') {
    Serial.print(F("$OK;\n"));
  }
  else if (commandbuffer[0] == 'n') {
    char flightData[32] = "";
    char temp[16] = "";

    Serial.print(F("$start;\n"));
    strcat(flightData, "nbrOfFlight,");
    snprintf(temp, sizeof(temp), "%d,", (int)flightLogger.getLastFlightNbr() + 1);
    strcat(flightData, temp);

    unsigned int chk = msgChk(flightData, strlen(flightData));
    snprintf(temp, sizeof(temp), "%u;\n", chk);
    strcat(flightData, temp);

    Serial.print("$");
    Serial.print(flightData);
    Serial.print(F("$end;\n"));
  }
  else if (commandbuffer[0] == 'q') {
    Serial.print(F("$OK;\n"));
  }
  else if (commandbuffer[0] == 'r') {
    char temp[8];
    strncpy(temp, &commandbuffer[1], sizeof(temp) - 1);
    temp[sizeof(temp) - 1] = '\0';

    if (atoi(temp) > -1) {
      Serial.print(F("$start;\n"));
      flightLogger.printFlightData(atoi(temp));
      Serial.print(F("$end;\n"));
    } else {
      Serial.println(F("not a valid flight"));
    }
  }
  else if (commandbuffer[0] == 'w') {
    recordAltitude();
  }
  else if (commandbuffer[0] == 'x') {
    flightLogger.deleteLastFlight();
  }
  else if (commandbuffer[0] == 'y') {
    if (commandbuffer[1] == '1') {
      Serial.print(F("Telemetry enabled\n"));
      telemetryEnable = true;
    } else {
      Serial.print(F("Telemetry disabled\n"));
      telemetryEnable = false;
    }
    Serial.print(F("$OK;\n"));
  }
  else if (commandbuffer[0] == 'z') {
    Serial.print(F("$OK;\n"));
  }
  else if (commandbuffer[0] == ' ') {
    Serial.print(F("$K0;\n"));
  }
  else {
    Serial.print(F("$UNKNOWN;"));
    Serial.println(commandbuffer[0]);
  }
}

unsigned int msgChk(char *buffer, long length) {
  unsigned int checksum = 0;
  for (long index = 0; index < length; index++) {
    checksum += (unsigned char)buffer[index];
  }
  return checksum % 256;
}

/*
 * Outputs full altimeter configuration string over Serial.
 */
void printAltiConfig(char *altiName) {
  char altiConfig[192] = "";
  char temp[32] = "";

  strcat(altiConfig, "alticonfig,");
  strcat(altiConfig, "0,0,0,0,0,0,0,"); // Default channel and beeper configs
  strcat(altiConfig, BOARD_FIRMWARE);
  strcat(altiConfig, ",");

  snprintf(temp, sizeof(temp), "%d,%d,", MAJOR_VERSION, MINOR_VERSION);
  strcat(altiConfig, temp);

  strcat(altiConfig, "0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,"); // Timing and threshold parameters
  snprintf(temp, sizeof(temp), "%s,", altiName);
  strcat(altiConfig, temp);

  unsigned int chk = msgChk(altiConfig, strlen(altiConfig));
  snprintf(temp, sizeof(temp), "%u;\n", chk);
  strcat(altiConfig, temp);

  Serial.print("$");
  Serial.print(altiConfig);
}

/*
 * Streams periodic telemetry frames over Serial.
 */
void SendTelemetry(long sampleTime, int freq) {
  char altiTelem[200] = "";
  char temp[24] = "";

  if (telemetryEnable && (millis() - lastTelemetry) > freq) {
    lastTelemetry = millis();
    int li = liftOff ? 1 : 0;
    int landed = (liftOff && currAltitude < 10) ? 1 : 0;

    bmpValues val1 = ReadAltitude();

    float ax = -1.0f, ay = -1.0f, az = -1.0f;
    // calibrated acceleration, sent in g x 1000
    if (accelReadCorrected(acc.x, acc.y, acc.z)) {
      ax = acc.x * 1000.0f;
      ay = acc.y * 1000.0f;
      az = acc.z * 1000.0f;
    }

    snprintf(altiTelem, sizeof(altiTelem),
             "telemetry,%ld,%d,-1,%ld,-1,-1,%d,%ld,-1,-1,-1,-1,-1,%d,-1,%ld,-1,%d,%d,%d,",
             currAltitude, li, apogeeAltitude, landed, sampleTime,
             (int)val1.temperature, flightLogger.getLastFlightNbr(),
             (int)ax, (int)ay, (int)az);

    unsigned int chk = msgChk(altiTelem, strlen(altiTelem));
    snprintf(temp, sizeof(temp), "%u;\n", chk);
    strcat(altiTelem, temp);

    Serial.print("$");
    Serial.print(altiTelem);
  }
}
