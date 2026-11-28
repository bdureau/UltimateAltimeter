/*
 * File: logger.h
 * Description: Flash storage and telemetry logging interface using LittleFS.
 *              Version 0.8: binary flight files "/flight<n>.dat" (the JSON document of 4 KB
 *              of the previous versions only kept about 30 samples), with the gyroscope
 *              rates and the attitude quaternion. The JSON flights of the previous
 *              versions ("/flight<n>.json") are still read and dumped.
 * Author: Boris du Reau
 * Copyright (c) 2012-2026 Boris du Reau
 */

#ifndef _LOGGER_H
#define _LOGGER_H

#include <ArduinoJson.h>
#include <LittleFS.h>

#define FORMAT_LITTLEFS_IF_FAILED true

struct FlightDataStruct {
  long diffTime;
  long altitude;
  long temperature;
  long pressure;
  float accelX;
  float accelY;
  float accelZ;
  float gyroX;    // body rates, dps (bias removed), version 0.8
  float gyroY;
  float gyroZ;
  float q0;       // attitude quaternion w, x, y, z (body -> world, Z up), version 0.8
  float q1;
  float q2;
  float q3;
};

struct FlightMinAndMaxStruct {
  long minAltitude;
  long maxAltitude;
  long minTemperature;
  long maxTemperature;
  long minPressure;
  long maxPressure;
  float minAccelX;
  float maxAccelX;
  float minAccelY;
  float maxAccelY;
  float minAccelZ;
  float maxAccelZ;
  long flightDuration;
};

class logger {
  public:
    logger();
    bool initFileSystem();
    bool clearFlightList();
    bool deleteLastFlight();
    long getLastFlightNbr();
    bool writeFlight(long flightNbr);
    bool writeFastFlight();
    bool readFlight(long flightNbr);
    bool addToCurrentFlight();
    bool initFlight();
    FlightDataStruct* getFlightData();
    void setFlightTimeData(long diffTime);
    void setFlightAltitudeData(long altitude);
    void setFlightPressureData(long pressure);
    void setFlightTemperatureData(long temperature);
    void setAccelX(float accelX);
    void setAccelY(float accelY);
    void setAccelZ(float accelZ);
    void setGyro(float x, float y, float z);
    void setAttitude(const float q[4]);
    // true if the loaded flight has the gyroscope and the attitude (version 0.8 files)
    bool hasAttitude();
    void getFlightMinAndMax(long flightNbr);
    long getMaxTemperature();
    long getMaxPressure();
    long getMinAltitude();
    long getMaxAltitude();
    float getMinAccelX();
    float getMaxAccelX();
    float getMinAccelY();
    float getMaxAccelY();
    float getMinAccelZ();
    float getMaxAccelZ();
    long getFlightDuration();
    long getFlightSize();
    void printFlightData(int flightNbr);

  private:
    FlightDataStruct* flightData;
    FlightDataStruct currentRecord;
    long dataPos;
    bool loadedHasAttitude;
    bool readJsonFlight(long flightNbr);
    unsigned int msgChk(char *buffer, long length);
    FlightMinAndMaxStruct _FlightMinAndMax;
};

#endif // _LOGGER_H
