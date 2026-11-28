/*
 * File: logger.cpp
 * Description: LittleFS-backed flight data logger. Binary flight files since version 0.8
 *              (see logger.h), JSON flights of the previous versions still readable.
 * Author: Boris du Reau
 * Copyright (c) 2012-2026 Boris du Reau
 */

#include "logger.h"

// Header of the binary flight files
#define FLIGHT_FILE_MAGIC 0x38464155UL   // "UAF8"
struct FlightFileHeader {
  uint32_t magic;
  uint16_t recordSize;     // sizeof(FlightDataStruct) when the file was written
  uint16_t reserved;
  uint32_t count;          // number of records
};

logger::logger() {
  flightData = nullptr;
  dataPos = 0;
  loadedHasAttitude = false;
  memset(&currentRecord, 0, sizeof(currentRecord));
  currentRecord.q0 = 1;
}

/*
 * Mounts LittleFS filesystem, formatting if initial mount fails.
 */
bool logger::initFileSystem() {
  if (!LittleFS.begin(false)) {
#ifdef DEBUG
    Serial.println("LITTLEFS Mount failed");
    Serial.println("Did not find filesystem; starting format");
#endif
    if (!LittleFS.begin(true)) {
#ifdef DEBUG
      Serial.println("LITTLEFS mount failed");
      Serial.println("Formatting not possible");
#endif
      return false;
    } else {
      Serial.println("Formatting");
    }
  }
  return true;
}

/*
 * Deletes all recorded flight files stored in the LittleFS root directory.
 */
bool logger::clearFlightList() {
#ifdef DEBUG
  Serial.println(F("Clearing all flights..."));
#endif
  File root = LittleFS.open("/");
  if (!root || !root.isDirectory()) {
#ifdef DEBUG
    Serial.println(F("Failed to open the root directory"));
#endif
    return false;
  }

  File file = root.openNextFile();
  while (file) {
    char fileName[32];
    snprintf(fileName, sizeof(fileName), "/%s", file.name());
    file.close();
    LittleFS.remove(fileName);
    file = root.openNextFile();
  }
#ifdef DEBUG
  Serial.println(F("All files cleared."));
#endif
  return true;
}

/*
 * Deletes the most recent flight JSON file.
 */
bool logger::deleteLastFlight() {
  long nbr = getLastFlightNbr();
  char fileName[32];
  snprintf(fileName, sizeof(fileName), "/flight%ld.dat", nbr);
  bool removed = LittleFS.remove(fileName);
  snprintf(fileName, sizeof(fileName), "/flight%ld.json", nbr);
  removed = LittleFS.remove(fileName) || removed;
  return removed;
}

/*
 * Scans LittleFS for files matching flight<number>.dat (0.8) or flight<number>.json
 * (previous versions) and returns the highest index found.
 */
long logger::getLastFlightNbr() {
  long maxFlightNumber = 0;

  File root = LittleFS.open("/");
  if (!root || !root.isDirectory()) {
    return maxFlightNumber;
  }

  File file = root.openNextFile();
  while (file) {
    String fileName = file.name();

    bool isJson = fileName.endsWith(".json"), isDat = fileName.endsWith(".dat");
    if (fileName.startsWith("flight") && (isJson || isDat)) {
      String numberPart = fileName.substring(6, fileName.length() - (isJson ? 5 : 4));
      int flightNumber = numberPart.toInt();
      if (flightNumber > maxFlightNumber) {
        maxFlightNumber = flightNumber;
      }
    }
    file = root.openNextFile();
  }

  return maxFlightNumber;
}

/*
 * Writes the in-memory flight record to the next sequential flight file.
 */
bool logger::writeFastFlight() {
  return writeFlight(getLastFlightNbr() + 1);
}

/*
 * Writes the flight records to LittleFS: binary file "/flight<n>.dat", a header then the
 * records as they are in memory. (Version 0.7 serialized the flight in a JSON document of
 * 4 KB, which only kept about 30 samples of a flight.)
 */
bool logger::writeFlight(long flightNbr) {
  char flightName[32];
  snprintf(flightName, sizeof(flightName), "/flight%ld.dat", flightNbr);

  File file = LittleFS.open(flightName, "w");
  if (!file) return false;
  FlightFileHeader header;
  header.magic = FLIGHT_FILE_MAGIC;
  header.recordSize = sizeof(FlightDataStruct);
  header.reserved = 0;
  header.count = dataPos;
  bool ok = file.write((const uint8_t*)&header, sizeof(header)) == sizeof(header);
  if (ok && dataPos > 0) {
    size_t bytes = sizeof(FlightDataStruct) * dataPos;
    ok = file.write((const uint8_t*)flightData, bytes) == bytes;
  }
  file.close();
  return ok;
}

/*
 * Reads a flight into dynamic memory: binary file of version 0.8, or JSON file of the
 * previous versions.
 */
bool logger::readFlight(long flightNbr) {
  char flightName[32];
  snprintf(flightName, sizeof(flightName), "/flight%ld.dat", flightNbr);

  File file = LittleFS.open(flightName, "r");
  if (!file) return readJsonFlight(flightNbr);

  FlightFileHeader header;
  if (file.read((uint8_t*)&header, sizeof(header)) != sizeof(header) ||
      header.magic != FLIGHT_FILE_MAGIC || header.recordSize != sizeof(FlightDataStruct) ||
      file.size() < sizeof(header) + (size_t)header.count * sizeof(FlightDataStruct)) {
    file.close();
    return false;
  }
  if (flightData != nullptr) {
    free(flightData);
    flightData = nullptr;
  }
  dataPos = 0;
  if (header.count > 0) {
    flightData = (FlightDataStruct*)malloc(sizeof(FlightDataStruct) * header.count);
    if (!flightData) {
      file.close();
      return false;
    }
    size_t bytes = sizeof(FlightDataStruct) * header.count;
    if (file.read((uint8_t*)flightData, bytes) != bytes) {
      file.close();
      return false;
    }
  }
  file.close();
  dataPos = header.count;
  loadedHasAttitude = true;
  return true;
}

/*
 * Reads a JSON flight of the previous versions. The document is sized from the file (the
 * former fixed 4 KB document could not hold a whole flight). No gyroscope in these files.
 */
bool logger::readJsonFlight(long flightNbr) {
  char flightName[32];
  snprintf(flightName, sizeof(flightName), "/flight%ld.json", flightNbr);

  File file = LittleFS.open(flightName, "r");
  if (!file) return false;

  DynamicJsonDocument doc(file.size() * 2 + 4096);
  DeserializationError err = deserializeJson(doc, file);
  file.close();
  if (err) return false;

  JsonObject flight = doc[flightName];
  if (flight.isNull()) return false;

  if (flightData != nullptr) {
    free(flightData);
    flightData = nullptr;
  }
  dataPos = 0;
  long size = flight.size();
  flightData = (FlightDataStruct*)malloc(sizeof(FlightDataStruct) * (size > 0 ? size : 1));
  if (!flightData) return false;

  long index = 0;
  for (JsonPair pair : flight) {
    JsonObject record = pair.value().as<JsonObject>();
    memset(&flightData[index], 0, sizeof(FlightDataStruct));
    flightData[index].diffTime    = record["diffTime"];
    flightData[index].altitude    = record["altitude"];
    flightData[index].accelX      = record["accelX"];
    flightData[index].accelY      = record["accelY"];
    flightData[index].accelZ      = record["accelZ"];
    flightData[index].pressure    = record["pressure"];
    flightData[index].temperature = record["temperature"];
    flightData[index].q0          = 1;
    index++;
  }
  dataPos = index;
  loadedHasAttitude = false;
  return true;
}

bool logger::hasAttitude() {
  return loadedHasAttitude;
}

/*
 * Appends current record struct to dynamically reallocated array.
 */
bool logger::addToCurrentFlight() {
  FlightDataStruct* newFlightData = (FlightDataStruct*)realloc(flightData, (dataPos + 1) * sizeof(FlightDataStruct));
  if (!newFlightData) return false;

  flightData = newFlightData;
  flightData[dataPos] = currentRecord;
  dataPos++;
  return true;
}

/*
 * Clears current flight records from RAM.
 */
bool logger::initFlight() {
  if (flightData != nullptr) {
    free(flightData);
    flightData = nullptr;
  }
  dataPos = 0;
  loadedHasAttitude = true;
  return true;
}

FlightDataStruct* logger::getFlightData() {
  return flightData;
}

void logger::setFlightTimeData(long diffTime) {
  currentRecord.diffTime = diffTime;
}

void logger::setFlightAltitudeData(long altitude) {
  currentRecord.altitude = altitude;
}

void logger::setFlightPressureData(long pressure) {
  currentRecord.pressure = pressure;
}

void logger::setFlightTemperatureData(long temperature) {
  currentRecord.temperature = temperature;
}

void logger::setAccelX(float accelX) {
  currentRecord.accelX = accelX;
}

void logger::setAccelY(float accelY) {
  currentRecord.accelY = accelY;
}

void logger::setAccelZ(float accelZ) {
  currentRecord.accelZ = accelZ;
}

void logger::setGyro(float x, float y, float z) {
  currentRecord.gyroX = x;
  currentRecord.gyroY = y;
  currentRecord.gyroZ = z;
}

void logger::setAttitude(const float q[4]) {
  currentRecord.q0 = q[0];
  currentRecord.q1 = q[1];
  currentRecord.q2 = q[2];
  currentRecord.q3 = q[3];
}

long logger::getFlightSize() {
  return dataPos;
}

/*
 * Computes min, max, and duration statistics for a given flight index.
 */
void logger::getFlightMinAndMax(long flightNbr) {
  _FlightMinAndMax = {0};

  if (readFlight(flightNbr) && dataPos > 0) {
    _FlightMinAndMax.minAltitude    = flightData[0].altitude;
    _FlightMinAndMax.maxAltitude    = flightData[0].altitude;
    _FlightMinAndMax.minTemperature = flightData[0].temperature;
    _FlightMinAndMax.maxTemperature = flightData[0].temperature;
    _FlightMinAndMax.minPressure    = flightData[0].pressure;
    _FlightMinAndMax.maxPressure    = flightData[0].pressure;
    _FlightMinAndMax.minAccelX      = flightData[0].accelX;
    _FlightMinAndMax.maxAccelX      = flightData[0].accelX;
    _FlightMinAndMax.minAccelY      = flightData[0].accelY;
    _FlightMinAndMax.maxAccelY      = flightData[0].accelY;
    _FlightMinAndMax.minAccelZ      = flightData[0].accelZ;
    _FlightMinAndMax.maxAccelZ      = flightData[0].accelZ;

    for (long i = 0; i < dataPos; i++) {
      _FlightMinAndMax.flightDuration += flightData[i].diffTime;

      if (flightData[i].altitude < _FlightMinAndMax.minAltitude)
        _FlightMinAndMax.minAltitude = flightData[i].altitude;
      if (flightData[i].altitude > _FlightMinAndMax.maxAltitude)
        _FlightMinAndMax.maxAltitude = flightData[i].altitude;

      if (flightData[i].temperature < _FlightMinAndMax.minTemperature)
        _FlightMinAndMax.minTemperature = flightData[i].temperature;
      if (flightData[i].temperature > _FlightMinAndMax.maxTemperature)
        _FlightMinAndMax.maxTemperature = flightData[i].temperature;

      if (flightData[i].pressure < _FlightMinAndMax.minPressure)
        _FlightMinAndMax.minPressure = flightData[i].pressure;
      if (flightData[i].pressure > _FlightMinAndMax.maxPressure)
        _FlightMinAndMax.maxPressure = flightData[i].pressure;

      if (flightData[i].accelX < _FlightMinAndMax.minAccelX)
        _FlightMinAndMax.minAccelX = flightData[i].accelX;
      if (flightData[i].accelX > _FlightMinAndMax.maxAccelX)
        _FlightMinAndMax.maxAccelX = flightData[i].accelX;

      if (flightData[i].accelY < _FlightMinAndMax.minAccelY)
        _FlightMinAndMax.minAccelY = flightData[i].accelY;
      if (flightData[i].accelY > _FlightMinAndMax.maxAccelY)
        _FlightMinAndMax.maxAccelY = flightData[i].accelY;

      if (flightData[i].accelZ < _FlightMinAndMax.minAccelZ)
        _FlightMinAndMax.minAccelZ = flightData[i].accelZ;
      if (flightData[i].accelZ > _FlightMinAndMax.maxAccelZ)
        _FlightMinAndMax.maxAccelZ = flightData[i].accelZ;
    }
  }
}

long logger::getFlightDuration()    { return _FlightMinAndMax.flightDuration; }
long logger::getMinAltitude()       { return _FlightMinAndMax.minAltitude; }
long logger::getMaxAltitude()       { return _FlightMinAndMax.maxAltitude; }
long logger::getMaxTemperature()    { return _FlightMinAndMax.maxTemperature; }
long logger::getMaxPressure()       { return _FlightMinAndMax.maxPressure; }
float logger::getMaxAccelX()        { return _FlightMinAndMax.maxAccelX; }
float logger::getMinAccelX()        { return _FlightMinAndMax.minAccelX; }
float logger::getMinAccelY()        { return _FlightMinAndMax.minAccelY; }
float logger::getMaxAccelY()        { return _FlightMinAndMax.maxAccelY; }
float logger::getMinAccelZ()        { return _FlightMinAndMax.minAccelZ; }
float logger::getMaxAccelZ()        { return _FlightMinAndMax.maxAccelZ; }

/*
 * Transmits recorded flight data points over Serial with checksum validation.
 */
void logger::printFlightData(int flightNbr) {
  unsigned long currentTime = 0;

  if (readFlight(flightNbr)) {
    for (long i = 0; i < dataPos; i++) {
      char flightDt[220] = "";
      char temp[96] = "";
      currentTime += flightData[i].diffTime;

      snprintf(flightDt, sizeof(flightDt), "data,%d,%lu,%ld,%ld,%ld,%d,%d,%d,",
               flightNbr - 1,
               currentTime,
               flightData[i].altitude,
               flightData[i].temperature,
               flightData[i].pressure,
               (int)(flightData[i].accelX * 1000),
               (int)(flightData[i].accelY * 1000),
               (int)(flightData[i].accelZ * 1000));
      // Version 0.8: body rates (dps x 10) and attitude quaternion (x 10000)
      if (loadedHasAttitude) {
        snprintf(temp, sizeof(temp), "%d,%d,%d,%d,%d,%d,%d,",
                 (int)(flightData[i].gyroX * 10),
                 (int)(flightData[i].gyroY * 10),
                 (int)(flightData[i].gyroZ * 10),
                 (int)(flightData[i].q0 * 10000),
                 (int)(flightData[i].q1 * 10000),
                 (int)(flightData[i].q2 * 10000),
                 (int)(flightData[i].q3 * 10000));
        strcat(flightDt, temp);
      }

      unsigned int chk = msgChk(flightDt, strlen(flightDt));
      snprintf(temp, sizeof(temp), "%u;\n", chk);
      strcat(flightDt, temp);

      Serial.print("$");
      Serial.print(flightDt);
    }
  }
}

/*
 * Calculates simple 8-bit additive checksum over the input string.
 */
unsigned int logger::msgChk(char *buffer, long length) {
  unsigned int checksum = 0;
  for (long index = 0; index < length; index++) {
    checksum += (unsigned char)buffer[index];
  }
  return checksum % 256;
}
