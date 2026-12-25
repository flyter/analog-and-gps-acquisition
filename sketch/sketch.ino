#include <Arduino_RouterBridge.h>
#include <stdio.h>

static const uint8_t kAnalogPins[6] = {A0, A1, A2, A3, A4, A5};
static const unsigned long kPublishIntervalMs = 1000;
static const unsigned long kGpsStaleMs = 5000;

struct GpsState {
  bool valid;
  double lat;
  double lon;
  double alt;
  double speed;
  double course;
  double hdop;
  int sats;
  int quality;
  char time[12];
};

struct GpsIoStats {
  unsigned long rxBytes;
  unsigned long txBytes;
  unsigned long sentences;
  unsigned long checksumErrors;
  unsigned long gga;
  unsigned long rmc;
  unsigned long gsv;
  unsigned long gsa;
  unsigned long vtg;
  unsigned long gll;
  unsigned long other;
};

static GpsState g_gps = {};
static GpsIoStats g_io = {};
static unsigned long g_lastGpsMs = 0;
static unsigned long g_lastPublishMs = 0;
static unsigned long g_lastIoMs = 0;
static unsigned long g_lastRxBytes = 0;
static unsigned long g_lastTxBytes = 0;
static unsigned long g_lastSentences = 0;
static char g_line[96];
static size_t g_lineLen = 0;
static char g_lastNmea[80] = "";

static void jsonEscape(const char *src, char *dst, size_t dstSize) {
  if (dstSize == 0) {
    return;
  }
  size_t j = 0;
  for (size_t i = 0; src[i] != '\0' && j + 2 < dstSize; ++i) {
    unsigned char c = (unsigned char)src[i];
    if (c == '"' || c == '\\') {
      dst[j++] = '\\';
      dst[j++] = (char)c;
    } else if (c >= 0x20) {
      dst[j++] = (char)c;
    }
  }
  dst[j] = '\0';
}

static bool checksumOk(const char *line) {
  const char *star = strchr(line, '*');
  if (!star || star <= line + 1 || star - line >= (ptrdiff_t)sizeof(g_line)) {
    return false;
  }
  uint8_t expected = (uint8_t)strtol(star + 1, nullptr, 16);
  uint8_t computed = 0;
  for (const char *p = line + 1; p < star; ++p) {
    computed ^= (uint8_t)*p;
  }
  return computed == expected;
}

static double nmeaDegrees(const char *coord, char hemisphere) {
  double raw = atof(coord);
  int degrees = (int)(raw / 100.0);
  double minutes = raw - degrees * 100.0;
  double result = degrees + minutes / 60.0;
  if (hemisphere == 'S' || hemisphere == 'W') {
    result = -result;
  }
  return result;
}

static void parseRmc(char **fields, int count) {
  if (count < 9) {
    return;
  }
  if (fields[2][0] != 'A' || (count > 12 && fields[12][0] == 'N')) {
    g_gps.valid = false;
    return;
  }
  g_gps.valid = true;
  strncpy(g_gps.time, fields[1], sizeof(g_gps.time) - 1);
  g_gps.time[sizeof(g_gps.time) - 1] = '\0';
  if (fields[3][0] && fields[4][0] && fields[5][0] && fields[6][0]) {
    g_gps.lat = nmeaDegrees(fields[3], fields[4][0]);
    g_gps.lon = nmeaDegrees(fields[5], fields[6][0]);
  }
  g_gps.speed = atof(fields[7]);
  g_gps.course = atof(fields[8]);
  g_lastGpsMs = millis();
}

static void parseGll(char **fields, int count) {
  if (count < 7) {
    return;
  }
  if (fields[6][0] != 'A') {
    g_gps.valid = false;
    return;
  }
  g_gps.valid = true;
  strncpy(g_gps.time, fields[5], sizeof(g_gps.time) - 1);
  g_gps.time[sizeof(g_gps.time) - 1] = '\0';
  if (fields[1][0] && fields[2][0] && fields[3][0] && fields[4][0]) {
    g_gps.lat = nmeaDegrees(fields[1], fields[2][0]);
    g_gps.lon = nmeaDegrees(fields[3], fields[4][0]);
  }
  g_lastGpsMs = millis();
}

static void parseGga(char **fields, int count) {
  if (count < 10) {
    return;
  }
  g_gps.quality = atoi(fields[6]);
  g_gps.sats = atoi(fields[7]);
  g_gps.hdop = atof(fields[8]);
  g_gps.alt = atof(fields[9]);
  if (fields[2][0] && fields[3][0] && fields[4][0] && fields[5][0]) {
    g_gps.lat = nmeaDegrees(fields[2], fields[3][0]);
    g_gps.lon = nmeaDegrees(fields[4], fields[5][0]);
  }
  if (g_gps.quality > 0) {
    strncpy(g_gps.time, fields[1], sizeof(g_gps.time) - 1);
    g_gps.time[sizeof(g_gps.time) - 1] = '\0';
    g_lastGpsMs = millis();
  }
}

static void parseSentence(char *line) {
  if (line[0] != '$' || !checksumOk(line)) {
    g_io.checksumErrors++;
    return;
  }
  g_io.sentences++;

  char *star = strchr(line, '*');
  if (star) {
    *star = '\0';
  }
  strncpy(g_lastNmea, line, sizeof(g_lastNmea) - 1);
  g_lastNmea[sizeof(g_lastNmea) - 1] = '\0';

  char *fields[16];
  int count = 0;
  char *cursor = line + 1;
  fields[count++] = cursor;
  while (count < 16) {
    char *comma = strchr(cursor, ',');
    if (!comma) {
      break;
    }
    *comma = '\0';
    cursor = comma + 1;
    fields[count++] = cursor;
  }

  const char *sentenceId = fields[0];
  size_t len = strlen(sentenceId);
  if (len < 5) {
    g_io.other++;
    return;
  }
  const char *type = sentenceId + len - 3;
  if (strcmp(type, "RMC") == 0) {
    g_io.rmc++;
    parseRmc(fields, count);
  } else if (strcmp(type, "GGA") == 0) {
    g_io.gga++;
    parseGga(fields, count);
  } else if (strcmp(type, "GSV") == 0) {
    g_io.gsv++;
  } else if (strcmp(type, "GSA") == 0) {
    g_io.gsa++;
  } else if (strcmp(type, "VTG") == 0) {
    g_io.vtg++;
  } else if (strcmp(type, "GLL") == 0) {
    g_io.gll++;
    parseGll(fields, count);
  } else {
    g_io.other++;
  }
}

static void readGps() {
  while (Serial3.available() > 0) {
    char c = (char)Serial3.read();
    g_io.rxBytes++;
    if (c == '\n' || c == '\r') {
      if (g_lineLen > 0) {
        g_line[g_lineLen] = '\0';
        parseSentence(g_line);
        g_lineLen = 0;
      }
    } else if (g_lineLen + 1 < sizeof(g_line)) {
      g_line[g_lineLen++] = c;
    } else {
      g_io.checksumErrors++;
      g_lineLen = 0;
    }
  }
}

void setup() {
  analogReadResolution(12);
  Serial3.begin(9600);
  Bridge.begin();
  g_lastIoMs = millis();
}

void loop() {
  readGps();

  unsigned long now = millis();
  if (now - g_lastPublishMs < kPublishIntervalMs) {
    return;
  }
  g_lastPublishMs = now;

  int raw[6];
  for (int i = 0; i < 6; ++i) {
    raw[i] = analogRead(kAnalogPins[i]);
  }

  unsigned long elapsedMs = now - g_lastIoMs;
  if (elapsedMs == 0) {
    elapsedMs = 1;
  }
  double rxRate = (double)(g_io.rxBytes - g_lastRxBytes) * 1000.0 / elapsedMs;
  double txRate = (double)(g_io.txBytes - g_lastTxBytes) * 1000.0 / elapsedMs;
  double sentenceRate = (double)(g_io.sentences - g_lastSentences) * 1000.0 / elapsedMs;
  g_lastRxBytes = g_io.rxBytes;
  g_lastTxBytes = g_io.txBytes;
  g_lastSentences = g_io.sentences;
  g_lastIoMs = now;

  bool hasFix = g_gps.valid && g_gps.quality > 0 && (now - g_lastGpsMs < kGpsStaleMs);

  char escapedTime[24];
  char escapedNmea[160];
  jsonEscape(hasFix ? g_gps.time : "", escapedTime, sizeof(escapedTime));
  jsonEscape(g_lastNmea, escapedNmea, sizeof(escapedNmea));

  char payload[512];
  int n = snprintf(
      payload, sizeof(payload),
      "{\"analog_raw\":[%d,%d,%d,%d,%d,%d],"
      "\"gps\":{\"valid\":%s,\"lat\":%.6f,\"lon\":%.6f,\"alt\":%.2f,\"speed\":%.2f,\"course\":%.2f,"
      "\"sats\":%d,\"quality\":%d,\"hdop\":%.2f,\"time\":\"%s\"},"
      "\"diag\":{\"rx_bytes\":%lu,\"tx_bytes\":%lu,\"rx_rate\":%.1f,\"tx_rate\":%.1f,"
      "\"sentences\":%lu,\"sentence_rate\":%.2f,\"checksum_errors\":%lu,"
      "\"sentence_counts\":{\"GGA\":%lu,\"RMC\":%lu,\"GSV\":%lu,\"GSA\":%lu,\"VTG\":%lu,\"GLL\":%lu,\"other\":%lu},"
      "\"last_nmea\":\"%s\"}}",
      raw[0], raw[1], raw[2], raw[3], raw[4], raw[5],
      hasFix ? "true" : "false",
      hasFix ? g_gps.lat : 0.0,
      hasFix ? g_gps.lon : 0.0,
      hasFix ? g_gps.alt : 0.0,
      hasFix ? g_gps.speed : 0.0,
      hasFix ? g_gps.course : 0.0,
      hasFix ? g_gps.sats : 0,
      hasFix ? g_gps.quality : 0,
      hasFix ? g_gps.hdop : 0.0,
      escapedTime,
      g_io.rxBytes, g_io.txBytes, rxRate, txRate,
      g_io.sentences, sentenceRate, g_io.checksumErrors,
      g_io.gga, g_io.rmc, g_io.gsv, g_io.gsa, g_io.vtg, g_io.gll, g_io.other,
      escapedNmea);
  if (n > 0 && (size_t)n < sizeof(payload)) {
    Bridge.notify("input_data", payload);
  } else {
    Serial.println("input_data payload too large or invalid");
  }
}
