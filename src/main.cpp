#include "debug_log.h"

#include <Arduino.h>
#include <ArduinoJson.h>
#include <LittleFS.h>
#include <SingleFileDrive.h>
#include <WebServer.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>

#include <vector>

#include "byteutils.h"
#include "config.h"
#include "status_file.h"
#include "imu.h"
#include "robot.h"
#include "wpilib_protocol.h"
#include "encoder.h"
#include "encoder_direction.h"

// Resource strings
extern "C" {
const unsigned char* GetResource_index_html(size_t* len);
const unsigned char* GetResource_normalize_css(size_t* len);
const unsigned char* GetResource_skeleton_css(size_t* len);
const unsigned char* GetResource_xrp_js(size_t* len);
const unsigned char* GetResource_VERSION(size_t* len);
}

// Beta board uses Wire where Production board uses Wire1
#ifdef ARDUINO_SPARKFUN_XRP_CONTROLLER_BETA
  #define MYWIRE Wire
#else
  #define MYWIRE Wire1
#endif

char DEFAULT_SSID[32];

XRPConfiguration config;

// HTTP server
WebServer webServer(5000);

// UDP
WiFiUDP udp;
char udpPacketBuf[UDP_TX_PACKET_MAX_SIZE + 1];
IPAddress udpRemoteAddr;
uint16_t udpRemotePort;

// std::vector<std::string> outboundMessages;

// TEMP: Status
unsigned long _wsMessageCount = 0;
unsigned long _lastMessageStatusPrint = 0;
int _baselineUsedHeap = 0;

unsigned long _avgLoopTimeUs = 0;
unsigned long _loopTimeMeasurementCount = 0;

uint16_t seq = 0;

// Generate the status text file
void writeStatusToDisk(NetworkMode netMode, char *chipID) {
  size_t len;
  const auto* version = GetResource_VERSION(&len);
  std::string contents = "Version: ";
  contents.append(reinterpret_cast<const char*>(version), len);
  contents += "\nChip ID: ";
  contents += chipID;
  if (netMode == NetworkMode::AP) {
    contents += "\nWiFi Mode: AP\nAP SSID: " + config.networkConfig.defaultAPName;
    contents += "\nAP PASS: " + config.networkConfig.defaultAPPassword;
    if (config.networkConfig.defaultAPChannel != 0) {
      contents += "\nAP CHAN: " + std::to_string(config.networkConfig.defaultAPChannel);
    }
  } else {
    contents += "\nWiFi Mode: STA\nConnected to ";
    contents += WiFi.SSID().c_str();
  }
  contents += "\nIP Address: ";
  contents += WiFi.localIP().toString().c_str();
  contents += '\n';

  if (!xrp::writeStatusIfChanged(contents)) {
    debug_log::println("[STATUS] Failed to update status.txt");
  }
}

// ==================================================
// UDP Management Functions
// ==================================================

// Update the remote UDP socket information (used to send data upstream)
void updateRemoteInfo() {
  // Update the remote address if needed
  if (!udpRemoteAddr.isSet()) {
    debug_log::log("[NET] Received first UDP connect from %s:%d\n", udp.remoteIP().toString().c_str(), udp.remotePort());
    udpRemoteAddr = udp.remoteIP();
    udpRemotePort = udp.remotePort();
  }
  else {
    bool shouldUpdate = false;
    if (udpRemoteAddr != udp.remoteIP()) {
      shouldUpdate = true;
    }
    if (udpRemotePort != udp.remotePort()) {
      shouldUpdate = true;
    }

    if (shouldUpdate) {
      udpRemoteAddr = udp.remoteIP();
      udpRemotePort = udp.remotePort();
    }
  }
}

void sendStatusPacket(char* buffer, int size) {
  if (udpRemoteAddr.isSet()) {
    udp.beginPacket(udpRemoteAddr.toString().c_str(), udpRemotePort);
    udp.write(buffer, size);
    udp.endPacket();
    seq++;
  }
}

void sendData() {
  int size = 0;
  char buffer[512];
  int ptr = 0;
  uint16_t fieldMask = 0;

  uint16ToNetwork(seq, buffer);
  buffer[2] = wpilib_protocol::lastControlByteReceived();
  ptr = wpilib_protocol::PACKET_HEADER_SIZE;

  // Encoders
  static constexpr uint divisor = xrp::Encoder::getDivisor();
  for (int i = 0; i < 4; i++) {
    int encoderValue = xrp::readEncoderRaw(i);
    uint encoderPeriod = xrp::readEncoderPeriod(i);

    // We want to flip the encoder 0 value (left motor encoder) so that this returns
    // positive values when moving forward.
    if (i == 0) {
      xrp::reverseEncoderDirection(encoderValue, encoderPeriod);
    }

    fieldMask |= wpilib_protocol::STATUS_ENCODER_0 << i;
    ptr += wpilib_protocol::writeEncoderData(encoderValue, encoderPeriod, divisor,
                                       buffer, ptr);
  }

  // DIO (currently just the button)
  fieldMask |= wpilib_protocol::STATUS_DIO;
  ptr += wpilib_protocol::writeDIOData(0x01, xrp::isUserButtonPressed() ? 0x01 : 0x00,
                                 buffer, ptr);

  // Gyro and accel data
  float gyroRates[3] = {
      xrp::imuGetGyroRateX(),
      xrp::imuGetGyroRateY(),
      xrp::imuGetGyroRateZ(),
  };

  float gyroAngles[3] = {
      xrp::imuGetRoll(),
      xrp::imuGetPitch(),
      xrp::imuGetYaw(),
  };

  float accels[3] = {
      xrp::imuGetAccelX(),
      xrp::imuGetAccelY(),
      xrp::imuGetAccelZ(),
  };

  fieldMask |= wpilib_protocol::STATUS_GYRO;
  ptr += wpilib_protocol::writeGyroData(gyroRates, gyroAngles, buffer, ptr);
  fieldMask |= wpilib_protocol::STATUS_ACCEL;
  ptr += wpilib_protocol::writeAccelData(accels, buffer, ptr);

  if (xrp::reflectanceInitialized()) {
    fieldMask |= wpilib_protocol::STATUS_ANALOG_0;
    ptr += wpilib_protocol::writeAnalogData(xrp::getReflectanceLeft5V(), buffer, ptr);
    fieldMask |= wpilib_protocol::STATUS_ANALOG_1;
    ptr += wpilib_protocol::writeAnalogData(xrp::getReflectanceRight5V(), buffer, ptr);
  }

  if (xrp::rangefinderInitialized()) {
    fieldMask |= wpilib_protocol::STATUS_ANALOG_2;
    ptr += wpilib_protocol::writeAnalogData(xrp::getRangefinderDistance5V(), buffer, ptr);
  }

  fieldMask |= wpilib_protocol::STATUS_TIMING;
  ptr += wpilib_protocol::writeTimingData(buffer, ptr);
  uint16ToNetwork(fieldMask, buffer, 3);

  // ptr should now point to 1 past the last byte
  size = ptr;

  sendStatusPacket(buffer, size);
}

// ==================================================
// Web Server Management Functions
// ==================================================
void setupWebServerRoutes() {
  webServer.on("/", []() {
    size_t len;
    webServer.send(200, "text/html", GetResource_index_html(&len), len);
  });

  webServer.on("/normalize.css", []() {
    size_t len;
    webServer.send(200, "text/css", GetResource_normalize_css(&len), len);
  });

  webServer.on("/skeleton.css", []() {
    size_t len;
    webServer.send(200, "text/css", GetResource_skeleton_css(&len), len);
  });

  webServer.on("/xrp.js", []() {
    size_t len;
    webServer.send(200, "text/javascript", GetResource_xrp_js(&len), len);
  });

  webServer.on("/getconfig", []() {
    File f = LittleFS.open("/config.json", "r");
    if (webServer.streamFile(f, "text/json") != f.size()) {
      debug_log::println("[WEB] Sent less data than expected for /getconfig");
    }
    f.close();
  });

  webServer.on("/resetconfig", []() {
    if (webServer.method() != HTTP_POST) {
      webServer.send(405, "text/plain", "Method Not Allowed");
      return;
    }
    File f = LittleFS.open("/config.json", "w");
    f.print(generateDefaultConfig(DEFAULT_SSID).toJsonString().c_str());
    f.close();
    webServer.send(200, "text/plain", "OK");
  });

  webServer.on("/saveconfig", []() {
    if (webServer.method() != HTTP_POST) {
      webServer.send(405, "text/plain", "Method Not Allowed");
      return;
    }
    auto postBody = webServer.arg("plain");
    File f = LittleFS.open("/config.json", "w");
    f.print(postBody);
    f.close();
    debug_log::println("[CONFIG] Configuration Updated Remotely");

    webServer.send(200, "text/plain", "OK");
  });
}

void checkPrintStatus() {
  if (millis() - _lastMessageStatusPrint > 5000) {

    int usedHeap = rp2040.getUsedHeap();
    const auto logCounts = debug_log::counters();
    debug_log::log("t(ms):%lu h:%d msg:%lu lt(us):%lu "
                   "log_drop:%lu log_supp:%lu log_trunc:%lu\n",
                   static_cast<unsigned long>(millis()), usedHeap,
                   _wsMessageCount, _avgLoopTimeUs,
                   static_cast<unsigned long>(logCounts.dropped),
                   static_cast<unsigned long>(logCounts.suppressed),
                   static_cast<unsigned long>(logCounts.truncated));
    _lastMessageStatusPrint = millis();
  }
}

void updateLoopTime(unsigned long loopStart) {
  unsigned long loopTime = micros() - loopStart;
  unsigned long totalTime = _avgLoopTimeUs * _loopTimeMeasurementCount;
  _loopTimeMeasurementCount++;

  _avgLoopTimeUs = (totalTime + loopTime) / _loopTimeMeasurementCount;
}

NetworkMode setupNetwork(XRPConfiguration configuration) {

  // Busy-loop if there's no WiFi hardware
  if (WiFi.status() == WL_NO_MODULE) {
    debug_log::println("[NET] No WiFi Module");
    while (true);
  }

  // Set up WiFi AP
  WiFi.setHostname(DEFAULT_SSID);

  // Use configuration information
  NetworkMode netConfigResult = configureNetwork(configuration);
  debug_log::log("[NET] Actual WiFi Mode: %s\n", netConfigResult == NetworkMode::AP ? "AP" : "STA");

  // Set up HTTP server routes
  debug_log::println("[NET] Setting up Config webserver");
  setupWebServerRoutes();

  webServer.begin();
  debug_log::println("[NET] Config webserver listening on *:5000");

  // Set up UDP
  udp.begin(3540);
  debug_log::println("[NET] UDP socket listening on *:3540");

  debug_log::println("[NET] Network Ready");
  debug_log::log("[NET] SSID: %s\n", WiFi.SSID().c_str());
  debug_log::log("[NET] IP: %s\n", WiFi.localIP().toString().c_str());

  return netConfigResult;
}

void setup() {
  // Start Serial port for logging
  Serial.begin(115200);

  // Start LittleFS for read/write from disk
  LittleFS.begin();

  // Set up the I2C pins
  MYWIRE.setSCL(I2C_SCL_1);
  MYWIRE.setSDA(I2C_SDA_1);
  MYWIRE.begin();

  // Give a few seconds if attaching a Serail port listener
  delay(2000);

  // Generate the default SSID using the flash ID
  pico_unique_board_id_t id_out;
  pico_get_unique_board_id(&id_out);
  char chipID[20];
  sprintf(chipID, "%02x%02x-%02x%02x", id_out.id[4], id_out.id[5], id_out.id[6], id_out.id[7]);
  sprintf(DEFAULT_SSID, "XRP-%s", chipID);

  // Read Config
  config = loadConfiguration(DEFAULT_SSID);

  // MUST BE BEFORE imuCalibrate (has digitalWrites) and configureNetwork
  xrp::robotInit();

  // Initialize IMU
  debug_log::println("[IMU] Initializing IMU");
  xrp::imuInit(IMU_I2C_ADDR, &MYWIRE);

  debug_log::println("[IMU] Beginning IMU calibration");
  xrp::imuCalibrate(5000);

  // Setup Network
  NetworkMode netMode = setupNetwork(config);

  // Write current status file
  writeStatusToDisk(netMode,chipID);

  // NOTE: For now, we'll force init the reflectance sensor
  // TODO Enable this via configuration
  xrp::reflectanceInit();

  // NOTE: For now we'll force init the rangefinder
  // TODO enable this via configuration
  xrp::rangefinderInit();

  xrp::inputVoltageMeasureInit();

  _lastMessageStatusPrint = millis();
  _baselineUsedHeap = rp2040.getUsedHeap();

  // Emulates a FAT-formatted USB stick 
  // to allow txt file to be read if USB connected
  singleFileDrive.begin("status.txt", "XRP-Status.txt");
}

void loop() {
  unsigned long loopStartTime = micros();

  // Check for (configuration) requests from webServer
  webServer.handleClient();

  // Check for data via udp (from client code)
  int packetSize = udp.parsePacket();
  if (packetSize) {
    updateRemoteInfo();

    // Read the packet
    int n = udp.read(udpPacketBuf, UDP_TX_PACKET_MAX_SIZE);
    wpilib_protocol::processPacket(udpPacketBuf, n);
  }

  xrp::imuPeriodic();
  xrp::rangefinderPollForData();

  // Disable the robot when the UDP watchdog timesout
  // Also reset the max sequence number so we can handle reconnects
  if (!wpilib_protocol::dsWatchdogActive()) {
    wpilib_protocol::resetState();
    xrp::robotSetEnabled(false);
    xrp::imuSetEnabled(false);
  }

  if (xrp::robotPeriodic()) {
    // Package up and send all the data to client udp
    sendData();
  }

  checkPrintStatus();
  debug_log::drain();
  updateLoopTime(loopStartTime);
}

void loop1() {
  if (xrp::rangefinderInitialized()) {
    xrp::rangefinderPeriodic();
  }

  delay(50);
}
