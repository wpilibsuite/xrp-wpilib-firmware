#include <Arduino.h>

#include "byteutils.h"
#include "packet_sequence.h"
#include "wpilib_protocol.h"
#include "robot.h"
#include "watchdog.h"

namespace wpilib_protocol {

static xrp::PacketSequence controlSequence;
uint16_t lastControlSeq = 0;
uint64_t lastControlPacketMicros = 0;
uint8_t lastControlByte = 0;
bool receivedControlPacket = false;
bool needsDisabledControl = true;
uint16_t commandAckControlSeq = 0;
uint16_t commandAckControlFieldMask = 0;
uint8_t commandAckResult = COMMAND_ACK_REJECTED;
bool pendingCommandAck = false;
uint32_t commandAckGeneration = 0;
DeviceNameHandler deviceNameHandler = nullptr;
xrp::Watchdog _dsWatchdog{"status"};

bool hasField(uint16_t mask, uint16_t field) { return (mask & field) != 0; }

int16_t clampMotorPwm(int16_t pwm) {
  if (pwm > MOTOR_MAX_PWM) {
    return MOTOR_MAX_PWM;
  }
  if (pwm < -MOTOR_MAX_PWM) {
    return -MOTOR_MAX_PWM;
  }
  return pwm;
}

uint8_t clampServoDegrees(uint8_t degrees) {
  if (degrees > SERVO_MAX_DEGREES) {
    return SERVO_MAX_DEGREES;
  }
  return degrees;
}

uint16_t voltageToAnalogValue(float voltage) {
  if (!(voltage > 0.0f)) {  // Includes NaN; do not convert it to an integer.
    return 0;
  }
  if (voltage >= ANALOG_MAX_VOLTAGE) {
    return ANALOG_MAX_VALUE;
  }
  return static_cast<uint16_t>(
      (voltage * ANALOG_MAX_VALUE / ANALOG_MAX_VOLTAGE) + 0.5f);
}

int expectedControlPacketSize(uint16_t mask) {
  int size = PACKET_HEADER_SIZE;

  for (int channel = 0; channel < 4; channel++) {
    if (hasField(mask, CONTROL_MOTOR_0 << channel)) {
      size += sizeof(int16_t);
    }
  }

  for (int channel = 4; channel < 8; channel++) {
    if (hasField(mask, 1u << channel)) {
      size += sizeof(uint8_t);
    }
  }

  if (hasField(mask, CONTROL_DIO)) {
    size += 2;
  }

  return size;
}

uint32_t normalizeEncoderPeriod(uint32_t period, uint32_t divisor) {
  if (period == UINT32_MAX || divisor == 0) {
    return UINT32_MAX;
  }

  uint32_t direction = period & 1u;
  uint32_t ticks = period >> 1;
  uint64_t periodUs =
      (static_cast<uint64_t>(ticks) * ENCODER_PERIOD_DENOMINATOR + divisor / 2) /
      divisor;
  if (periodUs > (UINT32_MAX >> 1)) {
    return UINT32_MAX;
  }

  return (static_cast<uint32_t>(periodUs) << 1) | direction;
}

uint16_t encodeControlRxAge10Us() {
  if (!receivedControlPacket) {
    return INVALID_CONTROL_RX_AGE_10_US;
  }

  uint64_t ageUs = time_us_64() - lastControlPacketMicros;
  uint64_t age10Us =
      (ageUs + (CONTROL_RX_AGE_UNIT_US / 2)) / CONTROL_RX_AGE_UNIT_US;
  if (age10Us >= INVALID_CONTROL_RX_AGE_10_US) {
    return INVALID_CONTROL_RX_AGE_10_US;
  }
  return static_cast<uint16_t>(age10Us);
}

void queueCommandAck(uint16_t seq, uint16_t fieldMask, uint8_t result) {
  commandAckControlSeq = seq;
  commandAckControlFieldMask = fieldMask;
  commandAckResult = result == COMMAND_ACK_SUCCESS ? COMMAND_ACK_SUCCESS
                                                   : COMMAND_ACK_REJECTED;
  pendingCommandAck = true;
  ++commandAckGeneration;
}

bool dsWatchdogActive() {
  return receivedControlPacket && _dsWatchdog.satisfied();
}

void setDeviceNameHandler(DeviceNameHandler handler) {
  deviceNameHandler = handler;
}

void resetState() {
  controlSequence.reset();
  lastControlSeq = 0;
  lastControlPacketMicros = 0;
  lastControlByte = 0;
  receivedControlPacket = false;
}

bool resetIfControlExpired() {
  if (!receivedControlPacket || _dsWatchdog.satisfied()) return false;
  resetState();
  return true;
}

void startControlSession() {
  resetState();
  needsDisabledControl = true;
}

uint8_t lastControlByteReceived() { return lastControlByte; }

bool commandAckPending() { return pendingCommandAck; }

uint16_t commandAckFieldMask() { return commandAckControlFieldMask; }

uint32_t commandAckVersion() { return commandAckGeneration; }

void clearCommandAck() { pendingCommandAck = false; }

bool acceptPacket(char* buffer, int size, uint64_t receivedAtUs) {
  if (buffer == nullptr || size < PACKET_HEADER_SIZE) {
    return false;
  }

  // Overall packet format is
  //       2           1           2              n
  // [    seq    ] [ ctrl ] [ field mask ] [ field data ]

  uint16_t seq = networkToUInt16(buffer);
  uint16_t fieldMask = networkToUInt16(buffer, 3);
  if ((fieldMask & ~CONTROL_ALL_FIELDS) != 0) {
    return false;
  }

  if (fieldMask == CONTROL_DEVICE_NAME) {
    if (size <= PACKET_HEADER_SIZE) return false;
    uint8_t length = static_cast<uint8_t>(buffer[PACKET_HEADER_SIZE]);
    if (length == 0 || length > CONTROL_DEVICE_NAME_MAX_LENGTH ||
        size != PACKET_HEADER_SIZE + 1 + length) {
      return false;
    }
  } else if (fieldMask == CONTROL_CLIENT_LABEL) {
    if (size <= PACKET_HEADER_SIZE) return false;
    auto length = static_cast<uint8_t>(buffer[PACKET_HEADER_SIZE]);
    if (length > CLIENT_LABEL_MAX_LENGTH ||
        size != PACKET_HEADER_SIZE + 1 + length) return false;
    for (unsigned i = 0; i < length; ++i) {
      unsigned char c = buffer[PACKET_HEADER_SIZE + 1 + i];
      if (c < ' ' || c > '~') return false;
    }
  } else if (fieldMask == CONTROL_IDENTIFY) {
    if (size != PACKET_HEADER_SIZE) return false;
  } else {
    if (hasField(fieldMask, CONTROL_DEVICE_NAME | CONTROL_IDENTIFY |
                                CONTROL_CLIENT_LABEL) ||
        size != expectedControlPacketSize(fieldMask) ||
        !_dsWatchdog.isFresh(receivedAtUs) ||
        (needsDisabledControl && buffer[2] != 0)) {
      return false;
    }
  }
  return controlSequence.accept(seq);
}

void applyAcceptedPacket(char* buffer, uint64_t receivedAtUs) {
  uint16_t seq = networkToUInt16(buffer);
  uint16_t fieldMask = networkToUInt16(buffer, 3);
  if (fieldMask == CONTROL_DEVICE_NAME) {
    uint8_t length = static_cast<uint8_t>(buffer[PACKET_HEADER_SIZE]);
    uint8_t result = deviceNameHandler == nullptr
                         ? COMMAND_ACK_REJECTED
                         : deviceNameHandler(&buffer[PACKET_HEADER_SIZE + 1],
                                             length);
    queueCommandAck(seq, CONTROL_DEVICE_NAME, result);
    return;
  }
  // The main loop applies labels to the receiving Bluetooth session.
  if (fieldMask == CONTROL_CLIENT_LABEL) return;
  if (fieldMask == CONTROL_IDENTIFY) {
    xrp::identifyRobot();
    queueCommandAck(seq, CONTROL_IDENTIFY, COMMAND_ACK_SUCCESS);
    return;
  }
  // Releasing the Bluetooth lock can run pending radio work.
  if (!_dsWatchdog.isFresh(receivedAtUs)) return;
  uint8_t ctrl = buffer[2];
  if (ctrl == 0) needsDisabledControl = false;
  lastControlSeq = seq;
  lastControlPacketMicros = receivedAtUs;
  lastControlByte = ctrl;
  receivedControlPacket = true;

  // Control byte essentially encodes the enabled/disabled state
  _dsWatchdog.feed(receivedAtUs);
  xrp::robotSetEnabled(ctrl == 1);

  int ptr = PACKET_HEADER_SIZE;
  for (int channel = 0; channel < 4; channel++) {
    if (hasField(fieldMask, CONTROL_MOTOR_0 << channel)) {
      int16_t pwm = clampMotorPwm(networkToInt16(buffer, ptr));
      ptr += sizeof(int16_t);
      double value = static_cast<double>(pwm) / MOTOR_MAX_PWM;
      xrp::setPwmValue(channel, value);
    }
  }

  for (int channel = 4; channel < 8; channel++) {
    if (hasField(fieldMask, 1u << channel)) {
      uint8_t degrees = clampServoDegrees(buffer[ptr++]);

      // Servo position info comes as degrees; convert to the -1 to 1 range.
      double value = (static_cast<double>(degrees) / 90.0) - 1.0;
      xrp::setPwmValue(channel, value);
    }
  }

  if (hasField(fieldMask, CONTROL_DIO)) {
    uint8_t presentMask = buffer[ptr++];
    uint8_t valueMask = buffer[ptr++];
    for (int channel = 0; channel < 8; channel++) {
      uint8_t bit = 1u << channel;
      if ((presentMask & bit) != 0) {
        xrp::setDigitalOutput(channel, (valueMask & bit) != 0);
      }
    }
  }
}

// ===================
// Message Encoders
// ===================

int writeEncoderData(int count, uint period, uint divisor, char* buffer,
                     int offset) {
  // Encoder data is count(4) + normalizedPeriod(4).
  int i = offset;
  int32ToNetwork(count, buffer, i);
  i += sizeof(int);
  uint32ToNetwork(normalizeEncoderPeriod(period, divisor), buffer, i);
  i += sizeof(uint);
  return i - offset;
}

int writeDIOData(uint8_t presentMask, uint8_t valueMask, char* buffer,
                 int offset) {
  buffer[offset] = presentMask;
  buffer[offset + 1] = valueMask;
  return 2;
}

int writeGyroData(float rates[3], float angles[3], char* buffer, int offset) {
  // Gyro data is rateX(4) rateY(4) rateZ(4) angleX(4) angleY(4) angleZ(4).
  int ratePtr = offset;
  int anglePtr = ratePtr + 12;
  for (int i = 0; i < 3; i++) {
    floatToNetwork(rates[i], buffer, ratePtr);
    floatToNetwork(angles[i], buffer, anglePtr);

    ratePtr += 4;
    anglePtr += 4;
  }
  return 24;
}

int writeAccelData(float accels[3], char* buffer, int offset) {
  // Accel data is accX(4) accY(4) accZ(4).
  int ptr = offset;

  for (int i = 0; i < 3; i++) {
    floatToNetwork(accels[i], buffer, ptr);
    ptr += 4;
  }

  return 12;
}

int writeAnalogData(float voltage, char* buffer, int offset) {
  uint16ToNetwork(voltageToAnalogValue(voltage), buffer, offset);

  return sizeof(uint16_t);
}

int writeInputVoltageData(float voltage, char* buffer, int offset) {
  uint16_t millivolts = 0;
  if (voltage >= static_cast<float>(UINT16_MAX) /
                     INPUT_VOLTAGE_MILLIVOLTS_PER_VOLT) {
    millivolts = UINT16_MAX;
  } else if (voltage > 0.0f) {  // Negative and NaN readings encode as zero.
    millivolts = static_cast<uint16_t>(
        voltage * INPUT_VOLTAGE_MILLIVOLTS_PER_VOLT + 0.5f);
  }
  uint16ToNetwork(millivolts, buffer, offset);
  return 2;
}

int writeTimingData(char* buffer, int offset) {
  // Timing data is lastControlSeq(2) + controlRxAge10Us(2).
  uint16ToNetwork(lastControlSeq, buffer, offset);
  uint16ToNetwork(encodeControlRxAge10Us(), buffer, offset + 2);

  return 4;
}

int writeCommandAckData(char* buffer, int offset) {
  // Command ack data is controlSeq(2) + controlFieldMask(2) + result(1).
  uint16ToNetwork(commandAckControlSeq, buffer, offset);
  uint16ToNetwork(commandAckControlFieldMask, buffer, offset + 2);
  buffer[offset + 4] = commandAckResult;

  return 5;
}

} // namespace wpilib_protocol
