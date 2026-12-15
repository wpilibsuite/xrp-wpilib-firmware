#pragma once

// Internal to bluetooth_transport.cpp. All operations hold the Bluetooth lock.
namespace busy_advertising {

// LE Read Supported States has no arguments. The bundled BTstack command
// descriptor incorrectly specifies a connection handle.
constexpr hci_cmd_t READ_STATES{HCI_OPCODE_HCI_LE_READ_SUPPORTED_STATES, ""};
constexpr uint8_t ADV_SCAN = 2;
constexpr uint8_t ADV_NONCONN = 3;
constexpr uint16_t BUSY_INTERVAL = 1600;  // 1 s in 0.625 ms units.
constexpr uint16_t IDLE_INTERVAL = 0x30;  // Arduino-Pico BTstack.setup().
constexpr uint8_t UNKNOWN = 0xff;
bool requested = false;
bool advertising = false;
uint8_t queryStatus = UNKNOWN;
uint8_t states[8]{};
uint8_t paramsStatus = UNKNOWN;
uint8_t dataStatus = UNKNOWN;
uint8_t enableStatus = UNKNOWN;
uint8_t beacon[31]{};

uint8_t scanName[31]{};
char label[8]{};
size_t labelLength = 0;
#ifdef XRP_BUSY_PROBE
bool paused = false;
#endif

void readCapabilities() {
  if (requested || hci_get_state() != HCI_STATE_WORKING ||
      !hci_can_send_command_packet_now()) return;
  requested = true;
  uint8_t status = hci_send_cmd(&READ_STATES);
  if (status) queryStatus = status;
}

bool supported() {
  // Core Vol 4, Part E, 7.8.27. Bits 20 and 21 are non-connectable
  // advertising alongside a peripheral connection, without/with scan replies.
  return queryStatus == 0 && (states[2] & 0x30);
}

void commandComplete(const uint8_t* packet, uint16_t size) {
  if (size < 6) return;
  auto opcode = hci_event_command_complete_get_command_opcode(packet);
  auto result = hci_event_command_complete_get_return_parameters(packet);
  if (opcode == READ_STATES.opcode) {
    queryStatus = result[0];
    if (queryStatus == 0) {
      if (size < 14) {
        queryStatus = UNKNOWN;
        return;
      }
      memcpy(states, result + 1, sizeof(states));
    }
    debug_log::log("[BT] LE states result=%02x bit20=%d bit21=%d\n",
                   queryStatus, !!(states[2] & 0x10), !!(states[2] & 0x20));
    return;
  }
  if (!advertising) return;
  switch (opcode) {
    case HCI_OPCODE_HCI_LE_SET_ADVERTISING_PARAMETERS:
      paramsStatus = result[0];
      break;
    case HCI_OPCODE_HCI_LE_SET_ADVERTISING_DATA:
      dataStatus = result[0];
      break;
    case HCI_OPCODE_HCI_LE_SET_ADVERTISE_ENABLE:
      enableStatus = result[0];
      break;
    default:
      return;
  }
  if (result[0]) {
    debug_log::log("[BT] Advertising opcode=%04x failed: %02x\n", opcode,
                   result[0]);
  }
}

void resetSession() {
  labelLength = 0;
  memset(label, 0, sizeof(label));
#ifdef XRP_BUSY_PROBE
  paused = false;
#endif
  if (!advertising) return;
  advertising = false;
  BTstack.stopAdvertising();
  gap_set_max_number_peripheral_connections(1);
  bd_addr_t unused{};
  gap_advertisements_set_params(IDLE_INTERVAL, IDLE_INTERVAL, 0, 0, unused,
                                7, 0);
}

void updateData() {
  // Service Data with the XRP UUID, version, four ID bytes and up to eight
  // printable characters. No scan response is required. Flags are optional
  // for a non-connectable advertisement.
  static UUID uuid(bluetooth_transport::GATT_SERVICE_UUID);
  beacon[0] = 22 + labelLength;
  beacon[1] = BLUETOOTH_DATA_TYPE_SERVICE_DATA_128_BIT_UUID;
  reverse_128(uuid.getUuid(), beacon + 2);
  beacon[18] = 1;
  memcpy(beacon + 23, label, labelLength);
  BTstack.setAdvData(23 + labelLength, beacon);
}

void setLabel(const char* value, size_t length) {
  if (length > sizeof(label)) return;
  for (size_t i = 0; i < length; ++i) {
    if (value[i] < ' ' || value[i] > '~') return;
  }
  if (length == labelLength && memcmp(label, value, length) == 0) return;
  labelLength = length;
  memcpy(label, value, length);
  if (advertising) updateData();
}

void poll(bool connected, const char* name) {
  readCapabilities();
#ifdef XRP_BUSY_PROBE
  if (paused) return;
#endif
  if (connected && !advertising && supported()) {
    paramsStatus = dataStatus = enableStatus = UNKNOWN;
    BTstack.stopAdvertising();
    bd_addr_t unused{};
    // An active scan can also retrieve a renamed board's full name.
    bool scannable = (states[2] & 0x20) != 0;
    gap_advertisements_set_params(BUSY_INTERVAL, BUSY_INTERVAL,
                                  scannable ? ADV_SCAN : ADV_NONCONN,
                                  0, unused, 7, 0);
    // BTstack suppresses all advertising at the peripheral link limit.
    // Raise it only with non-connectable parameters and retain peer checks.
    gap_set_max_number_peripheral_connections(2);
    if (scannable) {
      size_t size = strlen(name);
      if (size > sizeof(scanName) - 2) size = sizeof(scanName) - 2;
      scanName[0] = size + 1;
      scanName[1] = BLUETOOTH_DATA_TYPE_COMPLETE_LOCAL_NAME;
      memcpy(scanName + 2, name, size);
      BTstack.setScanData(size + 2, scanName);
    }
    advertising = true;
    updateData();
    BTstack.startAdvertising();
  }
}

#ifdef XRP_BUSY_PROBE
// Probe-only messages use a reserved field mask and never enter the control
// parser, advance its sequence numbers, or satisfy the motor watchdog.
bool consume(const char* data, size_t size) {
  if (size < 6 || memcmp(data, "XP\0\x10\0", 5) != 0) return false;
  if (data[5] == 0 && size == 6) {
    resetSession();
    paused = true;
  } else if (data[5] == 1) {
    paused = false;
    setLabel(data + 6, size - 6);
  } else if (data[5] == 2 && size == 6) {
    uint8_t reply[] = {'X', 'P', 0, 0x20, 0, queryStatus, states[2],
                       static_cast<uint8_t>(advertising), paramsStatus,
                       dataStatus, enableStatus, 0, 0, 0, 0};
    memcpy(reply + 11, beacon + 19, 4);
    bluetooth_transport::sendPacket(reinterpret_cast<const char*>(reply),
                                    sizeof(reply));
  }
  return true;
}
#endif
}  // namespace busy_advertising
