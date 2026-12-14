#pragma once

// Experimental builds only. Called with the Bluetooth lock held.
namespace busy_probe {

// LE Read Supported States has no arguments. The bundled BTstack command
// descriptor incorrectly specifies a connection handle.
constexpr hci_cmd_t READ_STATES{HCI_OPCODE_HCI_LE_READ_SUPPORTED_STATES, ""};
constexpr uint8_t ADV_NONCONN = 3;
constexpr uint16_t BUSY_INTERVAL = 400;  // 250 ms in 0.625 ms units.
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

void poll() {
  if (requested || hci_get_state() != HCI_STATE_WORKING ||
      !hci_can_send_command_packet_now()) return;
  requested = true;
  uint8_t status = hci_send_cmd(&READ_STATES);
  if (status) queryStatus = status;
}

bool supported() {
  // Core specification, Vol 4, Part E, 7.8.27, bit 20.
  return queryStatus == 0 && (states[2] & 0x10);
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
    debug_log::log("[probe] LE states result=%02x bit20=%d bit21=%d\n",
                   queryStatus, supported(), !!(states[2] & 0x20));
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
  debug_log::log("[probe] Advertising opcode=%04x status=%02x\n", opcode,
                 result[0]);
}

void stop() {
  if (!advertising) return;
  advertising = false;
  BTstack.stopAdvertising();
  gap_set_max_number_peripheral_connections(1);
  bd_addr_t unused{};
  gap_advertisements_set_params(IDLE_INTERVAL, IDLE_INTERVAL, 0, 0, unused,
                                7, 0);
}

void start(const char* label, size_t length) {
  if (!supported() || !length || length > 8) return;
  for (size_t i = 0; i < length; ++i) {
    if (label[i] < ' ' || label[i] > '~') return;
  }
  // Service Data with the XRP UUID, version, four ID bytes and up to eight
  // printable characters. No scan response is required. Flags are optional
  // for a non-connectable advertisement.
  static UUID uuid(bluetooth_transport::GATT_SERVICE_UUID);
  beacon[0] = 22 + length;
  beacon[1] = BLUETOOTH_DATA_TYPE_SERVICE_DATA_128_BIT_UUID;
  reverse_128(uuid.getUuid(), beacon + 2);
  beacon[18] = 1;
  memcpy(beacon + 23, label, length);
  if (!advertising) {
    paramsStatus = dataStatus = enableStatus = UNKNOWN;
    BTstack.stopAdvertising();
    bd_addr_t unused{};
    gap_advertisements_set_params(BUSY_INTERVAL, BUSY_INTERVAL, ADV_NONCONN,
                                  0, unused, 7, 0);
    // BTstack suppresses all advertising at the peripheral link limit.
    // Raise it only with non-connectable parameters and retain peer checks.
    gap_set_max_number_peripheral_connections(2);
    advertising = true;
  }
  BTstack.setAdvData(23 + length, beacon);
  BTstack.startAdvertising();
}

// Probe-only messages use a reserved field mask and never enter the control
// parser, advance its sequence numbers, or satisfy the motor watchdog.
bool consume(const char* data, size_t size) {
  if (size < 6 || memcmp(data, "XP\0\x10\0", 5) != 0) return false;
  if (data[5] == 0 && size == 6) {
    stop();
  } else if (data[5] == 1) {
    start(data + 6, size - 6);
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
}  // namespace busy_probe
