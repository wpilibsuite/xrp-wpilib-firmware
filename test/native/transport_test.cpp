// Use the installed BTstack declarations/event accessors, with a fake radio
// that can retain SDU buffers and deliver callbacks either inline or later.
#include "Arduino.h"
#include "BluetoothLock.h"
#include "BTstackLib.h"
#include "bluetooth_transport.h"
#include "byteutils.h"
#include "config.h"
#include "debug_log.h"
#include "imu.h"
#include "LittleFS.h"
#include "robot.h"
#include "wpilib_protocol.h"
#include "tusb.h"

void loop();
void sendData();
bool shouldSendCommandAck(unsigned long now);
void updateStatusFile();
uint8_t handleBluetoothDeviceNameRequest(const char*, size_t);
extern char DEFAULT_BLUETOOTH_NAME_SUFFIX[20];
extern char CHIP_ID[20];
extern char BLUETOOTH_DEVICE_NAME[32];
extern bool _restartRequested;
extern unsigned long _restartAtMs;
extern "C" const unsigned char* GetResource_VERSION(size_t* len) {
  *len = 4;
  return reinterpret_cast<const unsigned char*>("test");
}
extern "C" {
#include "ble/att_db_util.h"
#include "ble/att_server.h"
#include "btstack_event.h"
#include "gap.h"
#include "hci.h"
#include "l2cap.h"
#ifdef XRP_TEST_HCI
static bool useHci;
static bool rejectInline;
void radio_setup(btstack_packet_handler_t);
void radio_add(uint16_t);
unsigned radio_sent();
unsigned radio_resets();
HCI_STATE radio_state();
int radio_power(HCI_POWER_MODE);
uint8_t radio_disconnect(uint16_t);
void radio_credit(uint8_t);
void radio_status(uint8_t);
void radio_complete(uint16_t, uint8_t);
void radio_tick();
void radio_boot(uint8_t);
#endif
}
#include <algorithm>
#include <cassert>
#include <cstring>
#include <string>
#include <vector>

namespace {
btstack_packet_handler_t hciHandler;
btstack_packet_handler_t attHandler;
btstack_packet_handler_t channelHandler;
att_service_handler_t* service;
btstack_context_callback_registration_t* notifyCallback = nullptr;
constexpr uint16_t connection = 0x40;
constexpr uint16_t cid = 0x50;
uint16_t attMtu = 92;
const uint8_t* borrowedSdu = nullptr;
uint16_t borrowedSize = 0;
std::vector<std::vector<uint8_t>> sentL2cap;
std::vector<std::vector<uint8_t>> sentGatt;
bool l2capRequested = false;
bool inlineL2cap = false;
bool inlineGatt = false;
bool gattReady = true;
uint8_t l2capRequestResult = ERROR_CODE_SUCCESS;
uint8_t gattRequestResult = ERROR_CODE_SUCCESS;
unsigned accepts = 0;
unsigned declines = 0;
unsigned disconnectRequests = 0;
unsigned channelCloses = 0;
uint16_t closedChannel = 0;
uint8_t disconnectResult = ERROR_CODE_SUCCESS;
bool inlineDisconnect = false;
bool inlineOpen = false;
uint16_t disconnectedHandle = 0xffff;

void emit(btstack_packet_handler_t handler, std::vector<uint8_t> event) {
  BluetoothLock lock;  // Radio callbacks execute under the async context lock.
  event[1] = event.size() - 2;
  handler(HCI_EVENT_PACKET, 0, event.data(), event.size());
}
void canSend(uint16_t channelId) {
  emit(channelHandler,
       {L2CAP_EVENT_CAN_SEND_NOW, 0, static_cast<uint8_t>(channelId),
        static_cast<uint8_t>(channelId >> 8)});
}
void completeL2cap() {
  assert(borrowedSdu);
  sentL2cap.emplace_back(borrowedSdu, borrowedSdu + borrowedSize);
  borrowedSdu = nullptr;
  if (l2capRequested) {
    l2capRequested = false;
    canSend(cid);
  }
}
void completeGattRequest() {
  assert(notifyCallback);
  auto* callback = notifyCallback;
  notifyCallback = nullptr;
  gattReady = true;
  BluetoothLock lock;
  callback->callback(callback->context);
}
void connectLe() {
  std::vector<uint8_t> event(21);
  event[0] = HCI_EVENT_LE_META;
  event[2] = HCI_SUBEVENT_LE_CONNECTION_COMPLETE;
  little_endian_store_16(event.data(), 4, connection);
  little_endian_store_16(event.data(), 14, 6);
  emit(hciHandler, event);
}
void connectGatt(uint16_t handle = connection) {
  std::vector<uint8_t> event(11);
  event[0] = ATT_EVENT_CONNECTED;
  little_endian_store_16(event.data(), 9, handle);
  emit(attHandler, event);
}
void updateConnection(uint16_t handle, uint16_t interval) {
  std::vector<uint8_t> event(12);
  event[0] = HCI_EVENT_LE_META;
  event[2] = HCI_SUBEVENT_LE_CONNECTION_UPDATE_COMPLETE;
  little_endian_store_16(event.data(), 4, handle);
  little_endian_store_16(event.data(), 6, interval);
  emit(hciHandler, event);
}
void incomingL2cap(uint16_t channelId = cid) {
  std::vector<uint8_t> event(19);
  event[0] = L2CAP_EVENT_CBM_INCOMING_CONNECTION;
  little_endian_store_16(event.data(), 9, connection);
  little_endian_store_16(event.data(), 11, bluetooth_transport::LE_PSM);
  little_endian_store_16(event.data(), 13, channelId);
  emit(channelHandler, event);
}
void openL2cap(uint16_t channelId = cid, uint16_t mtu = 512,
               uint8_t status = 0, uint16_t handle = connection) {
  std::vector<uint8_t> event(23);
  event[0] = L2CAP_EVENT_CBM_CHANNEL_OPENED;
  event[2] = status;
  little_endian_store_16(event.data(), 10, handle);
  little_endian_store_16(event.data(), 15, channelId);
  little_endian_store_16(event.data(), 21, mtu);
  emit(channelHandler, event);
}
int write(uint16_t attribute, std::vector<uint8_t> value,
          uint16_t handle = connection,
          uint16_t transaction = ATT_TRANSACTION_MODE_NONE,
          uint16_t offset = 0) {
  BluetoothLock lock;
  return service->write_callback(handle, attribute, transaction, offset,
                                 value.data(), value.size());
}
void disconnect(uint16_t handle = connection) {
  if (handle == connection) {
    // BTstack releases per-connection callback lists and SDUs on disconnect.
    borrowedSdu = nullptr;
    notifyCallback = nullptr;
    l2capRequested = false;
  }
  emit(hciHandler,
       {HCI_EVENT_DISCONNECTION_COMPLETE, 0, 0, static_cast<uint8_t>(handle),
        static_cast<uint8_t>(handle >> 8), 0x13});
}
void receive(std::initializer_list<uint8_t> bytes) {
  std::vector<uint8_t> value(bytes);
  BluetoothLock lock;
  channelHandler(L2CAP_DATA_PACKET, cid, value.data(), value.size());
}
void control(uint16_t seq, uint8_t ctrl = 1) {
  receive({static_cast<uint8_t>(seq >> 8), static_cast<uint8_t>(seq), ctrl, 0, 0});
}
void rename(uint16_t seq, const std::string& name) {
  std::vector<uint8_t> value(wpilib_protocol::PACKET_HEADER_SIZE + 1 + name.size());
  uint16ToNetwork(seq, reinterpret_cast<char*>(value.data()));
  uint16ToNetwork(wpilib_protocol::CONTROL_DEVICE_NAME,
                  reinterpret_cast<char*>(value.data()), 3);
  value[5] = name.size();
  std::copy(name.begin(), name.end(), value.begin() + 6);
  BluetoothLock lock;
  channelHandler(L2CAP_DATA_PACKET, cid, value.data(), value.size());
}
}  // namespace

// Fake implementations keep the actual library signatures checked by C++.
extern "C" {
uint16_t att_db_util_add_characteristic_uuid128(const uint8_t* uuid, uint16_t properties,
                                                uint8_t readPermission,
                                                uint8_t writePermission,
                                                uint8_t*, uint16_t) {
  static uint16_t handle = 10;
  requireBluetoothLock();
  assert(properties & ATT_PROPERTY_DYNAMIC);
  assert(readPermission == ATT_SECURITY_NONE);
  assert(writePermission == ATT_SECURITY_NONE);
  const char* ids[] = {bluetooth_transport::GATT_CONTROL_CHARACTERISTIC_UUID,
                       bluetooth_transport::GATT_STATUS_CHARACTERISTIC_UUID,
                       bluetooth_transport::GATT_PSM_CHARACTERISTIC_UUID};
  const uint16_t masks[] = {ATT_PROPERTY_WRITE_WITHOUT_RESPONSE,
                            ATT_PROPERTY_NOTIFY, ATT_PROPERTY_READ};
  unsigned index = (handle - 10) / 3;
  assert(index < 3 && !std::memcmp(uuid, UUID(ids[index]).getUuid(), 16));
  assert(properties == (masks[index] | ATT_PROPERTY_DYNAMIC));
#ifdef XRP_TEST_NO_METADATA
  if (index == 2) return 0;
#endif
  handle += 3;
  return handle;
}
void little_endian_store_16(uint8_t* buffer, uint16_t pos, uint16_t value) {
  buffer[pos] = value;
  buffer[pos + 1] = value >> 8;
}
uint16_t little_endian_read_16(const uint8_t* buffer, int pos) {
  return buffer[pos] | (static_cast<uint16_t>(buffer[pos + 1]) << 8);
}
void reverse_128(const uint8_t* source, uint8_t* dest) {
  std::reverse_copy(source, source + 16, dest);
}
unsigned stateQueries = 0;
uint8_t advType = 0;
int linkLimit = 1;
bool hci_can_send_command_packet_now() { return true; }
uint8_t hci_send_cmd(const hci_cmd_t* command, ...) {
  requireBluetoothLock();
  assert(command->opcode == 0x201c && command->format[0] == 0);
  ++stateQueries;
  return 0;
}
void gap_set_max_number_peripheral_connections(int count) {
  requireBluetoothLock();
  assert(count == 1 || (count == 2 && (advType == 2 || advType == 3)));
  linkLimit = count;
}
void gap_advertisements_set_params(uint16_t low, uint16_t high, uint8_t type,
                                   uint8_t, bd_addr_t, uint8_t, uint8_t) {
  requireBluetoothLock();
  assert(!BTstack.advertising);
  assert(low == high && low == (type ? 1600 : 0x30));
  advType = type;
}

HCI_STATE hci_get_state() {
  requireBluetoothLock();
#ifdef XRP_TEST_HCI
  if (useHci) return radio_state();
#endif
  return HCI_STATE_WORKING;
}
int hci_power_control(HCI_POWER_MODE mode) {
  requireBluetoothLock();
#ifdef XRP_TEST_HCI
  if (useHci) return radio_power(mode);
#endif
  (void)mode;
  std::abort();
}
void hci_add_event_handler(
    btstack_packet_callback_registration_t* registration) {
  requireBluetoothLock();
  hciHandler = registration->callback;
}
void l2cap_add_event_handler(btstack_packet_callback_registration_t*) {
  requireBluetoothLock();
}
void att_server_register_packet_handler(btstack_packet_handler_t handler) {
  requireBluetoothLock();
  attHandler = handler;
}
void att_server_register_service_handler(att_service_handler_t* handler) {
  requireBluetoothLock();
  service = handler;
}
uint16_t att_db_util_add_service_uuid16(uint16_t) {
  requireBluetoothLock();
  return 1;
}
uint16_t att_db_util_add_characteristic_uuid16(uint16_t, uint16_t, uint8_t,
                                               uint8_t, uint8_t*, uint16_t) {
  requireBluetoothLock();
  return 2;
}
uint16_t att_read_callback_handle_blob(const uint8_t* blob, uint16_t size,
                                       uint16_t offset, uint8_t* buffer,
                                       uint16_t bufferSize) {
  if (!buffer) return size;
  if (offset > size) return 0;
  uint16_t count = std::min<uint16_t>(size - offset, bufferSize);
  std::memcpy(buffer, blob + offset, count);
  return count;
}
uint16_t att_server_get_mtu(hci_con_handle_t) {
  requireBluetoothLock();
  return attMtu;
}
int att_server_can_send_packet_now(hci_con_handle_t) {
  requireBluetoothLock();
  return gattReady;
}
uint8_t att_server_request_to_send_notification(
    btstack_context_callback_registration_t* callback, hci_con_handle_t) {
  requireBluetoothLock();
  if (gattRequestResult) return gattRequestResult;
  assert(!notifyCallback);  // A registration must never be inserted twice.
  notifyCallback = callback;
  if (inlineGatt) completeGattRequest();
  return ERROR_CODE_SUCCESS;
}
uint8_t att_server_notify(hci_con_handle_t, uint16_t, const uint8_t* data,
                          uint16_t size) {
  requireBluetoothLock();
  assert(gattReady);
  sentGatt.emplace_back(data, data + size);
  return ERROR_CODE_SUCCESS;
}
uint8_t l2cap_cbm_register_service(btstack_packet_handler_t handler, uint16_t psm,
                                   gap_security_level_t security) {
  assert(security == LEVEL_0);
  requireBluetoothLock();
  assert(psm == bluetooth_transport::LE_PSM);
  channelHandler = handler;
#ifdef XRP_TEST_NO_CHANNEL
  return ERROR_CODE_MEMORY_CAPACITY_EXCEEDED;
#endif
  return ERROR_CODE_SUCCESS;
}
uint8_t l2cap_cbm_accept_connection(uint16_t channelId, uint8_t*, uint16_t, uint16_t) {
  requireBluetoothLock();
  ++accepts;
  if (inlineOpen) openL2cap(channelId);
  return ERROR_CODE_SUCCESS;
}
uint8_t l2cap_cbm_decline_connection(uint16_t, uint16_t) {
  requireBluetoothLock();
  ++declines;
  return ERROR_CODE_SUCCESS;
}
bool l2cap_can_send_packet_now(uint16_t) {
  requireBluetoothLock();
  return !borrowedSdu;
}
uint8_t l2cap_request_can_send_now_event(uint16_t) {
  requireBluetoothLock();
  if (l2capRequestResult) return l2capRequestResult;
  l2capRequested = true;
  if (inlineL2cap) {
    assert(borrowedSdu);
    completeL2cap();
  }
  return ERROR_CODE_SUCCESS;
}
uint8_t l2cap_send(uint16_t, const uint8_t* data, uint16_t size) {
  requireBluetoothLock();
  assert(!borrowedSdu);
  borrowedSdu = data;
  borrowedSize = size;
  return ERROR_CODE_SUCCESS;
}
uint8_t l2cap_disconnect(uint16_t channelId) {
  ++channelCloses;
  closedChannel = channelId;
  requireBluetoothLock();
  return ERROR_CODE_SUCCESS;
}
uint16_t l2cap_cbm_available_credits(uint16_t) {
  requireBluetoothLock();
  return 0;
}
uint8_t gap_disconnect(hci_con_handle_t handle) {
  requireBluetoothLock();
  disconnectedHandle = handle;
  ++disconnectRequests;
#ifdef XRP_TEST_HCI
  if (useHci) {
    auto result = radio_disconnect(handle);
    if (rejectInline) {
      radio_status(ERROR_CODE_COMMAND_DISALLOWED);
    } else if (inlineDisconnect) {
      radio_status(0);
      radio_complete(handle, 0);
    }
    return result;
  }
#endif
  if (inlineDisconnect) disconnect(handle);
  return disconnectResult;
}
void gap_local_bd_addr(bd_addr_t address) {
  requireBluetoothLock();
  std::memset(address, 0, 6);
}
char* bd_addr_to_str(const bd_addr_t) {
  static char address[] = "00:00:00:00:00:00";
  return address;
}
}

int main() {
  using namespace bluetooth_transport;
  xrp::inputVoltageMeasureInit();

  // Identification is refreshed at boot only when the saved contents change.
  std::strcpy(CHIP_ID, "AAAA-BBBB");
  std::strcpy(BLUETOOTH_DEVICE_NAME, "WPIXRP-Bot");
  updateStatusFile();
  assert(LittleFS.writeOpens == 1);
  const auto identification = LittleFS.files.at("/status.txt");
  assert(identification.find("Version: test\n") != std::string::npos);
  assert(identification.find("Chip ID: AAAA-BBBB\n") != std::string::npos);
  assert(identification.find("Bluetooth Name: WPIXRP-Bot\n") !=
         std::string::npos);
  assert(identification.find("USB Serial at 115200 baud") != std::string::npos);
  assert(identification.find("Uptime") == std::string::npos);
  assert(identification.find("Packet Counters") == std::string::npos);
  auto writes = LittleFS.writeOpens;
  updateStatusFile();
  assert(LittleFS.writeOpens == writes);

  // Replace files with extra data, truncated contents, or a different version.
  auto oldVersion = identification;
  oldVersion.replace(oldVersion.find("test"), 4, "old!");
  for (const auto& stale : {identification + "extra data\n",
                            identification.substr(0, 20), oldVersion}) {
    LittleFS.files["/status.txt"] = stale;
    updateStatusFile();
    assert(LittleFS.writeOpens == ++writes);
    assert(LittleFS.files.at("/status.txt") == identification);
  }
  std::strcpy(BLUETOOTH_DEVICE_NAME, "WPIXRP-Renamed");
  updateStatusFile();
  assert(LittleFS.writeOpens == ++writes);
  assert(LittleFS.files.at("/status.txt").find("WPIXRP-Renamed\n") !=
         std::string::npos);
  updateStatusFile();
  assert(LittleFS.writeOpens == writes);

  begin("WPIXRP-1234567890123456789");
  const auto ad = advertisementDiagnostics();
  assert(ad.advertisingDataLength == 31 && !ad.advertisingDataOverflow);
  assert(ad.scanResponseDataLength == 24 && !ad.scanResponseDataOverflow);
  assert(std::memcmp(ad.advertisingData + 5, "WPIXRP-1234567890123456789",
                     26) == 0);
  assert(ad.scanResponseData[2] == 0x3f && ad.scanResponseData[17] == 0x7d);
  assert(!connected());
  // Runtime diagnostics must not write to the filesystem.
  for (int i = 0; i < 3; ++i) {
    testMicros += 11000000;
    loop();
    assert(LittleFS.writeOpens == writes);
  }
  connectGatt();
  assert(connected());
  const auto handles = connectionDiagnostics();
  const auto controlHandle = handles.gattControlValueHandle;
  const auto cccHandle = handles.gattStatusCccHandle;

  constexpr uint16_t psmHandle = 19;
  assert(cccHandle == 17 && service->start_handle == controlHandle);
#ifdef XRP_TEST_NO_METADATA
  assert(service->end_handle == cccHandle);
#else
  assert(service->end_handle == psmHandle);
#endif
  auto checkRead = [&](uint16_t peer) {
    uint8_t bytes[2] = {0xff, 0xff};
    auto read = service->read_callback;
    auto session = connectionSession();
    assert(read(peer + 1, psmHandle, 0, bytes, 2) == 0);
    assert(write(psmHandle, {0, 0}, peer) == ATT_ERROR_WRITE_NOT_PERMITTED);
#ifdef XRP_TEST_NO_METADATA
    assert(read(peer, psmHandle, 0, nullptr, 0) == 0);
#elif defined(XRP_TEST_NO_CHANNEL)
    assert(read(peer, psmHandle, 0, nullptr, 0) ==
           ATT_READ_ERROR_CODE_OFFSET + ATT_ERROR_INSUFFICIENT_RESOURCES);
#else
    assert(read(peer, psmHandle, 0, nullptr, 0) == 2);
    assert(read(peer, psmHandle, 0, bytes, 1) == 1 && bytes[0] == LE_PSM);
    assert(read(peer, psmHandle, 1, bytes + 1, 1) == 1 && bytes[1] == 0);
    assert(read(peer, psmHandle, 2, bytes, 2) == 0);
    assert(read(peer, psmHandle, 0, bytes, 2) == 2);
    assert(bytes[0] == LE_PSM && bytes[1] == 0);
#endif
    assert(read(peer, cccHandle, 0, bytes, 2) == 2 && !bytes[0] && !bytes[1]);
    assert(session == connectionSession() && !connectionDiagnostics().rxQueueUsed);
  };
  checkRead(connection);

  // A different computer can take over after disconnect without pressing USER.
  disconnect();
  assert(service->read_callback(connection, psmHandle, 0, nullptr, 0) == 0);
  constexpr uint16_t other = connection + 1;
  connectGatt(other);
  checkRead(other);
  assert(connected());
  assert(write(cccHandle, {1, 0}, other) == 0);
  assert(write(controlHandle, {0, 0, 1, 0, 0}, other) == 0);
  loop();
  assert(!xrp::testRobotEnabled);
  assert(write(controlHandle, {0, 1, 0, 0, 0}, other) == 0);
  loop();
  assert(stateQueries == 1);
  emit(hciHandler, {HCI_EVENT_COMMAND_COMPLETE, 0, 1, 0x1c, 0x20, 0});
  loop();
  assert(linkLimit == 1);
  emit(hciHandler, {HCI_EVENT_COMMAND_COMPLETE, 0, 1, 0x1c, 0x20, 0,
                    0, 0, 0, 0, 0, 0, 0, 0});
  loop();
  assert(linkLimit == 1);
  emit(hciHandler, {HCI_EVENT_COMMAND_COMPLETE, 0, 1, 0x1c, 0x20, 0,
                    0, 0, 0x30, 0, 0, 0, 0, 0});
  loop();
  assert(BTstack.advertising && linkLimit == 2 && advType == 2);
  assert(BTstack.advLength == 23 && BTstack.advData[0] == 22);
  assert(BTstack.scanData[0] == 27 && BTstack.scanData[1] == 9);
  assert(std::memcmp(BTstack.scanData + 2, ad.advertisingData + 5, 26) == 0);
  const auto firstSession = connectionSession();
  assert(write(controlHandle, {0, 2, 0, 2, 0, 8, 'T', 'a', 'b', 'l',
                               'e', ' ', '0', '7'}, other) == 0);
  loop();
  assert(BTstack.advLength == 31 && BTstack.advData[0] == 30);
  assert(BTstack.advData[1] == 0x21 && BTstack.advData[2] == 0x3f);
  assert(BTstack.advData[17] == 0x7d && BTstack.advData[18] == 1);
  assert(std::memcmp(BTstack.advData + 23, "Table 07", 8) == 0);
  assert(write(controlHandle, {0, 3, 0, 2, 0, 0}, other) == 0);
  loop();
  assert(BTstack.advLength == 23);
#ifdef XRP_BUSY_PROBE
  auto probe = [&](std::vector<uint8_t> args) {
    std::vector<uint8_t> packet{'X', 'P', 0, 0x10, 0};
    packet.insert(packet.end(), args.begin(), args.end());
    assert(write(controlHandle, packet, other) == 0);
    loop();
    assert(!xrp::testRobotEnabled);
  };
  for (uint8_t opcode : {6, 8, 10}) {
    emit(hciHandler, {HCI_EVENT_COMMAND_COMPLETE, 0, 1, opcode, 0x20, 0});
  }
  probe({2});
  assert(sentGatt.back() == std::vector<uint8_t>(
      {'X', 'P', 0, 0x20, 0, 0, 0x30, 1, 0, 0, 0, 0, 0, 0, 0}));
  probe({0});
  assert(!BTstack.advertising && linkLimit == 1 && advType == 0);
  probe({1, 'X'});
  assert(BTstack.advLength == 24);
#endif
  assert(write(controlHandle, {0, 4, 1, 0, 0}, other) == 0);
  loop();
  assert(xrp::testRobotEnabled);
  disconnect(other);
  loop();
  assert(BTstack.advertising && linkLimit == 1 && advType == 0);
  assert(std::memcmp(BTstack.advData, ad.advertisingData, 31) == 0);
  assert(!xrp::testRobotEnabled);
  connectGatt();

  loop();
  setClientLabel(firstSession, "stale", 5);
  assert(BTstack.advLength == 23);

  // Foreign peers and invalid writes cannot alter subscription or receive
  // state.
  connectGatt(connection + 1);
  assert(disconnectedHandle == connection + 1);
  assert(write(controlHandle, {1}, connection + 1) ==
         ATT_ERROR_WRITE_NOT_PERMITTED);
  assert(write(cccHandle, {1, 0}, connection + 1) ==
         ATT_ERROR_WRITE_NOT_PERMITTED);
  assert(write(cccHandle, {1}) == ATT_ERROR_INVALID_ATTRIBUTE_VALUE_LENGTH);
  assert(write(cccHandle, {1, 0, 0}) ==
         ATT_ERROR_INVALID_ATTRIBUTE_VALUE_LENGTH);
  assert(write(cccHandle, {2, 0}) == ATT_ERROR_VALUE_NOT_ALLOWED);
  assert(write(controlHandle, {1}, connection, ATT_TRANSACTION_MODE_ACTIVE) ==
         ATT_ERROR_REQUEST_NOT_SUPPORTED);
  assert(write(controlHandle, {1}, connection, ATT_TRANSACTION_MODE_NONE, 1) ==
         ATT_ERROR_INVALID_OFFSET);
  assert(write(controlHandle, {0, 0, 0, 0, 0}) == ATT_ERROR_WRITE_NOT_PERMITTED);
  assert(!connectionDiagnostics().gattNotificationsEnabled);
  assert(!sendPacket("abc", 3));
  assert(write(cccHandle, {1, 0}) == 0);
  assert(write(controlHandle, {0, 0, 0, 0, 0}) == 0);
  loop();
  updateConnection(connection, 6);
  updateConnection(connection + 1, 12);
  assert(connectionDiagnostics().connectionInterval == 6);
  {
    BluetoothLock lock;
    uint8_t value = 255;
    assert(service->read_callback(connection, cccHandle, 1, &value, 1) == 1);
    assert(value == 0);
  }
  assert(sendPacket("abc", 3) &&
         sentGatt.back() == std::vector<uint8_t>({'a', 'b', 'c'}));
  assert(!sendPacket(std::string(90, 'x').data(),
                     90));  // ATT MTU 92 -> payload 89.

  // Inline callbacks must not leave a phantom outstanding request.
  gattReady = false;
  inlineGatt = true;
  assert(sendPacket("inline", 6));
  assert(!connectionDiagnostics().txPending &&
         !connectionDiagnostics().txCanSendRequested);
  inlineGatt = false;
  gattReady = false;
  gattRequestResult = ERROR_CODE_UNKNOWN_CONNECTION_IDENTIFIER;
  assert(sendPacket("error", 5));
  assert(!connectionDiagnostics().txPending &&
         !connectionDiagnostics().txCanSendRequested);
  gattRequestResult = ERROR_CODE_SUCCESS;
  assert(sendPacket("old", 3));
  canSend(cid + 1);
  assert(connectionDiagnostics().txCanSendRequested);
  assert(write(cccHandle, {0, 0}) == 0);
  assert(write(controlHandle, {0, 1, 0, 0, 0}) == ATT_ERROR_WRITE_NOT_PERMITTED);
  loop();
  assert(!connectionDiagnostics().gattNotificationsEnabled);
  assert(!sendPacket("unsubscribed", 12));
  {
    BluetoothLock lock;
    uint8_t value[2] = {255, 255};
    assert(service->read_callback(connection, cccHandle, 0, value, 2) == 2);
    assert(value[0] == 0 && value[1] == 0);
  }
  assert(write(cccHandle, {1, 0}) == 0);
  assert(sendPacket("new",
                    3));  // Reuses the still-outstanding notification callback.
  completeGattRequest();
  assert(sentGatt.back() == std::vector<uint8_t>({'n', 'e', 'w'}));

  // Reserve the one receive buffer while an accepted channel is still opening.
  incomingL2cap();
  incomingL2cap(cid + 1);
  assert(accepts == 1 && declines == 1);
  openL2cap();
  control(2, 0);
  loop();  // An accepted L2CAP control selects it for status replies.
  auto l2capSession = connectionSession();
  assert(write(controlHandle, {0, 3, 1, 0, 0}) == 0);
  control(3, 0);
  assert(write(cccHandle, {0, 0}) == 0);
  assert(connectionSession() == l2capSession && connectionDiagnostics().rxQueueUsed == 1);
  loop();
  assert(!xrp::testRobotEnabled && wpilib_protocol::dsWatchdogActive());
  assert(write(cccHandle, {1, 0}) == 0);

  // BTstack borrows A across calls; coalescing B/C must not corrupt A.
  assert(sendPacket("AAAAA", 5));
  assert(sendPacket("BB", 2));
  assert(sendPacket("CCC", 3));
  assert(std::memcmp(borrowedSdu, "AAAAA", 5) == 0);
  canSend(cid + 1);  // An unrelated callback cannot clear the active request.
  assert(connectionDiagnostics().txCanSendRequested);
  completeL2cap();
  assert(sentL2cap.back() == std::vector<uint8_t>({'A', 'A', 'A', 'A', 'A'}));
  assert(borrowedSize == 3 && std::memcmp(borrowedSdu, "CCC", 3) == 0);
  inlineL2cap = true;
  assert(sendPacket("inline", 6));
  assert(!connectionDiagnostics().txPending &&
         !connectionDiagnostics().txCanSendRequested);
  inlineL2cap = false;
  l2capRequestResult = L2CAP_LOCAL_CID_DOES_NOT_EXIST;
  assert(sendPacket("error", 5));
  assert(!connectionDiagnostics().txPending &&
         !connectionDiagnostics().txCanSendRequested);
  l2capRequestResult = ERROR_CODE_SUCCESS;
  completeL2cap();

  // Reproduce the Linux capture: an L2CAP SDU is retained with no credits,
  // another status is pending, and the client falls back to GATT on the same
  // LE link without closing L2CAP. New replies must follow GATT controls.
  assert(sendPacket("L2 in flight", 12));
  assert(sendPacket("L2 pending", 10));
  assert(write(controlHandle, {0, 4, 0, 0, 0}) == 0);
  loop();
  control(2, 0);  // Stale on the abandoned channel.
  receive({0, 4, 0, 0, 1});  // Truncated motor field.
  loop();
  auto gattSentBeforeFallback = sentGatt.size();
  assert(sendPacket("GATT reply", 10));
  assert(sentGatt.size() == gattSentBeforeFallback + 1);
  assert(sentGatt.back() ==
         std::vector<uint8_t>({'G', 'A', 'T', 'T', ' ', 'r', 'e', 'p', 'l', 'y'}));
  assert(borrowedSize == 12 &&
         std::memcmp(borrowedSdu, "L2 in flight", 12) == 0);

  // A delayed callback from the abandoned transport must neither send the
  // wrong packet nor clear the new transport's outstanding callback.
  gattReady = false;
  assert(sendPacket("GATT pending", 12));
  completeL2cap();
  assert(connectionDiagnostics().txPending &&
         connectionDiagnostics().txCanSendRequested);
  assert(sentGatt.size() == gattSentBeforeFallback + 1);
  completeGattRequest();
  assert(sentGatt.back() == std::vector<uint8_t>(
         {'G', 'A', 'T', 'T', ' ', 'p', 'e', 'n', 'd', 'i', 'n', 'g'}));

  // Closing the abandoned CoC preserves the active GATT session, including
  // commands interleaved with unread L2CAP traffic.
  assert(write(controlHandle, {0, 5, 1, 0, 0}) == 0);
  loop();
  assert(xrp::testRobotEnabled);
  auto gattSession = connectionSession();
  auto identifies = xrp::testIdentifyCalls;
  control(20, 0);
  assert(write(controlHandle, {0, 6, 0, 0x40, 0}) == 0);
  control(21, 0);
  assert(write(controlHandle, {0, 7, 0, 0x40, 0}) == 0);
  emit(channelHandler, {L2CAP_EVENT_CHANNEL_CLOSED, 0, cid, 0});
  assert(connectionSession() == gattSession && disconnectedHandle != connection);
  assert(connectionDiagnostics().rxQueueUsed == 2);
  loop();
  assert(xrp::testRobotEnabled && xrp::testIdentifyCalls == identifies + 2);
  assert(BTstack.advertising && linkLimit == 2 && advType == 2);
  // An application can disconnect and resubscribe on the same LE link.
  // Flush even a queued disable so it cannot arm the next application.
  assert(write(controlHandle, {0, 8, 0, 0, 0}) == 0);
  assert(write(cccHandle, {0, 0}) == 0);
  assert(!sendPacket("unsubscribed", 12));
  assert(connectionSession() != gattSession && connectionDiagnostics().rxQueueUsed == 0);
  loop();
  assert(!xrp::testRobotEnabled && !wpilib_protocol::dsWatchdogActive());
  assert(write(controlHandle, {0, 0, 0, 0, 0}) == ATT_ERROR_WRITE_NOT_PERMITTED);
  testMicros += 600000;
  assert(write(cccHandle, {1, 0}) == 0);
  assert(write(controlHandle, {0, 1, 1, 0, 0}) == 0);
  loop();
  assert(!xrp::testRobotEnabled && !wpilib_protocol::dsWatchdogActive());
  assert(write(controlHandle, {0, 1, 0, 0, 0}) == 0);
  assert(write(controlHandle, {0, 2, 1, 0, 0}) == 0);
  loop();
  assert(xrp::testRobotEnabled);
  const auto session = connectionSession();
  incomingL2cap();
  openL2cap();

  // Also support returning to L2CAP while a GATT callback is still queued.
  gattReady = false;
  assert(sendPacket("old GATT", 8));
  control(7, 0);
  loop();
  assert(sendPacket("new L2", 6));
  assert(borrowedSize == 6 && std::memcmp(borrowedSdu, "new L2", 6) == 0);
  assert(sendPacket("L2 pending", 10));
  auto gattSentBeforeSwitchBack = sentGatt.size();
  completeGattRequest();
  assert(sentGatt.size() == gattSentBeforeSwitchBack);
  assert(connectionDiagnostics().txPending &&
         connectionDiagnostics().txCanSendRequested);
  completeL2cap();
  assert(borrowedSize == 10 &&
         std::memcmp(borrowedSdu, "L2 pending", 10) == 0);
  completeL2cap();
  ReceivedPacket rx;
  uint32_t readSession = session;
  auto acceptRaw = [](char*, int, uint64_t) { return true; };
  auto readRaw = [&] { return readPacket(readSession, rx, acceptRaw); };
  for (unsigned i = 0; i < 20; ++i) receive({static_cast<uint8_t>(i)});
  auto full = connectionDiagnostics();
  assert(full.rxQueueUsed == full.rxQueueDepth && full.rxPacketsDropped == 5);
  for (unsigned i = 0; i < full.rxQueueDepth; ++i) {
    assert(readRaw() == ReceiveResult::ACCEPTED && rx.size == 1 &&
           static_cast<unsigned char>(rx.data[0]) == i);
  }
  assert(readRaw() == ReceiveResult::EMPTY);
  receive({3, 4});
  disconnect(connection + 1);
  assert(connectionSession() == session && connected());
  disconnect();
  connectGatt();
  assert(connectionSession() != session && connected());
  assert(readRaw() == ReceiveResult::SESSION_CHANGED);
  assert(readRaw() == ReceiveResult::EMPTY);
  assert(!connectionDiagnostics().gattNotificationsEnabled);
  assert(!sendPacket("old subscription", 16));

  assert(readSession == connectionSession());

  // Closing the packet channel flushes queued controls and advances the
  // session even while the GATT bearer remains connected.
  incomingL2cap();
  openL2cap();
  receive({5});
  assert(readRaw() == ReceiveResult::ACCEPTED);
  assert(write(cccHandle, {1, 0}) == 0);
  assert(sendPacket("in flight", 9));
  assert(sendPacket("pending", 7));
  receive({6});
  assert(write(controlHandle, {0, 0, 0, 0, 0}) == 0);
  auto closingSession = connectionSession();
  borrowedSdu = nullptr;
  l2capRequested = false;
  emit(channelHandler, {L2CAP_EVENT_CHANNEL_CLOSED, 0, cid, 0});
  assert(connectionSession() != closingSession);
  assert(readRaw() == ReceiveResult::SESSION_CHANGED);
  assert(readRaw() == ReceiveResult::EMPTY);
  assert(!connectionDiagnostics().txPending);
  assert(sendPacket("GATT fallback", 13));
  assert(sentGatt.back() ==
         std::vector<uint8_t>({'G', 'A', 'T', 'T', ' ', 'f', 'a', 'l', 'l', 'b',
                               'a', 'c', 'k'}));
  // Exercise the real firmware loop through rapid L2CAP reconnects, with
  // reused handles/CIDs and without waiting for the 500 ms watchdog timeout.
  // Alternate LE-before-ATT and ATT-before-LE event ordering.
  for (uint16_t oldSeq : {100, 40000, 65535}) {
    disconnect();
    connectLe();
    checkRead(connection);
    connectGatt();
    incomingL2cap();
    openL2cap();
    control(static_cast<uint16_t>(oldSeq - 1), 0);
    control(oldSeq);
    loop();
    assert(xrp::testRobotEnabled && wpilib_protocol::dsWatchdogActive());
    auto oldSession = connectionSession();
    control(static_cast<uint16_t>(oldSeq + 1));  // Still queued at disconnect.
    assert(sendPacket("in flight", 9));
    assert(sendPacket("pending", 7));
    disconnect();
    connectGatt();
    checkRead(connection);
    connectLe();
    incomingL2cap();
    openL2cap();
    assert(connectionSession() != oldSession);
    assert(!connectionDiagnostics().txPending);
    assert(readRaw() == ReceiveResult::SESSION_CHANGED);
    assert(readRaw() == ReceiveResult::EMPTY);
    control(0, 0);
    loop();
    assert(!xrp::testRobotEnabled && wpilib_protocol::dsWatchdogActive());
    control(1);
    loop();
    assert(xrp::testRobotEnabled);
    sendData();
    completeL2cap();
    assert(sentL2cap.back()[2] == 1);
    disconnect();
    loop();
    assert(!xrp::testRobotEnabled && !wpilib_protocol::dsWatchdogActive());
  }

  // An idle link can outlive its channel, never its control session.
  auto closeChannel = [&] {
    borrowedSdu = nullptr;
    l2capRequested = false;
    emit(channelHandler, {L2CAP_EVENT_CHANNEL_CLOSED, 0, cid, 0});
  };
  auto assertSilent = [] {
    assert(!BTstack.advertising && linkLimit == 1 && advType == 0);
  };
  auto assertBusy = [] {
    assert(BTstack.advertising && linkLimit == 2 && advType == 2);
    assert(BTstack.advLength == 23 && BTstack.advData[1] == 0x21);
  };
  // An accepted reopen may still be waiting for BTstack to send its
  // response when the physical link reaches its release deadline.
  auto startRetention = [&] {
    disconnectedHandle = 0xffff;
    connectLe();
    incomingL2cap();
    openL2cap();
    control(0, 0);
    loop();
    assertBusy();
    closeChannel();
    loop();
    assertSilent();
    assert(!xrp::testRobotEnabled && !wpilib_protocol::dsWatchdogActive());
  };
  auto checkReleased = [&] {
    assert(!connected());
    assert(BTstack.advertising && linkLimit == 1 && advType == 0);
    assert(std::memcmp(BTstack.advData, ad.advertisingData, 31) == 0);
  };
#ifdef XRP_TEST_HCI
  useHci = true;
  radio_setup(hciHandler);
  auto advance = [](uint64_t us) {
    testMicros += us;
    loop();
  };
  auto start = [&] {
    radio_add(connection);
    startRetention();
    advance(300000);
  };
  auto terminal = [&] {
    assertSilent();
    assert(connected());
    connectGatt();
    assert(write(cccHandle, {1, 0}) == ATT_ERROR_WRITE_NOT_PERMITTED);
    assert(write(controlHandle, {0, 0, 0, 0, 0}) ==
           ATT_ERROR_WRITE_NOT_PERMITTED);
    const auto before = channelCloses;
    incomingL2cap();
    openL2cap();
    assert(channelCloses == before + 1);
    control(1, 0);
    control(2);
    checkRead(connection);
    assert(!connectionDiagnostics().l2capConnected);
    assert(!connectionDiagnostics().rxQueueUsed);
    assert(!xrp::testRobotEnabled && !wpilib_protocol::dsWatchdogActive());
    assertSilent();
  };
  auto commandStatus = [](uint8_t result) {
    BluetoothLock lock;
    radio_status(result);
  };
  auto complete = [](uint8_t result) {
    BluetoothLock lock;
    radio_complete(connection, result);
  };
  constexpr uint8_t failure = ERROR_CODE_UNSPECIFIED_ERROR;
  // With no command credit even a successful GAP call just queues the work.
  radio_credit(0);
  auto initial = disconnectRequests;
  start();
  advance(1000000);
  assert(disconnectRequests == initial + 1 && radio_sent() == 0);
  radio_credit(1);
  commandStatus(0);
  advance(59000000);
  assert(disconnectRequests == initial + 1 && radio_sent() == 1);
  terminal();
  complete(0);
  checkReleased();

  for (bool rejected : {true, false}) {
    auto sent = radio_sent();
    start();
    assert(radio_sent() == sent + 1);
    commandStatus(rejected ? failure : 0);
    if (!rejected) complete(failure);
    advance(49999);
    terminal();
    assert(radio_sent() == sent + 1);
    advance(1);
    assert(radio_sent() == sent + 2);
    complete(failure);  // stale failure before retry status
    commandStatus(0);
    advance(1000000);
    assert(radio_sent() == sent + 2);
    terminal();
    complete(0);
    checkReleased();
  }

  // A rejection delivered inside gap_disconnect must survive its return.
  rejectInline = true;
  start();
  rejectInline = false;
  auto priorSent = radio_sent();
  advance(50000);
  assert(radio_sent() == priorSent + 1);
  commandStatus(0);
  complete(0);
  checkReleased();

  start();
  commandStatus(failure);
  complete(0);  // peer leaves during backoff
  auto count = radio_sent();
  advance(100000);
  assert(radio_sent() == count);
  checkReleased();

  start();
  complete(0);  // peer leaves before status
  checkReleased();
  radio_add(connection);
  connectLe();
  commandStatus(failure);  // previous generation
  incomingL2cap();
  openL2cap();
  control(1);
  loop();
  assert(!xrp::testRobotEnabled);
  control(2, 0);
  control(3);
  loop();
  assert(xrp::testRobotEnabled);
  assertBusy();
  closeChannel();
  loop();
  inlineDisconnect = true;
  advance(300000);
  inlineDisconnect = false;
  checkReleased();

  // Three explicit failures, then the real halt timer and HCI Reset.
  auto resets = radio_resets();
  count = radio_sent();
  start();
  for (unsigned delay : {50000, 100000}) {
    commandStatus(failure);
    advance(delay - 1);
    assert(radio_sent() == ++count);
    terminal();
    advance(1);
  }
  commandStatus(0);
  complete(failure);
  loop();
  terminal();
  assert(radio_state() == HCI_STATE_HALTING);
  {
    BluetoothLock lock;
    radio_tick();
  }
  assert(radio_state() == HCI_STATE_OFF && radio_sent() == count + 1);
  terminal();  // synthetic shutdown cleanup must not release the gate
  loop();
  assert(radio_resets() == resets + 1);
  terminal();
  {
    BluetoothLock lock;
    radio_boot(0);
  }
  checkReleased();
  // Same handle is usable again. Lose the next status, then reject Reset.
  // Even if BTstack reports WORKING, keep the terminal gate closed.
  count = radio_sent();
  start();
  advance(64000000);
  assert(radio_sent() == count + 1);
  {
    BluetoothLock lock;
    radio_tick();
  }
  loop();
  assert(radio_resets() == resets + 2);
  {
    BluetoothLock lock;
    radio_boot(failure);
  }
  terminal();
  const auto boots = rp2040.restarts;
  const auto saves = LittleFS.writeOpens;
  advance(9999999);
  assert(rp2040.restarts == boots);
  advance(1);
  assert(rp2040.restarts == boots + 1 && LittleFS.writeOpens == saves);
  terminal();
  return 0;
#endif
  for (bool success : {true, false}) {
    startRetention();
    const auto session = connectionSession();
    const auto requests = disconnectRequests;
    const auto closes = channelCloses;
    // Two failed attempts extend the grace even without metadata support.
    testMicros += 250000;
    incomingL2cap(cid + 1);
    openL2cap(cid + 1, 512, 1);
    testMicros += 100000;
    incomingL2cap(cid + 2);
    openL2cap(cid + 2, 512, 1);
    testMicros += 99000;
    const auto accepted = accepts;
    incomingL2cap();  // 449 ms
    loop();
    assert(accepts == accepted + 1 && disconnectRequests == requests);
    testMicros += 1000;
    loop();  // 450 ms
    assert(disconnectedHandle == connection && disconnectRequests == requests + 1);
    testMicros += 100;
    openL2cap(cid, 512, success ? 0 : 1);  // 450.1 ms
    loop();
    assert(!connectionDiagnostics().l2capConnected);
    assert(channelCloses == closes + success);
    if (success) assert(closedChannel == cid);
    assertSilent();
    control(1, 0);
    control(2);
    canSend(cid);
    assert(!connectionDiagnostics().rxQueueUsed);
    checkRead(connection);
    for (int i = 0; i < 3; ++i) {
      testMicros += 500000;
      loop();
      assertSilent();
      assert(connected() && connectionSession() == session);
      assert(!xrp::testRobotEnabled && !wpilib_protocol::dsWatchdogActive());
      assert(disconnectRequests == requests + 1);
    }
    disconnect();
    checkReleased();
  }

  startRetention();
  const auto requests = disconnectRequests;
  testMicros += 300000;
  loop();
  const auto declined = declines;
  incomingL2cap();
  assert(declines == declined + 1);
  connectGatt();
  assert(write(cccHandle, {1, 0}) == ATT_ERROR_WRITE_NOT_PERMITTED);
  assert(write(controlHandle, {0, 0, 0, 0, 0}) == ATT_ERROR_WRITE_NOT_PERMITTED);
  assert(write(cccHandle, {0, 0}) == 0);
  checkRead(connection);
  emit(hciHandler, {BTSTACK_EVENT_STATE, 0, HCI_STATE_WORKING});
  loop();
  assertSilent();
  assert(!connectionDiagnostics().gattNotificationsEnabled);
  assert(disconnectRequests == requests + 1);
  disconnect();
  checkReleased();

  // Same LE handle, new session. An old completion or close must not
  // consume the new reservation or end the new channel.
  connectLe();
  incomingL2cap();
  auto priorCloses = channelCloses;
  openL2cap(cid, 512, 1, other);
  openL2cap(cid, 512, 0, other);
  assert(!connectionDiagnostics().l2capConnected && channelCloses == priorCloses);
  openL2cap(cid + 1);
  openL2cap(cid + 1, 512, 1);
  openL2cap();
  emit(channelHandler, {L2CAP_EVENT_CHANNEL_CLOSED, 0, cid + 1, 0});
  control(1);
  loop();
  assertBusy();
  assert(!xrp::testRobotEnabled);
  control(2, 0);
  control(3);
  loop();
  assert(xrp::testRobotEnabled && connectionDiagnostics().l2capConnected);
  disconnect();
  loop();
  checkReleased();

  // A rejected GAP request may be retried. Already in progress must not
  // be retried, and completion can run synchronously inside gap_disconnect.
  startRetention();
  auto attempts = disconnectRequests;
  disconnectResult = ERROR_CODE_MEMORY_CAPACITY_EXCEEDED;
  testMicros += 300000;
  loop();
  assert(disconnectRequests == attempts + 1);
  assert(write(cccHandle, {1, 0}) == ATT_ERROR_WRITE_NOT_PERMITTED);
  checkRead(connection);
  disconnectResult = ERROR_CODE_COMMAND_DISALLOWED;
  testMicros += 50000;
  loop();
  loop();
  assert(disconnectRequests == attempts + 2);
  assertSilent();
  disconnectResult = ERROR_CODE_SUCCESS;
  disconnect();
  checkReleased();
  startRetention();
  inlineDisconnect = true;
  testMicros += 300000;
  loop();
  inlineDisconnect = false;
  checkReleased();
  connectLe();
  inlineOpen = true;
  incomingL2cap();
  inlineOpen = false;
  loop();
  assert(connectionDiagnostics().l2capConnected);
  assertBusy();
  disconnect();
  loop();

  // No returning client. The host need not close the physical connection.
  disconnectedHandle = 0xffff;
  connectLe();
  incomingL2cap();
  openL2cap();
  control(0, 0);
  loop();
  assertBusy();
  closeChannel();
  assertSilent();
  testMicros += 100000;
  loop();
  assertSilent();
  testMicros += 199999;
  loop();
  assert(disconnectedHandle == 0xffff);
  assertSilent();
  ++testMicros;
  loop();
  assert(disconnectedHandle == connection);
  assertSilent();  // Disconnect requested but the link is still up.
  loop();
  assertSilent();
  disconnect();
  loop();
  assert(BTstack.advertising && linkLimit == 1 && advType == 0);
  assert(std::memcmp(BTstack.advData, ad.advertisingData, 31) == 0);

#if !defined(XRP_TEST_NO_METADATA) && !defined(XRP_TEST_NO_CHANNEL)
  // A client reading metadata repeatedly without opening cannot pin the link.
  disconnectedHandle = 0xffff;
  connectLe();
  incomingL2cap();
  openL2cap();
  loop();
  assertBusy();
  closeChannel();
  for (int i = 0; i < 4; ++i) {
    testMicros += 100000;
    checkRead(connection);
    loop();
    assertSilent();
    assert(disconnectedHandle == 0xffff);
  }
  testMicros += 50000;
  loop();
  assert(disconnectedHandle == connection);
  disconnect();
#endif

  disconnectedHandle = 0xffff;
  connectLe();
  incomingL2cap();
  openL2cap();
  control(40, 0);
  control(41);
  loop();
  assert(xrp::testRobotEnabled);
  auto oldGeneration = connectionSession();
  control(42);
  assert(sendPacket("old", 3));
  assert(sendPacket("queued", 6));
  closeChannel();
  canSend(cid);
  assert(connectionSession() != oldGeneration);
  assert(!connectionDiagnostics().txPending && !connectionDiagnostics().rxQueueUsed);
  loop();
  assert(!xrp::testRobotEnabled && !wpilib_protocol::dsWatchdogActive());
  testMicros += 280000;
  checkRead(connection);
#if !defined(XRP_TEST_NO_METADATA) && !defined(XRP_TEST_NO_CHANNEL)
  testMicros += 50000;
  loop();
#endif
  assert(disconnectedHandle == 0xffff);
  incomingL2cap();
  openL2cap();
  control(43);
  loop();
  assertBusy();
  assert(!xrp::testRobotEnabled);
  control(0, 0);
  control(1);
  loop();
  assert(xrp::testRobotEnabled);
  testMicros += 210000;
  loop();
  assert(disconnectedHandle == 0xffff);
  closeChannel();
  loop();
  // Failed reopen and stale success cannot pin the link.
  incomingL2cap();
  loop();
  assertSilent();
  openL2cap(cid, 512, 1);
  openL2cap();
  testMicros += 299999;
  loop();
  assertSilent();
  assert(disconnectedHandle == 0xffff);
  ++testMicros;
  loop();
  assert(disconnectedHandle == connection);
  disconnect();
  disconnectedHandle = 0xffff;
  connectLe();
  incomingL2cap();
  openL2cap();
  closeChannel();
  disconnect();
  connectLe();  // Explicit release and reuse of the handle.
  testMicros += 600000;
  loop();
  assert(disconnectedHandle == 0xffff);
  incomingL2cap();
  openL2cap();
  closeChannel();
  assert(write(cccHandle, {1, 0}) == 0);
  loop();
  assertBusy();
  testMicros += 600000;
  loop();
  assert(disconnectedHandle == 0xffff);
  disconnect();
  loop();

  connectLe();
  incomingL2cap();
  openL2cap();
  control(99, 0);
  control(100);
  loop();
  assert(xrp::testRobotEnabled);
  assert(write(cccHandle, {1, 0}) == 0);
  auto channelSession = connectionSession();
  control(101);  // Must be flushed when just the L2CAP channel closes.
  emit(channelHandler, {L2CAP_EVENT_CHANNEL_CLOSED, 0, cid, 0});
  incomingL2cap();
  openL2cap();
  assert(connectionSession() != channelSession);
  control(0, 0);
  loop();
  assert(!xrp::testRobotEnabled && wpilib_protocol::dsWatchdogActive());

  // A stalled USB reader and a full log queue cannot prevent motor commands
  // from being processed or prevent the watchdog from disabling outputs.
  testUsbConnected = true;
  testUsbSpace = 0;
  for (size_t i = 0; i < debug_log::QUEUE_CAPACITY; ++i) {
    debug_log::print("x");
  }
  auto droppedLogs = debug_log::counters().dropped;
  debug_log::println("stalled reader");
  assert(debug_log::counters().dropped == droppedLogs + 1);
  auto usbWrites = testUsbWrites;
  receive({0, 1, 1, 0, 1, 0, 127});  // Enable and set motor 0 to 127.
  loop();
  assert(xrp::testRobotEnabled && xrp::testPwm[0] == 127.0 / 255.0);
  assert(wpilib_protocol::dsWatchdogActive());
  assert(testUsbWrites == usbWrites);
  testMicros += 600000;
  loop();
  assert(!xrp::testRobotEnabled && !xrp::testImuEnabled);
  assert(!wpilib_protocol::dsWatchdogActive() && testUsbWrites == usbWrites);

  // USB drain happens after watchdog shutdown, even when the sink recovers.
  testUsbSpace = 256;
  testDuringUsbWrite = [] {
    assert(!xrp::testRobotEnabled && !xrp::testImuEnabled);
  };
  loop();
  testDuringUsbWrite = nullptr;
  assert(testUsbWrites == usbWrites + 1);
  testUsbConnected = false;

  // A queued control has only the time remaining from its radio receipt.
  auto enables = xrp::testEnableCalls;
  control(10);
  testMicros += 500000;
  loop();
  assert(xrp::testEnableCalls == enables && !wpilib_protocol::dsWatchdogActive());
  control(10);  // Expired controls do not consume their sequence.
  testMicros += 60000;
  loop();
  char timing[4];
  wpilib_protocol::writeTimingData(timing);
  assert(networkToUInt16(timing) == 10 && networkToUInt16(timing, 2) == 6000);
  testMicros += 439999;
  loop();
  assert(xrp::testRobotEnabled && wpilib_protocol::dsWatchdogActive());
  testMicros++;
  loop();
  assert(!xrp::testRobotEnabled && !wpilib_protocol::dsWatchdogActive());

  // Test the status encoder path in main.cpp, including signed wrap and the
  // invalid period sentinel before left-encoder direction reversal.
  xrp::testUserButton = true;
  xrp::testEncoderCount = INT32_MIN;
  testAnalogValue = 2048;
  sendData();
  completeL2cap();
  auto* status = reinterpret_cast<char*>(sentL2cap.back().data());
  assert(status[37] == 1 && status[38] == 1);  // USER is DIO 0.
  assert(networkToInt32(status, 5) == INT32_MIN);
  assert(networkToUInt32(status, 9) == UINT32_MAX);
  assert((networkToUInt16(status, 3) & wpilib_protocol::STATUS_INPUT_VOLTAGE) != 0);
  // No external analog sensors: VIN follows encoders, DIO, gyro and accel.
  assert(networkToUInt16(status, 5 + 32 + 2 + 24 + 12) == 6652);
  assert(sentL2cap.back().size() == 81);
  assert(LittleFS.writeOpens == writes);

  // All sensors fit in one packet, with voltage immediately before timing.
  xrp::testUserButton = false;
  xrp::testReflectanceInitialized = true;
  xrp::testRangefinderInitialized = true;
  sendData();
  completeL2cap();
  status = reinterpret_cast<char*>(sentL2cap.back().data());
  assert(status[38] == 0);
  assert(sentL2cap.back().size() == 87);
  assert(networkToUInt16(status, 3) == 0x0fff);
  assert(networkToUInt16(status, 81) == 6652);
  assert(networkToUInt16(status, 83) == 0);
  assert(networkToUInt16(status, 85) == wpilib_protocol::INVALID_CONTROL_RX_AGE_10_US);

  // Identify works while disabled and its ACK does not interrupt telemetry.
  auto normalStatusSize = sentL2cap.back().size();
  auto identifyCalls = xrp::testIdentifyCalls;
  receive({0x12, 0x34, 1, 0x40, 0});
  loop();
  receive({0x12, 0x34, 1, 0x40, 0});
  loop();
  assert(xrp::testIdentifyCalls == identifyCalls + 1);
  assert(!xrp::testRobotEnabled && !wpilib_protocol::dsWatchdogActive());
  assert(!_restartRequested && LittleFS.writeOpens == writes);
  sendData();
  completeL2cap();
  assert(sentL2cap.back().size() == normalStatusSize + 5);
  assert(sentL2cap.back().size() == 92);
  status = reinterpret_cast<char*>(sentL2cap.back().data());
  auto statusMask = networkToUInt16(status, 3);
  assert((statusMask & wpilib_protocol::STATUS_COMMAND_ACK) != 0);
  assert((statusMask & wpilib_protocol::STATUS_ENCODER_0) != 0);
  assert((statusMask & wpilib_protocol::STATUS_TIMING) != 0);
  auto ackOffset = sentL2cap.back().size() - 5;
  assert(networkToUInt16(status, ackOffset) == 0x1234);
  assert(networkToUInt16(status, ackOffset + 2) == wpilib_protocol::CONTROL_IDENTIFY);
  assert(status[ackOffset + 4] == wpilib_protocol::COMMAND_ACK_SUCCESS);
  testMicros += 500000;
  sendData();
  completeL2cap();
  assert(sentL2cap.back().size() == normalStatusSize);
  assert(!wpilib_protocol::commandAckPending());

  // Each new ACK gets the full repeat interval, including a new command near
  // expiry of a previous NACK. Failed saves must leave outputs disabled.
  disconnect();
  connectLe();
  incomingL2cap();
  openL2cap();
  std::strcpy(DEFAULT_BLUETOOTH_NAME_SUFFIX, "AAAA-BBBB");
  wpilib_protocol::setDeviceNameHandler(handleBluetoothDeviceNameRequest);
  control(0, 0);
  control(1);
  loop();
  LittleFS.failOpen = true;
  rename(2, "FailedSave");
  loop();
  assert(!xrp::testRobotEnabled && !_restartRequested);
  assert(shouldSendCommandAck(millis()));
  testMicros += 490000;
  LittleFS.failOpen = false;
  control(3);
  loop();
  assert(xrp::testRobotEnabled);
  auto enableCalls = xrp::testEnableCalls;
  testBeforeFileWrite = [] {
    assert(!xrp::testRobotEnabled && !xrp::testImuEnabled);
    assert(!testInterruptsEnabled);
  };
  // A suffix beginning with WPIXRP- must not lose a second prefix.
  rename(4, "WPIXRP-WPIXRP-Bot");
  control(5);  // A queued enable must not override rename's output shutdown.
  rename(6, "Ignored");
  loop();
  testBeforeFileWrite = nullptr;
  assert(_restartRequested && !xrp::testRobotEnabled);
  assert(xrp::testEnableCalls == enableCalls && testInterruptsEnabled);
  assert(loadConfiguration("AAAA-BBBB").bluetoothConfig.deviceNameSuffix ==
         "WPIXRP-Bot");
  assert(shouldSendCommandAck(millis()));
  testMicros += 20000;
  assert(shouldSendCommandAck(millis()));  // Past the original NACK deadline.
  sendData();
  completeL2cap();
  status = reinterpret_cast<char*>(sentL2cap.back().data());
  assert(networkToUInt16(status, 3) == wpilib_protocol::STATUS_COMMAND_ACK);
  assert(networkToUInt16(status, 5) == 4);
  assert(status[9] == wpilib_protocol::COMMAND_ACK_SUCCESS);
  testMicros = _restartAtMs * 1000;
  loop();
  assert(rp2040.restarts == 1 && !xrp::testRobotEnabled);
  assert(!shouldSendCommandAck(millis()));
  disconnect();
  std::puts("transport and firmware loop tests passed");
}
