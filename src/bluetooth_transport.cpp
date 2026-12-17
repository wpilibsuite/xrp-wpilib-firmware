#include "debug_log.h"

#include "bluetooth_transport.h"

#include <Arduino.h>
#include <BTstackLib.h>
#include <BluetoothLock.h>
#include <stdint.h>
#include <string.h>

extern "C" {
#include "ble/att_db_util.h"
#include "ble/att_server.h"
#include "bluetooth.h"
#include "bluetooth_data_types.h"
#include "btstack_event.h"
#include "btstack_util.h"
#include "gap.h"
#include "hci.h"
#include "l2cap.h"
}

#include "busy_advertising.h"

namespace bluetooth_transport {
namespace {

constexpr uint8_t RX_QUEUE_DEPTH = 16;
constexpr uint16_t INITIAL_CREDITS = L2CAP_LE_AUTOMATIC_CREDITS;
constexpr uint16_t DEFAULT_GATT_PAYLOAD_MTU = 20;
constexpr uint16_t CONNECTION_SUPERVISION_TIMEOUT = 200;  // 2 seconds.

enum class Transport : uint8_t {
  TRANSPORT_NONE,
  TRANSPORT_L2CAP,
  TRANSPORT_GATT,
};

struct PacketSlot {
  uint64_t receivedAtUs;
  uint16_t size = 0;
  Transport transport;
  char data[MAX_PACKET_SIZE];
};

PacketSlot rxQueue[RX_QUEUE_DEPTH];
uint8_t rxWriteIndex = 0;
uint8_t rxReadIndex = 0;
bool rxOverflow = false;
uint32_t rxPacketsQueued = 0;
uint32_t rxPacketsDropped = 0;
uint8_t rxMaxQueueUsed = 0;

uint8_t l2capReceiveBuffer[MAX_PACKET_SIZE];
hci_con_handle_t leConnectionHandle = HCI_CON_HANDLE_INVALID;
uint16_t l2capChannelId = 0;
uint16_t pendingL2capChannelId = 0;
uint32_t connectionGeneration = 0;

// Allow a restarting client to rediscover the service on the same LE link.
// The control session ends at channel close, regardless of this deadline.
constexpr uint64_t IDLE_RELEASE_US = 300000;
constexpr uint64_t REOPEN_GRACE_US = 150000;
constexpr uint64_t DISCONNECT_BACKOFF_US = 50000;
constexpr uint8_t MAX_DISCONNECT_ATTEMPTS = 3;
// A missing event is not proof of failure. Allow two maximum LE supervision
// intervals before recovering the radio without duplicating a command.
constexpr uint64_t DISCONNECT_STALL_US = 64000000;
constexpr uint64_t RADIO_RESTART_TIMEOUT_US = 10000000;
enum class ReleasePhase : uint8_t {
  RETAINING,
  DISCONNECTING,
  RETRY,
  RECOVER,
  STOPPING,
  STARTING
};
struct IdleRelease {
  hci_con_handle_t handle = HCI_CON_HANDLE_INVALID;
  uint32_t generation = 0;
  uint64_t deadline = 0;
  uint64_t limit = 0;
  ReleasePhase phase = ReleasePhase::RETAINING;
  uint8_t attempts = 0;
  bool resetConfirmed = false;
};
IdleRelease idleRelease;
hci_con_handle_t l2capConnectionHandle = HCI_CON_HANDLE_INVALID;
uint16_t l2capRemoteMtu = MAX_PACKET_SIZE;

hci_con_handle_t gattConnectionHandle = HCI_CON_HANDLE_INVALID;
uint16_t gattControlValueHandle = 0;
uint16_t gattStatusValueHandle = 0;
uint16_t gattStatusCccHandle = 0;
uint16_t gattPsmValueHandle = 0;
bool l2capRegistered = false;
uint16_t gattPayloadMtu = DEFAULT_GATT_PAYLOAD_MTU;
bool gattNotificationsEnabled = false;

// BTstack borrows an L2CAP SDU until it finishes sending it. Keep that
// storage separate from the pending status, which may be coalesced at any time.
uint8_t l2capTxBuffer[MAX_PACKET_SIZE];
uint8_t txBuffer[MAX_PACKET_SIZE];
uint16_t txSize = 0;
uint32_t txPendingSinceMicros = 0;
bool txPending = false;
bool l2capCanSendRequested = false;
bool gattCanSendRequested = false;
Transport txTransport = Transport::TRANSPORT_NONE;
Transport activeTransport = Transport::TRANSPORT_NONE;

btstack_packet_callback_registration_t hciEventRegistration;
btstack_packet_callback_registration_t l2capEventRegistration;
att_service_handler_t gattServiceHandler{};
btstack_context_callback_registration_t gattNotifyRegistration;
AdvertisementDiagnostics advertisementInfo;
ConnectionDiagnostics connectionInfo;
char advertisedDeviceName[32];
// BTstack keeps pointers to advertisement data instead of copying it.
uint8_t advertisingDataBuffer[31];
uint8_t scanResponseDataBuffer[31];
uint8_t preferredConnectionParameters[8];

uint8_t nextQueueIndex(uint8_t index) {
  return static_cast<uint8_t>((index + 1) % RX_QUEUE_DEPTH);
}

uint8_t rxQueueUsed() {
  if (rxWriteIndex >= rxReadIndex) {
    return rxWriteIndex - rxReadIndex;
  }
  return static_cast<uint8_t>(RX_QUEUE_DEPTH - rxReadIndex + rxWriteIndex);
}

uint16_t gattNotificationConfiguration() {
  return gattNotificationsEnabled
             ? GATT_CLIENT_CHARACTERISTICS_CONFIGURATION_NOTIFICATION
             : 0;
}

void clearRxQueue() {
  busy_advertising::resetSession();
  rxWriteIndex = 0;
  rxReadIndex = 0;
  rxOverflow = false;
  rxMaxQueueUsed = 0;
}

// Closing an unused bearer must preserve packets from the controlling one.
void discardPacketsFrom(Transport transport) {
  uint8_t dest = rxReadIndex;
  for (uint8_t i = rxReadIndex; i != rxWriteIndex; i = nextQueueIndex(i)) {
    if (rxQueue[i].transport != transport) {
      if (dest != i) rxQueue[dest] = rxQueue[i];
      dest = nextQueueIndex(dest);
    }
  }
  rxWriteIndex = dest;
}

hci_con_handle_t effectiveGattHandle() {
  return gattConnectionHandle != HCI_CON_HANDLE_INVALID ? gattConnectionHandle
                                                        : leConnectionHandle;
}

uint16_t currentGattPayloadMtu() {
  hci_con_handle_t handle = effectiveGattHandle();
  if (handle != HCI_CON_HANDLE_INVALID) {
    uint16_t attMtu = att_server_get_mtu(handle);
    if (attMtu > 3) {
      gattPayloadMtu = attMtu - 3;
    } else if (attMtu > 0) {
      gattPayloadMtu = 0;
    }
  }
  return gattPayloadMtu;
}

void recordTxPendingDuration() {
  if (!txPending) {
    return;
  }

  uint32_t pendingDurationUs =
      static_cast<uint32_t>(micros() - txPendingSinceMicros);
  connectionInfo.lastTxPendingDurationUs = pendingDurationUs;
  if (pendingDurationUs > connectionInfo.maxTxPendingDurationUs) {
    connectionInfo.maxTxPendingDurationUs = pendingDurationUs;
  }
}

bool txCanSendRequested() {
  return (txTransport == Transport::TRANSPORT_L2CAP && l2capCanSendRequested) ||
         (txTransport == Transport::TRANSPORT_GATT && gattCanSendRequested);
}

void finishPendingTx() {
  recordTxPendingDuration();
  txPending = false;
  txTransport = Transport::TRANSPORT_NONE;
  txSize = 0;
  txPendingSinceMicros = 0;
  // Outstanding BTstack callbacks belong to their channel/connection, even
  // when this particular packet is discarded or another transport is selected.
}

void clearPendingTxFor(Transport transport) {
  if (txPending && txTransport == transport) {
    finishPendingTx();
  }
}

void recordConnectionParameters(uint16_t interval, uint16_t latency,
                                uint16_t supervisionTimeout) {
  connectionInfo.connectionInterval = interval;
  connectionInfo.connectionLatency = latency;
  connectionInfo.connectionSupervisionTimeout = supervisionTimeout;
}

bool queueIncomingPacket(const uint8_t* packet, uint16_t size,
                         Transport transport) {
  if (size == 0 || size > MAX_PACKET_SIZE) {
    ++rxPacketsDropped;
    return false;
  }

  uint8_t nextWrite = nextQueueIndex(rxWriteIndex);
  if (nextWrite == rxReadIndex) {
    rxOverflow = true;
    ++rxPacketsDropped;
    return false;
  }

  PacketSlot& slot = rxQueue[rxWriteIndex];
  slot.receivedAtUs = time_us_64();
  slot.transport = transport;
  memcpy(slot.data, packet, size);
  slot.size = size;
  rxWriteIndex = nextWrite;
  ++rxPacketsQueued;
  uint8_t used = rxQueueUsed();
  if (used > rxMaxQueueUsed) {
    rxMaxQueueUsed = used;
  }
  return true;
}

void clearL2capConnection() {
  l2capChannelId = 0;
  pendingL2capChannelId = 0;
  l2capCanSendRequested = false;
  l2capConnectionHandle = HCI_CON_HANDLE_INVALID;
  l2capRemoteMtu = MAX_PACKET_SIZE;
  clearPendingTxFor(Transport::TRANSPORT_L2CAP);
  if (activeTransport == Transport::TRANSPORT_L2CAP) {
    activeTransport = Transport::TRANSPORT_NONE;
  }
}

void endGattSubscription() {
  gattNotificationsEnabled = false;
  clearPendingTxFor(Transport::TRANSPORT_GATT);
  if (activeTransport == Transport::TRANSPORT_GATT) {
    // A host can retain the LE link across application reconnects.
    ++connectionGeneration;
    activeTransport = Transport::TRANSPORT_NONE;
    clearRxQueue();
  } else {
    discardPacketsFrom(Transport::TRANSPORT_GATT);
  }
}

void clearGattConnection() {
  gattConnectionHandle = HCI_CON_HANDLE_INVALID;
  gattCanSendRequested = false;
  gattNotificationsEnabled = false;
  gattPayloadMtu = DEFAULT_GATT_PAYLOAD_MTU;
  clearPendingTxFor(Transport::TRANSPORT_GATT);
  if (activeTransport == Transport::TRANSPORT_GATT) {
    activeTransport = Transport::TRANSPORT_NONE;
  }
}

bool canSendL2cap(size_t packetSize) {
  return l2capChannelId != 0 && packetSize <= l2capRemoteMtu;
}

bool canSendGatt(size_t packetSize) {
  hci_con_handle_t handle = effectiveGattHandle();
  return handle != HCI_CON_HANDLE_INVALID && gattNotificationsEnabled &&
         packetSize <= currentGattPayloadMtu();
}

bool packetFitsTransport(Transport transport, size_t packetSize) {
  switch (transport) {
    case Transport::TRANSPORT_L2CAP:
      return canSendL2cap(packetSize);
    case Transport::TRANSPORT_GATT:
      return canSendGatt(packetSize);
    default:
      return false;
  }
}

Transport selectTxTransport(size_t packetSize) {
  if (activeTransport != Transport::TRANSPORT_NONE) {
    return packetFitsTransport(activeTransport, packetSize)
               ? activeTransport
               : Transport::TRANSPORT_NONE;
  }

  if (canSendL2cap(packetSize)) {
    return Transport::TRANSPORT_L2CAP;
  }

  if (canSendGatt(packetSize)) {
    return Transport::TRANSPORT_GATT;
  }

  return Transport::TRANSPORT_NONE;
}

void addGapService(const char* deviceName) {
  att_db_util_add_service_uuid16(GAP_SERVICE_UUID);
  auto deviceNameBytes =
      const_cast<uint8_t*>(reinterpret_cast<const uint8_t*>(deviceName));
  att_db_util_add_characteristic_uuid16(
      GAP_DEVICE_NAME_UUID, ATT_PROPERTY_READ, ATT_SECURITY_NONE,
      ATT_SECURITY_NONE, deviceNameBytes, strlen(deviceName));

  little_endian_store_16(preferredConnectionParameters, 0,
                         PREFERRED_CONNECTION_INTERVAL_MIN);
  little_endian_store_16(preferredConnectionParameters, 2,
                         PREFERRED_CONNECTION_INTERVAL_MAX);
  little_endian_store_16(preferredConnectionParameters, 4,
                         PREFERRED_SLAVE_LATENCY);
  little_endian_store_16(preferredConnectionParameters, 6,
                         CONNECTION_SUPERVISION_TIMEOUT);
  att_db_util_add_characteristic_uuid16(
      GAP_PERIPHERAL_PREFERRED_CONNECTION_PARAMETERS_UUID, ATT_PROPERTY_READ,
      ATT_SECURITY_NONE, ATT_SECURITY_NONE, preferredConnectionParameters,
      sizeof(preferredConnectionParameters));
}

void updateGattPayloadMtu(uint16_t attMtu) {
  if (attMtu > 3) {
    gattPayloadMtu = attMtu - 3;
  } else {
    gattPayloadMtu = 0;
  }
}

void sendPendingL2capPacket() {
  if (!txPending || txTransport != Transport::TRANSPORT_L2CAP) {
    return;
  }

  if (l2capChannelId == 0) {
    return;
  }

  memcpy(l2capTxBuffer, txBuffer, txSize);
  uint8_t result = l2cap_send(l2capChannelId, l2capTxBuffer, txSize);
  connectionInfo.lastL2capSendResult = result;
  if (result == ERROR_CODE_SUCCESS) {
    ++connectionInfo.l2capPacketsSent;
  } else {
    ++connectionInfo.l2capSendDrops;
    debug_log::logLimited(debug_log::Error::L2CAP_SEND,
                          "[BT] L2CAP send failed: 0x%02x\n", result);
  }
  finishPendingTx();
}

void handleL2capCanSendNow(uint16_t eventChannelId) {
  ++connectionInfo.l2capCanSendCallbacks;

  if (eventChannelId != l2capChannelId) {
    return;
  }

  l2capCanSendRequested = false;
  sendPendingL2capPacket();
}

void sendPendingGattNotification() {
  if (!txPending || txTransport != Transport::TRANSPORT_GATT) {
    return;
  }

  hci_con_handle_t handle = effectiveGattHandle();
  if (handle == HCI_CON_HANDLE_INVALID || !gattNotificationsEnabled ||
      txSize > currentGattPayloadMtu()) {
    ++connectionInfo.gattNotificationDrops;
    finishPendingTx();
    return;
  }

  uint8_t result =
      att_server_notify(handle, gattStatusValueHandle, txBuffer, txSize);
  connectionInfo.lastGattNotifyResult = result;
  if (result == ERROR_CODE_SUCCESS) {
    ++connectionInfo.gattNotificationsSent;
  } else {
    ++connectionInfo.gattNotificationDrops;
    debug_log::logLimited(debug_log::Error::GATT_SEND,
                          "[BT] GATT notification send failed: 0x%02x\n", result);
  }
  finishPendingTx();
}

void handleGattCanSendNow(void* context) {
  ++connectionInfo.gattNotificationCallbacks;
  auto handle =
      static_cast<hci_con_handle_t>(reinterpret_cast<uintptr_t>(context));
  if (handle != effectiveGattHandle()) {
    return;
  }
  gattCanSendRequested = false;
  sendPendingGattNotification();
}

void requestCanSend() {
  if (!txPending || txCanSendRequested()) {
    return;
  }

  if (txTransport == Transport::TRANSPORT_L2CAP && l2capChannelId != 0) {
    if (l2cap_can_send_packet_now(l2capChannelId)) {
      ++connectionInfo.l2capImmediateSends;
      sendPendingL2capPacket();
      return;
    }

    // Both request APIs may invoke their callback before returning.
    l2capCanSendRequested = true;
    ++connectionInfo.l2capCanSendRequests;
    uint8_t result = l2cap_request_can_send_now_event(l2capChannelId);
    if (result != ERROR_CODE_SUCCESS) {
      l2capCanSendRequested = false;
      connectionInfo.lastL2capSendResult = result;
      ++connectionInfo.l2capSendDrops;
      finishPendingTx();
    }
    return;
  }

  hci_con_handle_t handle = effectiveGattHandle();
  if (txTransport == Transport::TRANSPORT_GATT &&
      handle != HCI_CON_HANDLE_INVALID && gattNotificationsEnabled) {
    if (att_server_can_send_packet_now(handle)) {
      ++connectionInfo.gattNotificationImmediateSends;
      sendPendingGattNotification();
      return;
    }

    gattNotifyRegistration.callback = &handleGattCanSendNow;
    gattNotifyRegistration.context =
        reinterpret_cast<void*>(static_cast<uintptr_t>(handle));
    gattCanSendRequested = true;
    ++connectionInfo.gattNotificationRequests;
    uint8_t result = att_server_request_to_send_notification(
        &gattNotifyRegistration, handle);
    connectionInfo.lastGattNotifyRequestResult = result;
    if (result != ERROR_CODE_SUCCESS &&
        result != ERROR_CODE_COMMAND_DISALLOWED) {
      gattCanSendRequested = false;
      debug_log::logLimited(debug_log::Error::GATT_REQUEST,
                            "[BT] GATT notification request failed: 0x%02x\n",
                            result);
      ++connectionInfo.gattNotificationDrops;
      finishPendingTx();
    }
  }
}

bool appendAdField(uint8_t* data, uint8_t& pos, uint8_t type,
                   const uint8_t* value, uint8_t valueSize) {
  if (pos + valueSize + 2 > 31) {
    return false;
  }

  data[pos++] = valueSize + 1;
  data[pos++] = type;
  memcpy(&data[pos], value, valueSize);
  pos += valueSize;

  return true;
}

void configureAdvertisement(const char* deviceName, bool appliedAfterHciWorking) {
  AdvertisementDiagnostics diagnostics;
  diagnostics.appliedAfterHciWorking = appliedAfterHciWorking;
  size_t deviceNameLength = strlen(deviceName);

  memset(advertisingDataBuffer, 0, sizeof(advertisingDataBuffer));
  uint8_t advPos = 0;

  uint8_t flags = 0x06;  // LE General Discoverable, BR/EDR not supported.
  diagnostics.advertisingDataOverflow |=
      !appendAdField(advertisingDataBuffer, advPos, BLUETOOTH_DATA_TYPE_FLAGS,
                     &flags, sizeof(flags));

  uint8_t primaryNameMaxLength = static_cast<uint8_t>(31 - advPos - 2);
  uint8_t primaryNameLength =
      static_cast<uint8_t>(deviceNameLength > primaryNameMaxLength
                               ? primaryNameMaxLength
                               : deviceNameLength);
  uint8_t primaryNameType = primaryNameLength == deviceNameLength
                                ? BLUETOOTH_DATA_TYPE_COMPLETE_LOCAL_NAME
                                : BLUETOOTH_DATA_TYPE_SHORTENED_LOCAL_NAME;
  diagnostics.advertisingDataOverflow |= !appendAdField(
      advertisingDataBuffer, advPos, primaryNameType,
      reinterpret_cast<const uint8_t*>(deviceName), primaryNameLength);

  BTstack.setAdvData(advPos, advertisingDataBuffer);
  diagnostics.advertisingDataLength = advPos;
  memcpy(diagnostics.advertisingData, advertisingDataBuffer, advPos);

  memset(scanResponseDataBuffer, 0, sizeof(scanResponseDataBuffer));
  uint8_t scanPos = 0;

  UUID serviceUuid(GATT_SERVICE_UUID);
  uint8_t serviceUuidLe[16];
  reverse_128(serviceUuid.getUuid(), serviceUuidLe);
  diagnostics.scanResponseDataOverflow |= !appendAdField(
      scanResponseDataBuffer, scanPos,
      BLUETOOTH_DATA_TYPE_COMPLETE_LIST_OF_128_BIT_SERVICE_CLASS_UUIDS,
      serviceUuidLe, sizeof(serviceUuidLe));

  uint8_t intervalRange[4];
  little_endian_store_16(intervalRange, 0, PREFERRED_CONNECTION_INTERVAL_MIN);
  little_endian_store_16(intervalRange, 2, PREFERRED_CONNECTION_INTERVAL_MAX);
  diagnostics.scanResponseDataOverflow |= !appendAdField(
      scanResponseDataBuffer, scanPos,
      BLUETOOTH_DATA_TYPE_SLAVE_CONNECTION_INTERVAL_RANGE, intervalRange,
      sizeof(intervalRange));

  BTstack.setScanData(scanPos, scanResponseDataBuffer);
  diagnostics.scanResponseDataLength = scanPos;
  memcpy(diagnostics.scanResponseData, scanResponseDataBuffer, scanPos);

  advertisementInfo = diagnostics;
}

void startAdvertising(const char* reason) {
  configureAdvertisement(advertisedDeviceName,
                         hci_get_state() == HCI_STATE_WORKING);
  BTstack.startAdvertising();
  debug_log::log("[BT] Advertising started (%s)\n", reason);
}

void restartAdvertisingIfIdle(const char* reason) {
  if (hci_get_state() != HCI_STATE_WORKING ||
      leConnectionHandle != HCI_CON_HANDLE_INVALID ||
      l2capChannelId != 0 || gattConnectionHandle != HCI_CON_HANDLE_INVALID) {
    return;
  }

  startAdvertising(reason);
}

bool disconnectHandle(hci_con_handle_t handle, const char* reason) {
  if (handle == HCI_CON_HANDLE_INVALID) {
    return false;
  }

  debug_log::log("[BT] Disconnecting LE link handle=0x%04x (%s)\n",
                handle, reason);
  uint8_t result = gap_disconnect(handle);
  // BTstack returns COMMAND_DISALLOWED for an already queued disconnect.
  if (result == ERROR_CODE_SUCCESS || result == ERROR_CODE_COMMAND_DISALLOWED) {
    return true;
  }
  debug_log::log("[BT] LE disconnect request failed: 0x%02x\n", result);
  return false;
}

bool releaseCommitted(hci_con_handle_t handle) {
  return idleRelease.handle == handle &&
         idleRelease.generation == connectionGeneration &&
         idleRelease.phase != ReleasePhase::RETAINING;
}

void noteReopen(hci_con_handle_t handle) {
  if (idleRelease.handle != handle ||
      idleRelease.generation != connectionGeneration ||
      idleRelease.phase != ReleasePhase::RETAINING) return;
  uint64_t deadline = time_us_64() + REOPEN_GRACE_US;
  if (deadline > idleRelease.deadline) {
    idleRelease.deadline = deadline < idleRelease.limit ? deadline : idleRelease.limit;
  }
}

// Called by the local hci.c override under the Bluetooth lock. Returning
// true lets BTstack rearm this connection for a subsequent GAP request.
// Never issue commands from inside its status/completion handler.
extern "C" bool xrp_disconnect_failed(hci_con_handle_t handle, uint8_t status) {
  if (!releaseCommitted(handle) ||
      idleRelease.phase != ReleasePhase::DISCONNECTING)
    return false;
  debug_log::log("[BT] Disconnect attempt %u failed: 0x%02x\n",
                 idleRelease.attempts, status);
  if (idleRelease.attempts >= MAX_DISCONNECT_ATTEMPTS) {
    idleRelease.phase = ReleasePhase::RECOVER;
    return false;
  }
  idleRelease.phase = ReleasePhase::RETRY;
  idleRelease.deadline =
      time_us_64() + (DISCONNECT_BACKOFF_US << (idleRelease.attempts - 1));
  return true;
}

bool restartingRadio() {
  return idleRelease.phase == ReleasePhase::STOPPING ||
         idleRelease.phase == ReleasePhase::STARTING;
}

// Called under BluetoothLock, just like the channel and ATT callbacks.
void pollIdleRelease() {
  if (idleRelease.handle == HCI_CON_HANDLE_INVALID) return;
  if (idleRelease.handle != leConnectionHandle ||
      idleRelease.generation != connectionGeneration) {
    idleRelease = {};
    return;
  }
  if (restartingRadio()) {
    if (idleRelease.phase == ReleasePhase::STOPPING &&
        hci_get_state() == HCI_STATE_OFF) {
      idleRelease.phase = ReleasePhase::STARTING;
      hci_power_control(HCI_POWER_ON);
    }
    return;
  }
  if (idleRelease.phase == ReleasePhase::RETAINING &&
      (l2capChannelId || gattNotificationsEnabled ||
       activeTransport != Transport::TRANSPORT_NONE)) {
    idleRelease = {};
    return;
  }
  const auto now = time_us_64();
  if (idleRelease.phase != ReleasePhase::RECOVER && now < idleRelease.deadline)
    return;
  if (idleRelease.phase == ReleasePhase::RECOVER ||
      idleRelease.phase == ReleasePhase::DISCONNECTING) {
    // BTstack owns shutdown, including its one-second halt watchdog. On
    // power-up it issues HCI Reset before returning to WORKING.
    debug_log::println("[BT] Restarting radio after disconnect failure");
    idleRelease.phase = ReleasePhase::STOPPING;
    idleRelease.deadline = now + RADIO_RESTART_TIMEOUT_US;
    hci_power_control(HCI_POWER_OFF);
    return;
  }

  // Commit before entering BTstack. A late open now takes the unmatched
  // completion path, and gap_disconnect can complete inline.
  pendingL2capChannelId = 0;
  idleRelease.phase = ReleasePhase::DISCONNECTING;
  idleRelease.deadline = now + DISCONNECT_STALL_US;
  ++idleRelease.attempts;
  auto handle = leConnectionHandle;
  auto generation = connectionGeneration;
  if (!disconnectHandle(handle, "idle after L2CAP close") &&
      generation == connectionGeneration && releaseCommitted(handle)) {
    xrp_disconnect_failed(handle, ERROR_CODE_UNSPECIFIED_ERROR);
  }
}

bool isForeignLeHandle(hci_con_handle_t handle) {
  return leConnectionHandle != HCI_CON_HANDLE_INVALID &&
         handle != leConnectionHandle;
}

bool isForeignGattHandle(hci_con_handle_t handle) {
  return gattConnectionHandle != HCI_CON_HANDLE_INVALID &&
         handle != gattConnectionHandle;
}

void handleLeConnected(hci_con_handle_t handle, uint16_t interval,
                       uint16_t latency, uint16_t supervisionTimeout,
                       const char* eventName) {
  if (isForeignLeHandle(handle)) {
    ++connectionInfo.rejectedLeConnections;
    debug_log::log(
        "[BT] Rejecting extra LE connection handle=0x%04x "
        "active=0x%04x\n",
        handle, leConnectionHandle);
    disconnectHandle(handle, "busy");
    return;
  }

  if (handle == leConnectionHandle) {
    recordConnectionParameters(interval, latency, supervisionTimeout);
    debug_log::log("[BT] Duplicate LE connected event handle=0x%04x (%s)\n",
                  handle, eventName);
    return;
  }

  idleRelease = {};
  leConnectionHandle = handle;
  ++connectionGeneration;
  recordConnectionParameters(interval, latency, supervisionTimeout);
  clearL2capConnection();
  clearGattConnection();
  clearRxQueue();
  debug_log::log("[BT] LE connected handle=0x%04x (%s)\n", handle, eventName);
}

uint16_t handleGattRead(hci_con_handle_t handle, uint16_t attributeHandle,
                        uint16_t offset, uint8_t* buffer, uint16_t bufferSize) {
  if (handle == HCI_CON_HANDLE_INVALID || handle != effectiveGattHandle()) {
    return 0;
  }
  if (gattPsmValueHandle && attributeHandle == gattPsmValueHandle) {
    if (!l2capRegistered) {
      return ATT_READ_ERROR_CODE_OFFSET + ATT_ERROR_INSUFFICIENT_RESOURCES;
    }
    if (!offset && buffer && bufferSize) noteReopen(handle);
    uint8_t value[2];
    little_endian_store_16(value, 0, LE_PSM);
    return att_read_callback_handle_blob(value, sizeof(value), offset, buffer,
                                         bufferSize);
  }
  if (attributeHandle != gattStatusCccHandle) {
    return 0;
  }

  uint8_t configuration[2];
  little_endian_store_16(configuration, 0, gattNotificationConfiguration());
  return att_read_callback_handle_blob(configuration, sizeof(configuration),
                                       offset, buffer, bufferSize);
}

int handleGattWrite(hci_con_handle_t handle, uint16_t attributeHandle,
                    uint16_t transactionMode, uint16_t offset, uint8_t* buffer,
                    uint16_t bufferSize) {
  if (handle == HCI_CON_HANDLE_INVALID || handle != effectiveGattHandle()) {
    return ATT_ERROR_WRITE_NOT_PERMITTED;
  }
  // Each control write is a complete packet. Prepared/offset writes would
  // otherwise apply fragments before a transaction was committed.
  if (transactionMode != ATT_TRANSACTION_MODE_NONE) {
    return ATT_ERROR_REQUEST_NOT_SUPPORTED;
  }
  if (offset != 0) {
    return ATT_ERROR_INVALID_OFFSET;
  }

  if (attributeHandle == gattControlValueHandle) {
    if (!gattNotificationsEnabled || releaseCommitted(handle)) {
      return ATT_ERROR_WRITE_NOT_PERMITTED;
    }
    ++connectionInfo.gattControlPacketsReceived;
    if (bufferSize == 0 || bufferSize > MAX_PACKET_SIZE) {
      return ATT_ERROR_INVALID_ATTRIBUTE_VALUE_LENGTH;
    }
    queueIncomingPacket(buffer, bufferSize, Transport::TRANSPORT_GATT);
    return 0;
  }

  if (attributeHandle == gattStatusCccHandle) {
    if (bufferSize != 2) {
      return ATT_ERROR_INVALID_ATTRIBUTE_VALUE_LENGTH;
    }
    uint16_t configuration = little_endian_read_16(buffer, 0);
    if (configuration != 0 &&
        configuration !=
            GATT_CLIENT_CHARACTERISTICS_CONFIGURATION_NOTIFICATION) {
      return ATT_ERROR_VALUE_NOT_ALLOWED;
    }
    if (configuration && releaseCommitted(handle)) {
      return ATT_ERROR_WRITE_NOT_PERMITTED;
    }
    ++connectionInfo.gattCccdWrites;
    if (configuration == 0) {
      endGattSubscription();
    } else {
      idleRelease = {};
      gattNotificationsEnabled = true;
      requestCanSend();
    }
    debug_log::log("[BT] GATT status notifications %s\n",
                  gattNotificationsEnabled ? "enabled" : "disabled");
    return 0;
  }

  return ATT_ERROR_WRITE_NOT_PERMITTED;
}

bool addGattService() {
  static UUID psmUuid(GATT_PSM_CHARACTERISTIC_UUID);
  static UUID serviceUuid(GATT_SERVICE_UUID);
  static UUID controlUuid(GATT_CONTROL_CHARACTERISTIC_UUID);
  static UUID statusUuid(GATT_STATUS_CHARACTERISTIC_UUID);

  BTstack.addGATTService(&serviceUuid);
  gattControlValueHandle = att_db_util_add_characteristic_uuid128(
      controlUuid.getUuid(), ATT_PROPERTY_WRITE_WITHOUT_RESPONSE | ATT_PROPERTY_DYNAMIC,
      ATT_SECURITY_NONE, ATT_SECURITY_NONE, nullptr, 0);
  // BTstack copies the characteristic's write permission to its CCCD.
  gattStatusValueHandle = att_db_util_add_characteristic_uuid128(
      statusUuid.getUuid(), ATT_PROPERTY_NOTIFY | ATT_PROPERTY_DYNAMIC,
      ATT_SECURITY_NONE, ATT_SECURITY_NONE, nullptr, 0);
  if (!gattControlValueHandle || gattStatusValueHandle <= gattControlValueHandle ||
      gattStatusValueHandle == 0xffff) {
    return false;
  }
  gattStatusCccHandle = gattStatusValueHandle + 1;
  gattPsmValueHandle = att_db_util_add_characteristic_uuid128(
      psmUuid.getUuid(), ATT_PROPERTY_READ | ATT_PROPERTY_DYNAMIC,
      ATT_SECURITY_NONE, ATT_SECURITY_NONE, nullptr, 0);
  if (gattPsmValueHandle <= gattStatusCccHandle) {
    gattPsmValueHandle = 0;
  }

  // The Arduino wrapper discards connection handles, offsets, transaction
  // modes, and write errors. Register the native ATT callbacks after setup().
  gattServiceHandler.start_handle = gattControlValueHandle;
  gattServiceHandler.end_handle = gattPsmValueHandle ? gattPsmValueHandle : gattStatusCccHandle;
  gattServiceHandler.read_callback = &handleGattRead;
  gattServiceHandler.write_callback = &handleGattWrite;
  return true;
}

void clearPhysicalConnection() {
  idleRelease = {};
  ++connectionGeneration;
  leConnectionHandle = HCI_CON_HANDLE_INVALID;
  recordConnectionParameters(0, 0, 0);
  clearL2capConnection();
  clearGattConnection();
  clearRxQueue();
}

void packetHandler(uint8_t packetType, uint16_t channel, uint8_t* packet,
                   uint16_t size) {
  // During power-down BTstack emits cleanup events even when the controller
  // has not confirmed disconnect. Only a completed restart releases the gate.
  if (restartingRadio()) {
    if (packetType != HCI_EVENT_PACKET) return;
    const auto event = hci_event_packet_get_type(packet);
    if (idleRelease.phase == ReleasePhase::STARTING) {
      // BTstack can advance initialization even on a failed Reset.
      if (event == HCI_EVENT_COMMAND_COMPLETE && size >= 6 &&
          hci_event_command_complete_get_command_opcode(packet) ==
              HCI_OPCODE_HCI_RESET) {
        idleRelease.resetConfirmed = packet[5] == ERROR_CODE_SUCCESS;
      }
      if (idleRelease.resetConfirmed && event == BTSTACK_EVENT_STATE &&
          btstack_event_state_get_state(packet) == HCI_STATE_WORKING &&
          hci_get_state() == HCI_STATE_WORKING) {
        clearPhysicalConnection();
        restartAdvertisingIfIdle("radio recovered");
      }
    }
    // Keep declining requests and closing unclaimed channels until shutdown.
    if (event != L2CAP_EVENT_CBM_INCOMING_CONNECTION &&
        event != L2CAP_EVENT_CBM_CHANNEL_OPENED)
      return;
  }
  switch (packetType) {
    case HCI_EVENT_PACKET:
      switch (hci_event_packet_get_type(packet)) {
        case HCI_EVENT_COMMAND_COMPLETE:
          busy_advertising::commandComplete(packet, size);
          break;
        case BTSTACK_EVENT_STATE:
          if (btstack_event_state_get_state(packet) == HCI_STATE_WORKING) {
            restartAdvertisingIfIdle("HCI working");
          }
          break;

        case HCI_EVENT_DISCONNECTION_COMPLETE: {
          hci_con_handle_t handle =
              hci_event_disconnection_complete_get_connection_handle(packet);
          if (hci_event_disconnection_complete_get_status(packet) !=
              ERROR_CODE_SUCCESS) {
            break;
          }
          uint8_t reason = hci_event_disconnection_complete_get_reason(packet);
          debug_log::log("[BT] LE disconnected handle=0x%04x reason=0x%02x\n",
                        handle, reason);
          if (handle == leConnectionHandle) {
            connectionInfo.lastDisconnectReason = reason;
            clearPhysicalConnection();
          } else {
            if (handle == l2capConnectionHandle) {
              clearL2capConnection();
            }
            if (handle == gattConnectionHandle) {
              clearGattConnection();
            }
          }
          restartAdvertisingIfIdle("disconnect");
          break;
        }

        case HCI_EVENT_LE_META:
          switch (hci_event_le_meta_get_subevent_code(packet)) {
            case HCI_SUBEVENT_LE_CONNECTION_COMPLETE:
              if (hci_subevent_le_connection_complete_get_status(packet) ==
                  ERROR_CODE_SUCCESS) {
                handleLeConnected(
                    hci_subevent_le_connection_complete_get_connection_handle(
                        packet),
                    hci_subevent_le_connection_complete_get_conn_interval(
                        packet),
                    hci_subevent_le_connection_complete_get_conn_latency(
                        packet),
                    hci_subevent_le_connection_complete_get_supervision_timeout(
                        packet),
                    "LE connection complete");
              }
              break;

            case HCI_SUBEVENT_LE_ENHANCED_CONNECTION_COMPLETE_V1:
              if (hci_subevent_le_enhanced_connection_complete_v1_get_status(
                      packet) == ERROR_CODE_SUCCESS) {
                handleLeConnected(
                    hci_subevent_le_enhanced_connection_complete_v1_get_connection_handle(
                        packet),
                    hci_subevent_le_enhanced_connection_complete_v1_get_conn_interval(
                        packet),
                    hci_subevent_le_enhanced_connection_complete_v1_get_conn_latency(
                        packet),
                    hci_subevent_le_enhanced_connection_complete_v1_get_supervision_timeout(
                        packet),
                    "LE enhanced connection complete v1");
              }
              break;

            case HCI_SUBEVENT_LE_ENHANCED_CONNECTION_COMPLETE_V2:
              if (hci_subevent_le_enhanced_connection_complete_v2_get_status(
                      packet) == ERROR_CODE_SUCCESS) {
                handleLeConnected(
                    hci_subevent_le_enhanced_connection_complete_v2_get_connection_handle(
                        packet),
                    hci_subevent_le_enhanced_connection_complete_v2_get_conn_interval(
                        packet),
                    hci_subevent_le_enhanced_connection_complete_v2_get_conn_latency(
                        packet),
                    hci_subevent_le_enhanced_connection_complete_v2_get_supervision_timeout(
                        packet),
                    "LE enhanced connection complete v2");
              }
              break;

            case HCI_SUBEVENT_LE_CONNECTION_UPDATE_COMPLETE:
              if (hci_subevent_le_connection_update_complete_get_status(
                      packet) == ERROR_CODE_SUCCESS &&
                  hci_subevent_le_connection_update_complete_get_connection_handle(
                      packet) == leConnectionHandle) {
                recordConnectionParameters(
                    hci_subevent_le_connection_update_complete_get_conn_interval(
                        packet),
                    hci_subevent_le_connection_update_complete_get_conn_latency(
                        packet),
                    hci_subevent_le_connection_update_complete_get_supervision_timeout(
                        packet));
                ++connectionInfo.connectionUpdates;
                debug_log::log(
                    "[BT] Connection interval now %u units, latency %u\n",
                    connectionInfo.connectionInterval,
                    connectionInfo.connectionLatency);
              }
              break;

            default:
              break;
          }
          break;

        case ATT_EVENT_CONNECTED: {
          hci_con_handle_t handle = att_event_connected_get_handle(packet);
          if (isForeignLeHandle(handle) || isForeignGattHandle(handle)) {
            ++connectionInfo.rejectedGattConnections;
            debug_log::log(
                "[BT] Rejecting extra GATT connection handle=0x%04x "
                "active_le=0x%04x active_gatt=0x%04x\n",
                handle, leConnectionHandle, gattConnectionHandle);
            disconnectHandle(handle, "busy GATT");
            break;
          }

          if (leConnectionHandle == HCI_CON_HANDLE_INVALID) {
            handleLeConnected(handle, 0, 0, 0, "ATT connected");
          }
          gattConnectionHandle = handle;
          updateGattPayloadMtu(att_server_get_mtu(gattConnectionHandle));
          debug_log::log("[BT] GATT connected handle=0x%04x mtu_payload=%u\n",
                        gattConnectionHandle, currentGattPayloadMtu());
          break;
        }

        case ATT_EVENT_DISCONNECTED: {
          hci_con_handle_t handle = att_event_disconnected_get_handle(packet);
          if (handle == gattConnectionHandle) {
            debug_log::println("[BT] GATT disconnected");
            endGattSubscription();
            clearGattConnection();
          }
          restartAdvertisingIfIdle("GATT disconnect");
          break;
        }

        case ATT_EVENT_MTU_EXCHANGE_COMPLETE: {
          hci_con_handle_t handle =
              att_event_mtu_exchange_complete_get_handle(packet);
          if (handle == gattConnectionHandle) {
            updateGattPayloadMtu(
                att_event_mtu_exchange_complete_get_MTU(packet));
            debug_log::log("[BT] GATT MTU payload=%u\n",
                          currentGattPayloadMtu());
          }
          break;
        }

        case L2CAP_EVENT_CBM_INCOMING_CONNECTION: {
          hci_con_handle_t handle =
              l2cap_event_cbm_incoming_connection_get_handle(packet);
          uint16_t psm = l2cap_event_cbm_incoming_connection_get_psm(packet);
          uint16_t localCid =
              l2cap_event_cbm_incoming_connection_get_local_cid(packet);
          if (psm != LE_PSM) {
            break;
          }

          if (isForeignLeHandle(handle)) {
            ++connectionInfo.rejectedL2capConnections;
            debug_log::log(
                "[BT] Declining L2CAP CBM connection from extra LE "
                "handle=0x%04x active=0x%04x cid=0x%04x\n",
                handle, leConnectionHandle, localCid);
            l2cap_cbm_decline_connection(
                localCid, L2CAP_CBM_CONNECTION_RESULT_NO_RESOURCES_AVAILABLE);
            disconnectHandle(handle, "busy L2CAP");
            break;
          }

          if (releaseCommitted(handle) || l2capChannelId != 0 ||
              pendingL2capChannelId != 0) {
            ++connectionInfo.rejectedL2capConnections;
            debug_log::log(
                "[BT] Declining extra L2CAP CBM connection cid=0x%04x "
                "active=0x%04x\n",
                localCid, l2capChannelId);
            l2cap_cbm_decline_connection(
                localCid, L2CAP_CBM_CONNECTION_RESULT_NO_RESOURCES_AVAILABLE);
            break;
          }

          debug_log::log(
              "[BT] Accepting L2CAP CBM connection cid=0x%04x psm=0x%04x\n",
              localCid, psm);
          // Reserve our single receive buffer before accept: opening may be
          // deferred, or may complete synchronously inside this call.
          noteReopen(handle);
          pendingL2capChannelId = localCid;
          uint8_t result = l2cap_cbm_accept_connection(
              localCid, l2capReceiveBuffer, sizeof(l2capReceiveBuffer),
              INITIAL_CREDITS);
          if (result != ERROR_CODE_SUCCESS) {
            pendingL2capChannelId = 0;
            debug_log::log("[BT] L2CAP accept failed: 0x%02x\n", result);
          }
          break;
        }

        case L2CAP_EVENT_CBM_CHANNEL_OPENED: {
          uint8_t status = l2cap_event_cbm_channel_opened_get_status(packet);
          hci_con_handle_t handle =
              l2cap_event_cbm_channel_opened_get_handle(packet);
          uint16_t localCid =
              l2cap_event_cbm_channel_opened_get_local_cid(packet);
          // A late success after release is unclaimed. Never close a
          // reused CID or consume a newer connection's reservation.
          if (!localCid || localCid != pendingL2capChannelId ||
              isForeignLeHandle(handle)) {
            if (status == ERROR_CODE_SUCCESS && localCid &&
                localCid != l2capChannelId && localCid != pendingL2capChannelId) {
              l2cap_disconnect(localCid);
            }
            break;
          }
          pendingL2capChannelId = 0;
          if (status != ERROR_CODE_SUCCESS) {
            debug_log::log("[BT] L2CAP CBM open failed: 0x%02x\n", status);
            if (localCid == l2capChannelId) {
              clearL2capConnection();
            }
            break;
          }

          if (l2capChannelId != 0 && localCid != l2capChannelId) {
            ++connectionInfo.rejectedL2capConnections;
            debug_log::log(
                "[BT] Closing extra L2CAP channel cid=0x%04x "
                "active=0x%04x\n",
                localCid, l2capChannelId);
            l2cap_disconnect(localCid);
            break;
          }

          if (leConnectionHandle == HCI_CON_HANDLE_INVALID) {
            handleLeConnected(handle, 0, 0, 0, "L2CAP opened");
          }
          idleRelease = {};
          l2capConnectionHandle = handle;
          l2capChannelId = localCid;
          l2capRemoteMtu =
              l2cap_event_cbm_channel_opened_get_remote_mtu(packet);

          debug_log::log(
              "[BT] L2CAP CBM channel open cid=0x%04x remote_mtu=%u\n",
              l2capChannelId, l2capRemoteMtu);
          requestCanSend();
          break;
        }

        case L2CAP_EVENT_CHANNEL_CLOSED: {
          uint16_t closedCid = l2cap_event_channel_closed_get_local_cid(packet);
          if (closedCid == pendingL2capChannelId) {
            pendingL2capChannelId = 0;
          }
          bool wasPacketChannel = closedCid && closedCid == l2capChannelId;
          debug_log::log("[BT] L2CAP channel closed cid=0x%04x\n", closedCid);
          if (wasPacketChannel) {
            bool gattOwnsControl = activeTransport == Transport::TRANSPORT_GATT;
            if (gattOwnsControl) {
              discardPacketsFrom(Transport::TRANSPORT_L2CAP);
            } else {
              ++connectionGeneration;
              clearRxQueue();
              finishPendingTx();
            }
            clearL2capConnection();
            if (!gattOwnsControl && !gattNotificationsEnabled &&
                leConnectionHandle != HCI_CON_HANDLE_INVALID) {
              uint64_t deadline = time_us_64() + IDLE_RELEASE_US;
              idleRelease = {leConnectionHandle, connectionGeneration, deadline,
                             deadline + REOPEN_GRACE_US};
            } else {
              restartAdvertisingIfIdle("L2CAP close");
            }
          }
          break;
        }

        case L2CAP_EVENT_CAN_SEND_NOW:
          handleL2capCanSendNow(l2cap_event_can_send_now_get_local_cid(packet));
          break;

        default:
          break;
      }
      break;

    case L2CAP_DATA_PACKET:
      if (channel && channel == l2capChannelId) {
        queueIncomingPacket(packet, size, Transport::TRANSPORT_L2CAP);
      }
      break;

    default:
      break;
  }
}

}  // namespace

void begin(const char* deviceName) {
  pico_unique_board_id_t boardId;
  pico_get_unique_board_id(&boardId);
  BluetoothLock lock;
  memcpy(busy_advertising::beacon + 19, boardId.id + 4, 4);
  idleRelease = {};
  leConnectionHandle = HCI_CON_HANDLE_INVALID;
  clearL2capConnection();
  clearGattConnection();
  activeTransport = Transport::TRANSPORT_NONE;
  finishPendingTx();
  clearRxQueue();
  strncpy(advertisedDeviceName, deviceName, sizeof(advertisedDeviceName) - 1);
  advertisedDeviceName[sizeof(advertisedDeviceName) - 1] = '\0';

  addGapService(deviceName);
  l2capRegistered = false;
  bool haveGatt = addGattService();
  BTstack.setup(deviceName);
  if (haveGatt) att_server_register_service_handler(&gattServiceHandler);

  hciEventRegistration.callback = &packetHandler;
  hci_add_event_handler(&hciEventRegistration);

  att_server_register_packet_handler(&packetHandler);

  l2capEventRegistration.callback = &packetHandler;
  l2cap_add_event_handler(&l2capEventRegistration);

  uint8_t result = l2cap_cbm_register_service(&packetHandler, LE_PSM, LEVEL_0);
  l2capRegistered = result == ERROR_CODE_SUCCESS;
  if (result != ERROR_CODE_SUCCESS) {
    debug_log::log("[BT] Failed to register L2CAP CBM service: 0x%02x\n",
                  result);
  }

  startAdvertising("startup");

  debug_log::log("[BT] Advertising %s, GATT %s, L2CAP LE PSM 0x%04x\n",
                deviceName, GATT_SERVICE_UUID, LE_PSM);
}

AdvertisementDiagnostics advertisementDiagnostics() {
  BluetoothLock lock;
  return advertisementInfo;
}

ConnectionDiagnostics connectionDiagnostics() {
  BluetoothLock lock;
  hci_con_handle_t gattHandle = effectiveGattHandle();
  connectionInfo.leConnected = leConnectionHandle != HCI_CON_HANDLE_INVALID;
  connectionInfo.l2capConnected = l2capChannelId != 0;
  connectionInfo.gattConnected = gattHandle != HCI_CON_HANDLE_INVALID &&
                                 (gattNotificationsEnabled ||
                                  activeTransport == Transport::TRANSPORT_GATT);
  connectionInfo.gattNotificationsEnabled = gattNotificationsEnabled;
  connectionInfo.txPending = txPending;
  connectionInfo.txCanSendRequested = txCanSendRequested();
  connectionInfo.rxOverflow = rxOverflow;
  connectionInfo.rxQueueDepth = RX_QUEUE_DEPTH - 1;
  connectionInfo.rxQueueUsed = rxQueueUsed();
  connectionInfo.rxQueueMaxUsed = rxMaxQueueUsed;
  connectionInfo.activeTransport = static_cast<uint8_t>(activeTransport);
  connectionInfo.txTransport = static_cast<uint8_t>(txTransport);
  connectionInfo.txPendingAgeUs =
      txPending ? static_cast<uint32_t>(micros() - txPendingSinceMicros) : 0;
  connectionInfo.leConnectionHandle = leConnectionHandle;
  connectionInfo.l2capChannelId = l2capChannelId;
  connectionInfo.l2capRemoteMtu = l2capRemoteMtu;
  connectionInfo.l2capPeerCredits =
      l2capChannelId != 0 ? l2cap_cbm_available_credits(l2capChannelId) : 0;
  connectionInfo.l2capCanSendNow =
      l2capChannelId != 0 && l2cap_can_send_packet_now(l2capChannelId);
  connectionInfo.gattConnectionHandle = gattHandle;
  connectionInfo.gattPayloadMtu = currentGattPayloadMtu();
  connectionInfo.gattControlValueHandle = gattControlValueHandle;
  connectionInfo.gattStatusValueHandle = gattStatusValueHandle;
  connectionInfo.gattStatusCccHandle = gattStatusCccHandle;
  connectionInfo.rxPacketsQueued = rxPacketsQueued;
  connectionInfo.rxPacketsDropped = rxPacketsDropped;
  return connectionInfo;
}

bool connected() {
  BluetoothLock lock;
  return leConnectionHandle != HCI_CON_HANDLE_INVALID;
}

uint32_t connectionSession() {
  BluetoothLock lock;
  return connectionGeneration;
}

unsigned hciState() {
  BluetoothLock lock;
  return static_cast<unsigned>(hci_get_state());
}

const char* hciStateName() {
  switch (hciState()) {
    case HCI_STATE_OFF:
      return "OFF";
    case HCI_STATE_INITIALIZING:
      return "INITIALIZING";
    case HCI_STATE_WORKING:
      return "WORKING";
    case HCI_STATE_HALTING:
      return "HALTING";
    case HCI_STATE_SLEEPING:
      return "SLEEPING";
    case HCI_STATE_FALLING_ASLEEP:
      return "FALLING_ASLEEP";
    default:
      return "UNKNOWN";
  }
}

void localAddress(char* buffer, size_t bufferSize) {
  BluetoothLock lock;
  if (bufferSize == 0) {
    return;
  }

  if (hci_get_state() != HCI_STATE_WORKING) {
    snprintf(buffer, bufferSize, "unavailable");
    return;
  }

  bd_addr_t addr;
  gap_local_bd_addr(addr);
  snprintf(buffer, bufferSize, "%s", bd_addr_to_str(addr));
}

ReceiveResult readPacket(uint32_t& session, ReceivedPacket& packet,
                         bool (*accept)(char*, int, uint64_t)) {
  BluetoothLock lock;
  pollIdleRelease();
  // An idle retained link has no controller. Stay silent until a channel
  // opens, notifications resume, or physical disconnect restores discovery.
  if (!restartingRadio()) {
    bool busy = leConnectionHandle != HCI_CON_HANDLE_INVALID &&
                idleRelease.handle == HCI_CON_HANDLE_INVALID;
    busy_advertising::poll(busy, advertisedDeviceName);
  }
  if (session != connectionGeneration) {
    session = connectionGeneration;
    return ReceiveResult::SESSION_CHANGED;
  }
  if (restartingRadio()) {
    if (time_us_64() >= idleRelease.deadline)
      return ReceiveResult::RADIO_STALLED;
    return ReceiveResult::EMPTY;
  }
  if (rxReadIndex == rxWriteIndex) {
    return ReceiveResult::EMPTY;
  }

  PacketSlot& slot = rxQueue[rxReadIndex];
  rxReadIndex = nextQueueIndex(rxReadIndex);
#ifdef XRP_BUSY_PROBE
  if (slot.transport == activeTransport &&
      busy_advertising::consume(slot.data, slot.size)) {
    return ReceiveResult::IGNORED;
  }
#endif
  if (!accept(slot.data, slot.size, slot.receivedAtUs)) {
    return ReceiveResult::IGNORED;
  }
  if (txPending && txTransport != slot.transport) finishPendingTx();
  activeTransport = slot.transport;
  packet.size = slot.size;
  packet.receivedAtUs = slot.receivedAtUs;
  memcpy(packet.data, slot.data, slot.size);
  return ReceiveResult::ACCEPTED;
}

void setClientLabel(uint32_t session, const char* value, size_t length) {
  BluetoothLock lock;
  if (session == connectionGeneration &&
      leConnectionHandle != HCI_CON_HANDLE_INVALID) {
    busy_advertising::setLabel(value, length);
  }
}

bool sendPacket(const char* buffer, size_t packetSize) {
  BluetoothLock lock;
  ++connectionInfo.statusSendAttempts;
  connectionInfo.lastStatusPacketSize = packetSize;

  if (buffer == nullptr || packetSize == 0 || packetSize > MAX_PACKET_SIZE) {
    ++connectionInfo.statusSendInvalidSizeDrops;
    return false;
  }

  Transport transport = selectTxTransport(packetSize);
  if (txPending && transport != Transport::TRANSPORT_NONE &&
      transport != txTransport) {
    // A client can switch transports without closing the old bearer. Replace
    // the queued status so a credit-starved L2CAP channel cannot block GATT.
    // Keep the old callback registration and any SDU borrowed by BTstack alive.
    finishPendingTx();
  }

  if (txPending) {
    if (packetFitsTransport(txTransport, packetSize)) {
      memcpy(txBuffer, buffer, packetSize);
      txSize = packetSize;
      ++connectionInfo.statusSendCoalesced;
      requestCanSend();
      return true;
    }

    ++connectionInfo.statusSendBusyDrops;
    requestCanSend();
    return false;
  }

  if (transport == Transport::TRANSPORT_NONE) {
    hci_con_handle_t gattHandle = effectiveGattHandle();
    if (gattHandle != HCI_CON_HANDLE_INVALID || gattNotificationsEnabled ||
        activeTransport == Transport::TRANSPORT_GATT) {
      connectionInfo.lastGattStatusPacketSize = packetSize;
      if (!gattNotificationsEnabled) {
        ++connectionInfo.gattStatusPacketsBlockedNotifications;
      } else if (packetSize > currentGattPayloadMtu()) {
        ++connectionInfo.gattStatusPacketsBlockedMtu;
      }
    }
    ++connectionInfo.statusSendNoTransportDrops;
    return false;
  }

  memcpy(txBuffer, buffer, packetSize);
  txSize = packetSize;
  txPendingSinceMicros = micros();
  txTransport = transport;
  txPending = true;
  if (transport == Transport::TRANSPORT_GATT) {
    connectionInfo.lastGattStatusPacketSize = packetSize;
    ++connectionInfo.gattStatusPacketsQueued;
  } else if (transport == Transport::TRANSPORT_L2CAP) {
    ++connectionInfo.l2capStatusPacketsQueued;
  }
  requestCanSend();

  return true;
}

}  // namespace bluetooth_transport
