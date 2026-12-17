// Keep the installed HCI implementation isolated from the transport fixture's
// GAP/ATT doubles. Only the controller and run-loop clock are simulated here.
#include <assert.h>

#include "hci.c"

#define EXPORT __attribute__((visibility("default")))
static unsigned sent, resets;
static uint16_t opcode, expected_handle;
static uint32_t now;
static uint32_t clock_ms(void) { return now; }
static void set_timer(btstack_timer_source_t *ts, uint32_t delay) {
  ts->timeout = now + delay;
}
static const btstack_run_loop_t loop = {
    .init = btstack_run_loop_base_init,
    .get_time_ms = clock_ms,
    .set_timer = set_timer,
    .add_timer = btstack_run_loop_base_add_timer,
    .remove_timer = btstack_run_loop_base_remove_timer,
};
static int capture(uint8_t type, uint8_t *packet, int size) {
  assert(type == HCI_COMMAND_DATA_PACKET && size >= 3);
  opcode = little_endian_read_16(packet, 0);
  if (opcode == HCI_OPCODE_HCI_DISCONNECT) {
    assert(size == 6 && little_endian_read_16(packet, 3) == expected_handle);
    ++sent;
  }
  if (opcode == HCI_OPCODE_HCI_RESET) ++resets;
  return 0;
}
static int ok(void) { return 0; }
static void (*receive_event)(uint8_t, uint8_t *, uint16_t);
static void register_handler(void (*handler)(uint8_t, uint8_t *, uint16_t)) {
  receive_event = handler;
}
static const hci_transport_t transport = {
    .register_packet_handler = register_handler,
    .open = ok,
    .close = ok,
    .send_packet = capture};

EXPORT void radio_boot(uint8_t reset_status);
static btstack_packet_handler_t firmware;
static void forward(uint8_t type, uint16_t channel, uint8_t *packet,
                    uint16_t size) {
  // ATT and L2CAP assume every forwarded disconnect is successful.
  if (type == HCI_EVENT_PACKET &&
      packet[0] == HCI_EVENT_DISCONNECTION_COMPLETE) {
    assert(packet[2] == ERROR_CODE_SUCCESS);
  }
  firmware(type, channel, packet, size);
}

EXPORT void radio_setup(btstack_packet_handler_t handler) {
  static btstack_packet_callback_registration_t callback;
  btstack_memory_init();
  btstack_run_loop_init(&loop);
  hci_init(&transport, NULL);
  hci_power_control(HCI_POWER_ON);
  radio_boot(0);
  firmware = handler;
  callback.callback = forward;
  hci_add_event_handler(&callback);
}
EXPORT void radio_add(uint16_t handle) {
  assert(!hci_stack->connections);
  hci_connection_t *conn = btstack_memory_hci_connection_get();
  assert(conn);
  memset(conn, 0, sizeof(*conn));
  hci_connection_init(conn);
  conn->state = OPEN;
  expected_handle = conn->con_handle = handle;
  conn->address_type = BD_ADDR_TYPE_LE_PUBLIC;
  conn->role = HCI_ROLE_SLAVE;
  btstack_linked_list_add(&hci_stack->connections,
                          (btstack_linked_item_t *)conn);
}
EXPORT unsigned radio_sent(void) { return sent; }
EXPORT unsigned radio_resets(void) { return resets; }
EXPORT HCI_STATE radio_state(void) { return hci_get_state(); }
EXPORT int radio_power(HCI_POWER_MODE mode) { return hci_power_control(mode); }
EXPORT uint8_t radio_disconnect(uint16_t handle) {
  return gap_disconnect(handle);
}
EXPORT void radio_credit(uint8_t n) {
  hci_stack->num_cmd_packets = n;
  hci_run();
}
EXPORT void radio_status(uint8_t result) {
  uint8_t status[] = {HCI_EVENT_COMMAND_STATUS, 4, result, 1, 0, 0};
  little_endian_store_16(status, 4, HCI_OPCODE_HCI_DISCONNECT);
  receive_event(HCI_EVENT_PACKET, status, sizeof status);
}
EXPORT void radio_complete(uint16_t handle, uint8_t result) {
  uint8_t event[] = {HCI_EVENT_DISCONNECTION_COMPLETE, 4, result, 0, 0, 0x16};
  little_endian_store_16(event, 3, handle);
  receive_event(HCI_EVENT_PACKET, event, sizeof event);
}
EXPORT void radio_tick(void) {
  now += 1001;
  btstack_run_loop_base_process_timers(now);
}
EXPORT void radio_boot(uint8_t reset_status) {
  // Return success with zero feature bits for the simulated controller.
  assert(opcode == HCI_OPCODE_HCI_RESET);
  for (int i = 0; i < 64 && !hci_stack->num_cmd_packets; ++i) {
    uint8_t event[257] = {HCI_EVENT_COMMAND_COMPLETE, 255, 1};
    little_endian_store_16(event, 3, opcode);
    if (opcode == HCI_OPCODE_HCI_RESET) event[5] = reset_status;
    receive_event(HCI_EVENT_PACKET, event, sizeof event);
  }
  assert(hci_get_state() == HCI_STATE_WORKING && hci_stack->num_cmd_packets);
}
