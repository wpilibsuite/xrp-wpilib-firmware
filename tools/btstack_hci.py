"""Repair disconnect error handling in the bundled Arduino-Pico BTstack."""

import hashlib
from pathlib import Path

# The correction depends on single-command serialization, when connection
# objects are freed, and the order of HCI/L2CAP/ATT event delivery.
HCI_SHA256 = "d36c0a51b388565b261784a4cc43808dd254b0bf634582cab97b9b5f8e1b20ce"


def patch_hci(source):
    if hashlib.sha256(source.encode()).hexdigest() != HCI_SHA256:
        raise RuntimeError("Bundled hci.c changed; review tools/btstack_hci.py")

    def replace(old, new):
        nonlocal source
        if source.count(old) != 1:
            raise RuntimeError("Unexpected BTstack disconnect patch context")
        source = source.replace(old, new, 1)

    anchor = (
        "static void handle_command_status_event(uint8_t * packet, uint16_t size) {"
    )
    replace(
        anchor,
        """// Command Status has no handle. BTstack allows one outstanding command.
static hci_con_handle_t xrp_disconnect_command = HCI_CON_HANDLE_INVALID;
extern bool xrp_disconnect_failed(hci_con_handle_t handle, uint8_t status);

static void xrp_disconnect_error(hci_con_handle_t handle, uint8_t status){
    hci_connection_t * conn = hci_connection_for_handle(handle);
    if (conn && conn->state == SENT_DISCONNECT && xrp_disconnect_failed(handle, status)){
        // Re-arm gap_disconnect only for a confirmed, retryable failure.
        conn->state = OPEN;
    }
}

""" + anchor,
    )
    anchor = "    // get opcode and command status\n    uint16_t opcode = hci_event_command_status_get_command_opcode(packet);"
    replace(
        anchor,
        anchor + """
    if (opcode == HCI_OPCODE_HCI_DISCONNECT && xrp_disconnect_command != HCI_CON_HANDLE_INVALID){
        hci_con_handle_t handle = xrp_disconnect_command;
        xrp_disconnect_command = HCI_CON_HANDLE_INVALID;
        uint8_t result = hci_event_command_status_get_status(packet);
        if (result != ERROR_CODE_SUCCESS) xrp_disconnect_error(handle, result);
    }""",
    )
    replace(
        """            if (packet[2]) break;   // status != 0
            handle = little_endian_read_16(packet, 3);""",
        """            handle = little_endian_read_16(packet, 3);
            if (packet[2]){
                // L2CAP and ATT would destroy live state on a failed completion.
                // A new command still awaiting status cannot have completed.
                if (handle != xrp_disconnect_command) xrp_disconnect_error(handle, packet[2]);
                hci_run();
                return;
            }
            if (handle == xrp_disconnect_command) xrp_disconnect_command = HCI_CON_HANDLE_INVALID;""",
    )
    anchor = "static void hci_state_reset(void){"
    replace(anchor, anchor + "\n    xrp_disconnect_command = HCI_CON_HANDLE_INVALID;")
    anchor = "    hci_stack->num_cmd_packets--;\n\n    hci_dump_packet(HCI_COMMAND_DATA_PACKET, 0, packet, size);"
    replace(
        anchor,
        """    if (opcode == HCI_OPCODE_HCI_DISCONNECT){
        xrp_disconnect_command = little_endian_read_16(packet, 3);
    }
""" + anchor,
    )
    return source


def configure_build(env):
    framework = Path(env.PioPlatform().get_package_dir("framework-arduinopico"))
    source = framework / "pico-sdk/lib/btstack/src/hci.c"
    build_dir = Path(env.subst("$BUILD_DIR")) / "btstack_hci"
    generated = build_dir / "src/hci.c"
    patched = patch_hci(source.read_text())
    generated.parent.mkdir(parents=True, exist_ok=True)
    if not generated.exists() or generated.read_text() != patched:
        generated.write_text(patched)
    library = env.BuildLibrary(str(build_dir / "hci_override"), str(generated.parent))
    env.Prepend(LIBS=[library])


if "Import" in globals():
    Import("env")
    configure_build(env)
