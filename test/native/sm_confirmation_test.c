// Exercise BTstack's actual SC responder state transitions and confirmation API.
#include "btstack_config.h"
#undef ENABLE_LOG_INFO
#undef ENABLE_LOG_DEBUG
#undef ENABLE_LOG_ERROR
#include "sm.c"

#include <assert.h>
#include <stdio.h>

static hci_connection_t link;

void hci_dump_log(int level, const char *format, ...) {
    (void)level;
    (void)format;
}

hci_connection_t *hci_connection_for_handle(hci_con_handle_t handle) {
    return handle == link.con_handle ? &link : NULL;
}

int btstack_crypto_ecc_p256_validate_public_key(const uint8_t *key) {
    (void)key;
    return 0;
}

void btstack_crypto_ecc_p256_calculate_dhkey(btstack_crypto_ecc_p256_t *request,
        const uint8_t *key, uint8_t *dhkey, void (*callback)(void *), void *arg) {
    (void)request;
    (void)key;
    (void)dhkey;
    callback(arg);
}

void btstack_crypto_random_generate(btstack_crypto_random_t *request,
        uint8_t *buffer, uint16_t size, void (*callback)(void *), void *arg) {
    (void)request;
    (void)buffer;
    (void)size;
    (void)callback;
    (void)arg;
    assert(false);
}

int btstack_run_loop_remove_timer(btstack_timer_source_t *timer) {
    (void)timer;
    return 0;
}
void btstack_run_loop_add_timer(btstack_timer_source_t *timer) { (void)timer; }
void btstack_run_loop_set_timer(btstack_timer_source_t *timer, uint32_t delay) {
    (void)timer;
    (void)delay;
}

int main(void) {
    uint8_t peer_key[65] = {SM_CODE_PAIRING_PUBLIC_KEY, 1};
    sm_connection_t *connection = &link.sm_connection;
    link.con_handle = connection->sm_handle = 0x40;
    connection->sm_role = HCI_ROLE_SLAVE;
    setup->sm_stk_generation_method = JUST_WORKS;
    setup->sm_use_secure_connections = true;
    for (int confirm_first = 0; confirm_first <= 1; ++confirm_first) {
        connection->sm_engine_state = SM_SC_W4_PUBLIC_KEY_COMMAND;
        setup->sm_user_response = SM_USER_RESPONSE_PENDING;
        if (confirm_first) {
            sm_just_works_confirm(link.con_handle);
            assert(connection->sm_engine_state == SM_SC_W4_PUBLIC_KEY_COMMAND);
        }
        sm_pdu_handler_pairing_public_key(connection, peer_key);
        if (!confirm_first) {
            assert(connection->sm_engine_state == SM_PH1_W4_USER_RESPONSE);
            sm_just_works_confirm(link.con_handle);
        }
        assert(connection->sm_engine_state == SM_SC_SEND_PUBLIC_KEY_COMMAND);
    }
    puts("BTstack Secure Connections button confirmation passed");
    return 0;
}
