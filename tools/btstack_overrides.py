"""Build and test the XRP's overrides of Arduino-Pico's precompiled BTstack."""

from pathlib import Path


def patch_l2cap(source):
    replacements = [
        (
            "static uint16_t l2cap_next_local_cid(void);",
            "static uint16_t l2cap_next_local_cid(bd_addr_type_t address_type);",
        ),
        (
            """static uint16_t l2cap_next_local_cid(void){
    do {
        if (l2cap_local_source_cid == 0xfffeu) {""",
            """static uint16_t l2cap_next_local_cid(bd_addr_type_t address_type){
    // LE dynamic CIDs are 0x0040..0x007f; Classic retains its wider range.
    // The shared counter can already exceed the LE range after Classic use.
    const uint16_t max_cid = address_type == BD_ADDR_TYPE_ACL ? 0xfffeu : 0x007fu;
    do {
        if (l2cap_local_source_cid >= max_cid) {""",
        ),
        (
            "channel->local_cid = l2cap_next_local_cid();",
            "channel->local_cid = l2cap_next_local_cid(address_type);",
        ),
    ]
    for original, replacement in replacements:
        if source.count(original) != 1:
            raise RuntimeError(
                "Bundled BTstack L2CAP source changed; review the LE CID patch "
                "in tools/btstack_overrides.py before building."
            )
        source = source.replace(original, replacement, 1)
    return source


def patch_sm(source):
    # In this version the SC responder emits JUST_WORKS_REQUEST but sends its
    # public key even while the application is waiting for the user's answer.
    # The existing PH1 wait state resumes at SEND_PUBLIC_KEY on confirmation.
    original = """        // responder
        sm_conn->sm_engine_state = SM_SC_SEND_PUBLIC_KEY_COMMAND;"""
    replacement = """        if (setup->sm_stk_generation_method == JUST_WORKS &&
            setup->sm_user_response != SM_USER_RESPONSE_CONFIRM){
            sm_conn->sm_engine_state = SM_PH1_W4_USER_RESPONSE;
        } else {
            sm_conn->sm_engine_state = SM_SC_SEND_PUBLIC_KEY_COMMAND;
        }"""
    if source.count(original) != 1:
        raise RuntimeError("Review the BTstack SC responder confirmation on upgrade.")
    return "#define ENABLE_LE_SECURE_CONNECTIONS\n" + source.replace(original, replacement)


def configure_build(env):
    framework = Path(env.PioPlatform().get_package_dir("framework-arduinopico"))
    sources = framework / "pico-sdk/lib/btstack/src"
    build_dir = Path(env.subst("$BUILD_DIR")) / "btstack_overrides"
    generated = build_dir / "src"
    generated.mkdir(parents=True, exist_ok=True)
    for name, patch in [("l2cap.c", patch_l2cap), ("ble/sm.c", patch_sm)]:
        source = sources / name
        target = generated / source.name
        patched = patch(source.read_text())
        if not target.exists() or target.read_text() != patched:
            target.write_text(patched)
    # Resolve these objects before the framework's prebuilt archive.
    library = env.BuildLibrary(str(build_dir / "override"), str(generated))
    env.Prepend(LIBS=[library])


# PlatformIO executes this as a post extra_script, after framework setup.
if "Import" in globals():
    Import("env")
    configure_build(env)
