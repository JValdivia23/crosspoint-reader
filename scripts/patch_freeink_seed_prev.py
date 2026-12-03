from pathlib import Path

Import("env")

PROJECT_DIR = Path(env.subst("$PROJECT_DIR"))
DISPLAY_DIR = PROJECT_DIR / "freeink-sdk" / "libs" / "display" / "FreeInkDisplay"


def ensure_patched(path: Path, marker: str, target: str, replacement: str) -> None:
    if not path.exists():
        return
    text = path.read_text()
    if marker in text:
        return
    if target not in text:
        raise RuntimeError(f"patch_freeink_seed_prev: target not found in {path}")
    path.write_text(text.replace(target, replacement, 1))
    print(f"Patched FreeInk seedPreviousFrame: {path.relative_to(PROJECT_DIR)}")


ensure_patched(
    DISPLAY_DIR / "include" / "FreeInkDisplay.h",
    "seedPreviousFrameFromBuffer()",
    "  void syncRedRamFromFrameBuffer();",
    "  void syncRedRamFromFrameBuffer();\n"
    "  // Seed the controller's OLD-frame RAM plane directly from the current framebuffer\n"
    "  // and allow an immediate non-flashing FAST_REFRESH after deep-sleep wake.\n"
    "  void seedPreviousFrameFromBuffer();",
)

ensure_patched(
    DISPLAY_DIR / "src" / "FreeInkDisplay.cpp",
    "void FreeInkDisplay::seedPreviousFrameFromBuffer()",
    "void FreeInkDisplay::syncRedRamFromFrameBuffer() {",
    "void FreeInkDisplay::seedPreviousFrameFromBuffer() {\n"
    "  if (!_driver || !frameBuffer) return;\n"
    "  DisplayPmLock pmLock;\n"
    "  syncPendingAsync();\n"
    "  if (_inverted) invertBytes(frameBuffer, bufferSize);\n"
    "  _driver->seedPreviousFrame(_bus, frameBuffer);\n"
    "  if (_inverted) invertBytes(frameBuffer, bufferSize);\n"
    "  _redRamSynced = true;\n"
    "}\n\n"
    "void FreeInkDisplay::syncRedRamFromFrameBuffer() {",
)

ensure_patched(
    DISPLAY_DIR / "src" / "driver" / "Ssd1677Driver.cpp",
    "Caller explicitly seeded on-glass baseline",
    "  setRamArea(bus, 0, 0, _w, _h);\n"
    "  writeRam(bus, CMD_WRITE_RAM_RED, buf, _bufferSize);\n"
    "}",
    "  setRamArea(bus, 0, 0, _w, _h);\n"
    "  writeRam(bus, CMD_WRITE_RAM_RED, buf, _bufferSize);\n"
    "  // Caller explicitly seeded on-glass baseline: allow immediate FAST_REFRESH after deep sleep.\n"
    "  _needsInitialFull = false;\n"
    "}",
)

ensure_patched(
    DISPLAY_DIR / "src" / "driver" / "Uc8179Driver.h",
    "void seedPreviousFrame(EpdBus& bus, const uint8_t* buf) override;",
    "  void skipInitialResync() override;",
    "  void skipInitialResync() override;\n"
    "  void seedPreviousFrame(EpdBus& bus, const uint8_t* buf) override;",
)

ensure_patched(
    DISPLAY_DIR / "src" / "driver" / "Uc8179Driver.cpp",
    "void Uc8179Driver::seedPreviousFrame(",
    "void Uc8179Driver::skipInitialResync() { _needFullClear = false; }",
    "void Uc8179Driver::skipInitialResync() { _needFullClear = false; }\n\n"
    "void Uc8179Driver::seedPreviousFrame(EpdBus& bus, const uint8_t* buf) {\n"
    "  if (!buf) return;\n"
    "  streamPlane(bus, CMD_DTM1, buf);\n"
    "  _oldPlaneValid = true;\n"
    "  _needFullClear = false;\n"
    "}",
)

ensure_patched(
    DISPLAY_DIR / "src" / "driver" / "Uc8279X4Driver.h",
    "void seedPreviousFrame(EpdBus& bus, const uint8_t* buf) override;",
    "  void skipInitialResync() override;",
    "  void skipInitialResync() override;\n"
    "  void seedPreviousFrame(EpdBus& bus, const uint8_t* buf) override;",
)

ensure_patched(
    DISPLAY_DIR / "src" / "driver" / "Uc8279X4Driver.cpp",
    "void Uc8279X4Driver::seedPreviousFrame(",
    "void Uc8279X4Driver::skipInitialResync() { _needFullClear = false; }",
    "void Uc8279X4Driver::skipInitialResync() { _needFullClear = false; }\n\n"
    "void Uc8279X4Driver::seedPreviousFrame(EpdBus& bus, const uint8_t* buf) {\n"
    "  if (!buf) return;\n"
    "  streamPlane(bus, CMD_DTM1, buf);\n"
    "  _oldPlaneValid = true;\n"
    "  _needFullClear = false;\n"
    "}",
)
