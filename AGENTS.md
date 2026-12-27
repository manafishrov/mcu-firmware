# AGENTS.md

## Purpose

Thruster firmware for the Raspberry Pi Pico / Pico 2 used by the Manafish
ROV. Single binary supports two runtime-selectable ESC protocols: DShot
(digital) and PWM (analog). Communicates with the host firmware over USB CDC.

## Stack

- C11, Pico SDK (fetched by CMake)
- arm-none-eabi-gcc 13 (`gcc-arm-embedded-13`), CMake, Make, picotool, picocom
- clang-format, clang-tidy
- Unity for host-side unit tests
- Nix flake + direnv for the dev shell

## Structure

- `src/` — firmware sources (`main.c`, `usb_comm.*`, `runtime_config.*`,
  `log.*`, `dshot/`, `pwm/`, `control/`, `imu/`). Core 1 owns SPI and pure
  control; core 0 owns USB, motor outputs and safety arbitration.
- `third_party/bmi270/` — pinned official Bosch driver/config image and license;
  excluded from project formatting and lint fixes.
- `docs/PICO_CONTROL_PROTOCOL.md` — read before changing control math, USB
  framing/settings, cross-core ownership, or maintenance transitions.
- `scripts/control_smoke.py` — coordinator-operated neutral-output hardware smoke
  test; requires explicit `--execute`, stopped Pi service and disconnected ESCs.
- `tests/` — Unity tests (`test_*.c`), `mocks/`, `stubs/`, `support/`,
  `unity/`, and `test_startup_commands.py` (compiles the real startup function
  with recording C stubs), the standalone Bosch SPI/USB buffer emulators,
  `test_esc_bootloader.c` (real ESC flasher against simulated AM32 and BLHeli
  bootloaders on a virtual one-wire UART, with power cuts at every step), and
  `test_control_runtime.py` (real runtime/transport against a fake SDK),
  `test_control_smoke.py` (offline checks of bench evidence handling), and
  `test_build_identity.py` (CMake release/development metadata and real USB replies;
  requires host CMake, not the Pico SDK).
- `CMakeLists.txt`, `pico_sdk_import.cmake` — build setup
- `Makefile` — wraps CMake for the common targets
- `flake.nix` — the one toolchain (Arm GCC 13, LLVM 19, CMake) for
  developers, CI and release builds. CMake fetches the SDK pinned in
  `pico_sdk_import.cmake`; no shell SDK override.
- `cmake/control_memory.cmake` — checked SDK linker-fragment overrides for the
  real 16 KiB core0 stack. Preserve upstream TLS/platform sections and core1's
  explicit 8 KiB BSS stack; do not fix SDK upgrades by changing only a path.

## Commands

Use the dev shell (`direnv allow` in repo, or `nix develop`). Then:

- Help: `make help`
- Build: `make build-pico` / `make build-pico2`
- Flash: `make flash-pico` / `make flash-pico2`
- Clean: `make clean`
- Debug serial: `picocom -b 115200 /dev/ttyACM0` (Linux) or
  `/dev/tty.usbmodem*` (Darwin)

### Quality (must pass before flashing or merging)

```sh
make format-check
make lint-check          # clang-tidy with -Werror
make test                # Unity, Python/C regressions and memory-verifier tests
make build-pico         # includes real ELF/map memory verification
make build-pico2        # includes real ELF/map memory verification
```

Auto-fix: `make format`, `make lint`.

Pre-commit hook runs `clang-format` on staged files. Install once:
`pre-commit install`.

## Rules

- Keep DShot and PWM behind the runtime selector in `runtime_config.*`. Don't
  fork the codebase per protocol.
- `src/esc_bootloader/` flashes ESCs: `wire.c` is the shared one-wire protocol,
  `am32.c` and `bluejay.c` know one kind of ESC each, and `bank.c` handles all
  eight. It never writes to an ESC whose board name differs from the image's,
  unless the user named the board by hand, and it makes each ESC stay in its
  bootloader until the flash is verified. Keep both: the wrong image can destroy
  an ESC, and the second is what makes a power cut recoverable.
- USB protocol lives in `usb_comm.*`. Changes here must be reflected in
  whatever host (firmware/app) consumes it.
- Match existing C style; no warnings in `lint-check`.
- CI (`ci.yml`) and releases (`build.yml`) run every build step inside
  `nix develop`, so they use exactly the flake's compiler and print
  `arm-none-eabi-gcc --version`. Don't reintroduce apt toolchains.
- Arm GCC stays on the explicit `gcc-arm-embedded-13` attribute. The AM32 ESC
  flasher bit-bangs a 19200-baud UART and is proven on hardware with GCC 13;
  ESC flashing failed in the field after a release build moved to GCC 14.
  Change the major only with an ESC flashing test on a real ROV.
- LLVM 19 is the validated lint/format baseline. The dev shell exports its
  binaries as Make's `CLANG_FORMAT` / `CLANG_TIDY`, because Darwin's stdenv
  puts a newer clang first on PATH. Before upgrading it, assess new
  diagnostics separately; preserve controller math and vendor bytes rather
  than folding a broad source cleanup into a lock update.
- In lint commands, keep GCC-internal headers after target libc and Clang headers
  with `-idirafter`; prioritizing GCC's `stdint.h` breaks Clang constant macros.
- Don't widen the toolchain (extra deps, alternative SDKs) without reason.
- Don't push without being asked. Required PR CI builds both Pico and Pico 2
  and runs `tests/test_linker_memory.py` on each ELF/map. Release builds run the
  same verification. A host/mock test or a build against an older SDK does not
  validate an SDK upgrade. Record the actual configured SDK path/version.

## Releases

**Never cut a release without being explicitly asked, and confirm the version
and release notes back to the user before doing anything.**

- Bump the macros in `src/version.h`:
  `MCU_FIRMWARE_VERSION_MAJOR/MINOR/PATCH` to match `vX.Y.Z`.
- Commit message: `chore(release): vX.Y.Z`.
- Tag: `git tag vX.Y.Z` then `git push --tags` — pushing the tag triggers
  `.github/workflows/build.yml`, which builds Pico and Pico 2 `.uf2`
  artifacts in the Nix dev shell and creates a **draft** GitHub release with
  auto-generated notes. Edit and publish manually.
- Pre-releases use `vX.Y.Z-rc.N` and are auto-marked prerelease.
- Quality gates above must pass first.

Workflow before tagging: confirm the bumped version with the user, confirm
the release notes text, then commit, tag, push.

## Commits

Conventional Commits, focused on **why**.

```
<type>(<scope>): <subject>

[body explaining why, ~72 char wrap]
```

- Types: `feat`, `fix`, `refactor`, `perf`, `docs`, `chore`, `ci`, `build`,
  `revert`. `chore(deps)` reserved for Renovate.
- Scopes: `control`, `imu`, `dshot`, `pwm`, `usb`, `config`, `log`, `tests`, `cmake`, `flake`,
  `ci`.
- Subject: imperative, lowercase, ≤72 chars, no period.

## Keep this file useful

If you add a top-level source dir, change Makefile targets, swap toolchain
pieces, or alter the quality gates — update this file in the same commit.
