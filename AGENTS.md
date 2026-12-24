# Agent Guidelines — `pcsx2probe` (Agnostic Instrumentation Fork)

`pcsx2probe` is a **100% game-agnostic** PCSX2 fork providing generic IPC and instrumentation primitives (PINE extensions, detached probe overlay `0x8E`/`0x8F`, dynarec-safe `WriteEECode32` `0x90`, poll-scheduled controller opcodes `0x8C`/`0x8D`/`0x91`/`0x92`, non-halting EE execution call-taps `0xA0`–`0xA2`, and non-halting EE hardware memory watchpoints `0xA3`–`0xA5`).

## Public Repository, Zero-Leak & Strict Agnosticism
- **Public repo — zero personal/local leaks:** This repository is **public**. **Never** commit personal data (real name, personal email — use GitHub noreply email only, computer/host names, local user paths such as `C:\Users\...`), credentials, or API tokens anywhere in code, comments, docs, or commit metadata.
- **Never** mention, reference, or commit third-party game titles, serials, copyrighted BIOS/disc assets, external engines, or external port software anywhere in this repo (code, comments, docs, or commit messages).
- **Never** hardcode game-specific debug UI, memory addresses, or titles in C++; expose generic PINE/IPC primitives driven externally.

## Layout & Build
- `pcsx2/` — Emulator core (EE, IOP, VUs, GS, SPU2, `PINE.*`, `ProbeEETrace.*`, `ImGui/`).
- `pcsx2-qt/` — Qt desktop frontend (`ProbeOverlayWindow.*`, debugger, UI).
- `common/` — Shared utilities and platform abstractions.
- `tests/ctest/` — Unit tests. Avoid modifying `3rdparty/` unless strictly required.
- **Windows rebuild:** `.\tools\build_probe.ps1`. Format C++ changes with `git clang-format` when appropriate.

## Engineering Discipline
- Preserve existing emulation timing, compatibility, and behavior outside the intended instrumentation change.
- Keep platform-specific code and graphics backend hooks properly guarded; avoid broad refactors.
- Never open PRs, issues, or comments on upstream PCSX2 GitHub via automation.
