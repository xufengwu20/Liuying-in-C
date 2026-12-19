<div align="center">

# Robin in C (Universal)

**Pure C11 Zero-Engine · Cross-Platform Real-Time 3D Character Viewer**

[简体中文](README.md) | **English**

[![Live Demo](https://img.shields.io/badge/Live%20Demo-GitHub%20Pages-6366f1?style=flat-square&logo=github)](https://maracchi-konoenmuda.github.io/12-11-2026-Robin-in-C/)
[![Deploy Web](https://github.com/maracchi-konoenmuda/12-11-2026-Robin-in-C/actions/workflows/deploy-pages.yml/badge.svg)](https://github.com/maracchi-konoenmuda/12-11-2026-Robin-in-C/actions/workflows/deploy-pages.yml)
[![Native Builds](https://github.com/maracchi-konoenmuda/12-11-2026-Robin-in-C/actions/workflows/release-native.yml/badge.svg)](https://github.com/maracchi-konoenmuda/12-11-2026-Robin-in-C/actions/workflows/release-native.yml)
[![Language](https://img.shields.io/badge/C11-Pure%20Zero--Engine-0ea5e9?style=flat-square)](core/)
[![Platforms](https://img.shields.io/badge/Platforms-Web%20|%20Win%20|%20macOS%20|%20Linux%20|%20iOS%20|%20Android%20|%20HarmonyOS-10b981?style=flat-square)](#-hardware--platform-support)
[![License](https://img.shields.io/badge/License-Apache--2.0-f59e0b?style=flat-square)](LICENSE)

[Live Demo](https://maracchi-konoenmuda.github.io/12-11-2026-Robin-in-C/) · [News](#-news) · [Key Features](#-key-features) · [Hardware & Platforms](#-hardware--platform-support) · [Quick Start](#-quick-start) · [Controls](#-controls) · [Architecture](#-architecture) · [License](#-license--asset-notice)

</div>

---

## About

**Robin in C (Universal)** is a standalone, zero-engine real-time 3D character viewer written in **pure C11** (no Unity, Unreal, or Python runtime). Powered by a unified OpenGL 3.3 / OpenGL ES 3.0 / WebGL2 renderer with automatic GPU tier detection, it runs smoothly across **Windows, macOS, Linux, iOS, Android, and HarmonyOS**—on discrete GPUs, integrated GPUs, and mobile SoCs alike.

---

## News

- **[2026/12]** Released **Robin Universal**: trimmed codebase by **50.4%** (17,192 → 8,531 lines), compiling cleanly under `-Wall -Wextra -Werror` across x86-64 and ARM64.
- **[2026/12]** Launched **GitHub Pages WebAssembly + WebGL2** viewer with mobile touch controls and PWA support; compressed all 17 textures from **121.75 MiB → 3.85 MiB** WebP (bit-for-bit lossless on all data maps).
- **[2026/12]** Deep CPU/RAM/GPU optimizations: 32-bit `GL_R11F_G11F_B10F` HDR targets (50% less bandwidth), shadow backface early-out (~45% fewer shadow fetches), and zero-copy WASM ownership saving **67.7 MB RAM**.

---

## Key Features

- **Lean Pure-C11 Core**: Zero game-engine overhead, standalone native binaries around **300–400 KB**, sharing one core across Web and Native.
- **Full Real-Time Animation & Physics**:
  - 60 Hz state machine, adaptive crossfading, 7 moods, and gesture set playback
  - Analytical 2-bone foot-plant IK and spring physics for hair, ribbons, and skirt
  - Hand and forearm skirt collision correction (`H` / `J` live toggles)
  - Camera look-at, automatic & manual blinks, eye squash, idle eye glance, 14 face poses, and vowel mouth test
- **Adaptive Multi-GPU Scaling**: Probes `GL_VENDOR`, `GL_RENDERER`, `GL_MAX_SAMPLES`, `GL_MAX_TEXTURE_SIZE`, and float render-target support at startup to pick `Ultra / High / Medium / Low` automatically—no NVIDIA GPU required.
- **Low-Overhead Rendering Pipeline**:
  - 32-bit `GL_R11F_G11F_B10F` HDR render targets (with graceful `RGBA16F` → `RGBA8` fallback)
  - Single-pass CPU geometry packing directly into the dynamic VBO + buffer orphaning to eliminate GPU stalls
  - `pose_dirty` caching skips skinning, geometry, VB upload, and shadow pass when orbiting while paused

---

## Hardware & Platform Support

### Operating Systems & Architectures

| Platform | Architecture | Graphics Backend | Distribution |
| :--- | :--- | :--- | :--- |
| **Web (Universal)** | Any (WebAssembly) | WebGL2 (D3D12 / Metal / Vulkan / GLES) | [GitHub Pages Live Demo](https://maracchi-konoenmuda.github.io/12-11-2026-Robin-in-C/) |
| **Windows 10/11** | x86-64 (no FMA3 required) / ARM64 | OpenGL 3.3 Core (static SDL2, zero DLLs) | Standalone `.exe` |
| **macOS** | Universal (Apple Silicon + Intel) | OpenGL 3.3 Core (SDL2) | `.app` bundle |
| **Linux** | x86-64 / ARM64 | OpenGL 3.3 Core / GLES 3.0 (SDL2) | Native binary |
| **Android / HarmonyOS 2–4** | ARM64 | OpenGL ES 3.0 (SDL2 + Touch) | Native or Browser PWA |
| **iOS / HarmonyOS NEXT (5+)** | ARM64 | WebGL2 (Safari / Huawei Browser PWA) | Add to Home Screen |

### Adaptive GPU Quality Tiers (Switchable Live)

| Tier | Target GPUs | MSAA | HDR Target | Shadow Map | Shadow Taps | Film Filter |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| **Ultra** (`F5`) | NVIDIA RTX/GTX, AMD RX, Intel Arc | 4x–8x | `R11F_G11F_B10F` | 4096² | 16+16 | 5×5 EEVEE Gaussian |
| **High** (`F6`) | Apple M1–M4, Intel Iris Xe, AMD 680M/780M iGPU | 4x | `R11F_G11F_B10F` | 2048² | 16+16 | 3×3 EEVEE Gaussian |
| **Medium** (`F7`) | Intel UHD, AMD Vega iGPU, flagship Adreno / Mali / Maleoon | 2x | `R11F_G11F_B10F` / `RGBA8` | 1024² | 8+8 | 3×3 EEVEE Gaussian |
| **Low** (`F8`) | Older iGPUs, budget mobile GPUs, software fallbacks | Off | `RGBA8` | 512² | 4+4 | 1×1 sRGB OETF |

---

## Quick Start

### Option 1: Open in Browser (Recommended, Zero Install)

Visit **[https://maracchi-konoenmuda.github.io/12-11-2026-Robin-in-C/](https://maracchi-konoenmuda.github.io/12-11-2026-Robin-in-C/)**

- Supports **1-finger orbit, 2-finger pinch zoom, and 2-finger pan** on phones/tablets, plus a collapsible control drawer for moods, gestures, toggles, and GPU quality.
- Use **"Add to Home Screen"** on iOS, Android, or HarmonyOS for a fullscreen app experience.

### Option 2: Build Native Binary from Source

```bash
# Windows / macOS / Linux (CMake + SDL2)
# Windows defaults to static FetchContent SDL2 for a zero-DLL standalone .exe
cmake -S native -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release

# Run with optional window size and GPU tier
./build/robin_live --pack web/assets/robin.pack --size 1280x720 --quality auto
```

### Option 3: Build WebAssembly Bundle Locally

```bash
# Requires Emscripten (emcc)
sh web/build_web.sh
python -m http.server 8080 --directory web
```

---

## Controls

| Category | Mouse / Touch / Keys | Action |
| :--- | :--- | :--- |
| **Camera** | Left drag / 1-finger drag | Orbit camera |
| | Wheel / 2-finger pinch | Zoom (full body ↔ face close-up) |
| | Right or Middle drag / 2-finger drag | Pan camera |
| **Presets** | `F1` / `F2` / `F3` / `F4` | Full body / Waist-up / Face close-up / Behind |
| | `Home` / `R` / `0` · `T` | Reset view · Toggle follow head |
| **Moods & Gestures** | `1` – `7` | Play by mood (1 calm, 2 warm, 3 cheerful, 4 serious, 5 urgent, 6 concerned, 7 surprised) |
| | `Left` / `Right` · `Enter` / `G` | Select gesture set · Play gesture (2 s hold) |
| | `Shift + Enter` · `U` · `I` · `X` | Hold gesture · Release · Idle · Interrupt |
| **Face & Switches** | `L` / `F` / `B` / `A` / `M` | Look-at / Cycle 14 face poses / Blink / Auto-blink / Vowel mouth test |
| | `H` / `J` · `K` / `O` · `Space` | Skirt hand/forearm collision · Eye squash/glance · Pause/resume |
| **GPU Tier** | `F5` / `F6` / `F7` / `F8` | Live switch `Ultra` / `High` / `Medium` / `Low` (native) |

---

## Architecture

```text
.
├── core/                       # Pure C11 portable engine (zero OS / GPU deps)
│   ├── body.{c,h}              # robin.pack loader, posing, shape keys, skinning
│   ├── motion*.{c,h}           # 60 Hz state machine, layers, 2-bone IK, spring physics
│   ├── skirt_touch.{c,h}       # Hand & forearm skirt collision correction
│   ├── pupil.{c,h}             # Blink eye squash & idle eye glance driver
│   ├── geom.{c,h}              # Single-pass CPU normals/tangents/outline VB & orbit camera
│   ├── live_app.{c,h}          # Platform-agnostic controller & pose_dirty caching
│   └── rmath.h                 # Shared 3D math & minimal JSON setting helpers
├── renderer/                   # Adaptive cross-platform graphics backend
│   ├── gpu_profile.h           # Runtime GPU capability probing & 4-tier presets
│   ├── draw_gl.{c,h}           # OpenGL 3.3 / GLES 3.0 / WebGL2 renderer
│   └── shaders/robin_gl_shaders.h  # Dual GLSL 300 es / 330 core shaders
├── web/                        # GitHub Pages WebAssembly + WebGL2 app & WebP assets
├── native/                     # Unified SDL2 native host & CMake build
├── tools/convert_assets.py     # .rtex → WebP lossless/high-quality converter
└── .github/workflows/          # GitHub Pages deploy & multi-OS native release CI
```

---

## License & Asset Notice

- **Source Code**: All original source code (`core/`, `renderer/`, `native/`, `tools/`, and web frontend code under `web/`) is licensed under the [**Apache License 2.0**](LICENSE).
- **Game & Character Assets**: The 3D model, rig, animation, look/shader reference, and texture assets under `web/assets/` (derived from *Honkai: Star Rail* — Robin — and *Zenless Zone Zero*) are the intellectual property of **COGNOSPHERE / HoYoverse / miHoYo**. They are **not** covered by Apache-2.0 and are included strictly for non-commercial fan, educational, and real-time rendering research purposes. See [NOTICE](NOTICE) for details.
