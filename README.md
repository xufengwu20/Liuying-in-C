<div align="center">

# Robin in C (Universal)

**纯 C11 零引擎 · 跨平台实时 3D 角色驱动与渲染器**

**简体中文** | [English](README_EN.md)

[![Live Demo](https://img.shields.io/badge/在线体验-GitHub%20Pages-6366f1?style=flat-square&logo=github)](https://maracchi-konoenmuda.github.io/12-11-2026-Robin-in-C/)
[![Deploy Web](https://github.com/maracchi-konoenmuda/12-11-2026-Robin-in-C/actions/workflows/deploy-pages.yml/badge.svg)](https://github.com/maracchi-konoenmuda/12-11-2026-Robin-in-C/actions/workflows/deploy-pages.yml)
[![Native Builds](https://github.com/maracchi-konoenmuda/12-11-2026-Robin-in-C/actions/workflows/release-native.yml/badge.svg)](https://github.com/maracchi-konoenmuda/12-11-2026-Robin-in-C/actions/workflows/release-native.yml)
[![Language](https://img.shields.io/badge/C11-Pure%20Zero--Engine-0ea5e9?style=flat-square)](core/)
[![Platforms](https://img.shields.io/badge/平台-Web%20|%20Win%20|%20macOS%20|%20Linux%20|%20iOS%20|%20Android%20|%20HarmonyOS-10b981?style=flat-square)](#-硬件与平台支持)
[![License](https://img.shields.io/badge/License-Apache--2.0-f59e0b?style=flat-square)](LICENSE)

[在线体验](https://maracchi-konoenmuda.github.io/12-11-2026-Robin-in-C/) · [最新动态](#-最新动态) · [核心特性](#-核心特性) · [硬件与平台支持](#-硬件与平台支持) · [快速开始](#-快速开始) · [快捷键](#-交互与快捷键) · [项目架构](#-项目架构) · [开源协议](#-开源协议与版权声明)

</div>

---

## 简介

**Robin in C (Universal)** 是一个完全使用 **纯 C11** 编写、不依赖任何游戏引擎（无 Unity / Unreal / Python）的高性能实时 3D 角色驱动与渲染器。通过统一的 OpenGL 3.3 / OpenGL ES 3.0 / WebGL2 渲染后端与自适应 GPU 分级策略，它让 Robin 可以在 **Windows、macOS、Linux、iOS、Android 与鸿蒙（HarmonyOS）** 上流畅运行——无论是独立显卡、集成显卡还是手机端 GPU。

---

## 最新动态

- **[2026/12]** 正式发布 **Robin Universal**：代码量精简 **50.4%**（17,192 行 → 8,531 行），全模块 `-Wall -Wextra -Werror` 零警告通过。
- **[2026/12]** 上线 **GitHub Pages WebAssembly + WebGL2 网页版**，支持手机触控操作与 PWA 添加至主屏幕，17 张纹理经 WebP 无损/高质压缩由 **121.75 MiB 降至 3.85 MiB**。
- **[2026/12]** 深度硬件性能优化：采用 `GL_R11F_G11F_B10F` 渲染目标降低 50% HDR 显存带宽、阴影背面剔除减少 ~45% 阴影采样、WASM 零拷贝所有权转移立省 **67.7 MB 内存**。

---

## 核心特性

- **极简纯 C11 核心**：无第三方引擎依赖，原生可执行文件仅 **300–400 KB**；全平台共享同一套动作与几何内核。
- **完整实时动画与物理**：
  - 60 Hz 动作状态机、自适应交叉融合、7 种情绪与手势集调度
  - 解析 2-Bone 脚部贴地 IK、头发/丝带/裙摆弹簧物理系统
  - 手部与前臂裙摆防穿模校正（`H` / `J` 实时切换）
  - 眼神注视镜头、自动眨眼、眨眼眼球挤压与待机视线微动、14 种表情与元音口型测试
- **自适应多 GPU 分级**：启动时自动探测显卡型号与硬件上限（MSAA、纹理尺寸、浮点渲染目标），自动匹配 `Ultra / High / Medium / Low` 档位，无需 NVIDIA 独显即可流畅运行。
- **低开销渲染管线**：
  - 32 位 `GL_R11F_G11F_B10F` HDR 渲染目标（自动回退至 `RGBA16F` → `RGBA8`），带宽减半
  - 单次遍历 CPU 几何打包直写动态顶点缓冲 + Buffer Orphaning 消除 GPU 管线停顿
  - 暂停时旋转/缩放镜头自动跳过蒙皮、法线计算与阴影渲染（`pose_dirty` 缓存）

---

## 硬件与平台支持

### 操作系统与架构

| 平台 | 架构 | 图形后端 | 运行方式 |
| :--- | :--- | :--- | :--- |
| **Web 通用版** | 任意（WebAssembly） | WebGL2（自动映射 D3D12 / Metal / Vulkan / GLES） | [GitHub Pages 在线打开](https://maracchi-konoenmuda.github.io/12-11-2026-Robin-in-C/) |
| **Windows 10/11** | x86-64（无 FMA3 强制要求） / ARM64 | OpenGL 3.3 Core（SDL2 静态链接，零 DLL） | 独立 `.exe` |
| **macOS** | Universal（Apple Silicon + Intel） | OpenGL 3.3 Core（SDL2） | `.app` 应用包 |
| **Linux** | x86-64 / ARM64 | OpenGL 3.3 Core / GLES 3.0（SDL2） | 原生可执行文件 |
| **Android / 鸿蒙 2–4** | ARM64 | OpenGL ES 3.0（SDL2 触控） | 原生或浏览器 PWA |
| **iOS / 鸿蒙 NEXT (5+)** | ARM64 | WebGL2（Safari / 华为浏览器 PWA） | 添加至主屏幕全屏运行 |

### 自适应 GPU 渲染档位（支持运行时切换）

| 档位 | 适用显卡 | MSAA | HDR 目标 | 阴影分辨率 | 阴影采样 | 电影滤波 |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| **Ultra** (`F5`) | NVIDIA RTX/GTX、AMD RX、Intel Arc | 4x–8x | `R11F_G11F_B10F` | 4096² | 16+16 | 5×5 EEVEE 高斯 |
| **High** (`F6`) | Apple M1–M4、Intel Iris Xe、AMD 680M/780M 核显 | 4x | `R11F_G11F_B10F` | 2048² | 16+16 | 3×3 EEVEE 高斯 |
| **Medium** (`F7`) | Intel UHD、AMD Vega 核显、旗舰 Adreno / Mali / 华为 Maleoon | 2x | `R11F_G11F_B10F` / `RGBA8` | 1024² | 8+8 | 3×3 EEVEE 高斯 |
| **Low** (`F8`) | 老旧核显、入门手机 GPU、软件渲染回退 | 关闭 | `RGBA8` | 512² | 4+4 | 1×1 sRGB 直出 |

---

## 快速开始

### 方式一：浏览器直接体验（推荐，全设备免安装）

直接打开：**[https://maracchi-konoenmuda.github.io/12-11-2026-Robin-in-C/](https://maracchi-konoenmuda.github.io/12-11-2026-Robin-in-C/)**

- 手机端支持 **单指旋转、双指捏合缩放、双指平移**，并可在右上角折叠菜单中切换情绪、动作、开关与 GPU 画质。
- iOS / Android / 鸿蒙用户可使用浏览器的 **“添加到主屏幕”** 作为全屏 App 使用。

### 方式二：从源码编译原生版本

```bash
# Windows / macOS / Linux（使用 CMake + SDL2）
# Windows 默认自动静态拉取并链接 SDL2，生成零外部 DLL 的独立可执行文件
cmake -S native -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release

# 运行（支持自定义分辨率与画质档位）
./build/robin_live --pack web/assets/robin.pack --size 1280x720 --quality auto
```

### 方式三：本地编译 WebAssembly 版本

```bash
# 需要已安装 Emscripten (emcc)
sh web/build_web.sh
# 启动任意静态服务器预览 web/ 目录
python -m http.server 8080 --directory web
```

---

## 交互与快捷键

| 操作类别 | 鼠标 / 触控 / 快捷键 | 功能说明 |
| :--- | :--- | :--- |
| **视角操作** | 左键拖动 / 单指拖动 | 环绕旋转镜头 |
| | 滚轮 / 双指捏合 | 缩放（全身 ↔ 面部特写） |
| | 右键或中键拖动 / 双指拖动 | 平移镜头 |
| **镜头预设** | `F1` / `F2` / `F3` / `F4` | 全身 / 半身 / 面部特写 / 背面视角 |
| | `Home` / `R` / `0` · `T` | 重置视角 · 开关镜头跟随头部 |
| **情绪与动作** | `1` – `7` | 按情绪播放（1 平静 2 温暖 3 欢快 4 严肃 5 紧急 6 关切 7 惊讶） |
| | `←` / `→` · `Enter` / `G` | 选择手势集 · 播放当前手势（保持 2 秒） |
| | `Shift + Enter` · `U` · `I` · `X` | 持续保持手势 · 释放 · 回到待机 · 立即打断 |
| **表情与开关** | `L` / `F` / `B` / `A` / `M` | 注视镜头 / 切换 14 种表情 / 立即眨眼 / 自动眨眼 / 元音口型测试 |
| | `H` / `J` · `K` / `O` · `Space` | 裙摆手部/前臂防穿模 · 眨眼挤压/视线微动 · 暂停/继续 |
| **画质切换** | `F5` / `F6` / `F7` / `F8` | 实时切换 `Ultra` / `High` / `Medium` / `Low`（原生版） |

---

## 项目架构

```text
.
├── core/                       # 纯 C11 跨平台核心（零 OS / GPU 依赖）
│   ├── body.{c,h}              # robin.pack 加载、骨骼姿态、形态键与蒙皮
│   ├── motion*.{c,h}           # 60Hz 状态机、层级动画、2-Bone IK、弹簧物理
│   ├── skirt_touch.{c,h}       # 手部与前臂裙摆碰撞校正
│   ├── pupil.{c,h}             # 眨眼挤压与待机眼神微动驱动
│   ├── geom.{c,h}              # 单遍 CPU 法线/切线/描边壳打包与轨道相机
│   ├── live_app.{c,h}          # 平台无关交互控制器与 pose_dirty 缓存
│   └── rmath.h                 # 共享 3D 数学与轻量 JSON 解析头文件
├── renderer/                   # 自适应跨平台图形后端
│   ├── gpu_profile.h           # 运行时 GPU 能力探测与四档画质预设
│   ├── draw_gl.{c,h}           # OpenGL 3.3 / GLES 3.0 / WebGL2 渲染器
│   └── shaders/robin_gl_shaders.h  # 通用 GLSL 300 es / 330 core 着色器
├── web/                        # GitHub Pages WebAssembly + WebGL2 前端与压缩资源
├── native/                     # 统一 SDL2 原生宿主与 CMake 构建脚本
├── tools/convert_assets.py     # .rtex → WebP 无损/高质转换与校验脚本
└── .github/workflows/          # GitHub Pages 自动部署与多平台原生编译 CI
```

---

## 开源协议与版权声明

- **源代码**：本项目所有原创源代码（`core/`、`renderer/`、`native/`、`tools/` 及 `web/` 前端代码）基于 [**Apache License 2.0**](LICENSE) 开源。
- **游戏与角色美术资源**：`web/assets/` 中的模型、骨骼、动画、渲染参数与贴图资源（涉及《崩坏：星穹铁道》知更鸟 / Robin 与《绝区零》相关美术资产）版权归 **米哈游 / HoYoverse / COGNOSPHERE** 所有，**不适用** Apache-2.0 协议，仅用于非商业性质的同人交流、学习与实时渲染技术研究，详见 [NOTICE](NOTICE)。
