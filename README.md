# AURA: Autonomous Unsupervised Feature-Tracking for Real-Time Deep-Space Navigation
*This README file obeys the writing rules of [ASD-STE100](https://en.wikipedia.org/wiki/Simplified_Technical_English).*

AURA is a deterministic embedded vision framework for real-time edge computing, autonomous surface feature extraction, and adaptive telemetry in deep-space conditions.

![AURA Concept Infographic](https://raw.githubusercontent.com/techn0man1ac/AURA/refs/heads/main/Img/AURA_Simple_Idea.png)

AURA gives a solution for communication limits (intermittent downlinks and signal delays of many minutes) during autonomous proximity operations near unknown celestial bodies. It also operates in strict avionics resource limits. Tests at Technology Readiness Level 4 (TRL 4) give satisfactory results for this architecture. The architecture operates in a deterministic, bare-metal memory sandbox that obeys ECSS Category D software standards.

[![TRL](https://img.shields.io/badge/TRL-4-blue.svg)](#-building-and-running-the-simulation)
[![ECSS](https://img.shields.io/badge/ECSS--E--ST--40C-Category%20D-blue.svg)](#-project-evolution)
[![Architecture](https://img.shields.io/badge/Target-LEON3%20%2F%20SPARC%20V8-informational.svg)](#-technical-architecture--aerospace-constraints)
[![License](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

---

## 🛰️ Mission Context & Operational Philosophy

Deep-space missions (for example, asteroid rendezvous, comet flybys, and lunar descents) cannot use continuous ground-in-the-loop control. Standard raw image payloads (1020x1020 px, 8-bit monochromatic frames, approximately 1.04 MB) fill small Deep Space Network (DSN) passes with large areas of empty space background.

AURA changes usual pixel streaming with an **Information-Theoretic Perception Paradigm**:
> **"Systems must send information in sequence of its mathematical and physical value, and not transmit uniform raw pixels."**

![AURA V0.3 Progressive Downlink Stream demo](https://raw.githubusercontent.com/techn0man1ac/AURA/refs/heads/main/Img/AURA_V0_3_Progressive_Downlink_Stream.png)

This link shows a short [idea](https://raw.githubusercontent.com/techn0man1ac/AURA/refs/heads/main/Img/AURA_V0_3_Progressive_Downlink_Stream.gif) demonstration.

### Primary Functions:
1. **Autonomous Optical Edge Gating:** The framework calculates local information density with integer Shannon entropy. It removes 100% of empty space background on board.
2. **Directional Landmark Tracking:** The framework finds surface features (crater rims, boulders, limbs) with local 4-bit anisotropic gradient vectors. Autonomous GNC (Guidance, Navigation, and Control) and Visual Odometry loops can directly use these data.
3. **Multi-Tier Progressive Telemetry (L0–L4):** The framework adjusts data products from 240-byte landmark clouds to selected region-of-interest (ROI) surface segments.
4. **Resilient Sandbox Isolation:** The framework operates deterministically without an operating system or dynamic memory allocation (`malloc`). This method prevents heap fragmentation and keeps Worst-Case Execution Time (WCET) in limits.

---

## 📊 Empirical Telemetry Benchmarks & Downlink Hierarchy

Tests on high-resolution deep-space small-body datasets show that AURA gives an adaptive downlink spectrum for real-time link budgets:

| Tier | Format & Data Layout | Payload Size (Wire) | Data Reduction | Acceleration | Operational Mission Use |
| :---: | :--- | :---: | :---: | :---: | :--- |
| **L0** | Packed (X, Y) coordinate stream (20-bit records, 3 B/point) | **~240 Bytes** | **99.98%** | **~4,250×** | Fast limb tracking and optical centroiding during narrow DSN passes |
| **L1** | 32-bit descriptors (X, Y + 4-bit edge vector angle + intensity) | **~320 Bytes** | **99.97%** | **~3,250×** | Directional landmark matching and topological surface tracking (ORB-type features) |
| **L2** | 64x64 adaptive grid (16px blocks) of local Shannon entropy | **16.4 KiB** | **98.45%** | **64.39×** | Scene complexity topography and onboard cross-validation diagnostics |
| **L3** | **Sparse Gated ROI (Logical UNION A ∪ B):** High-entropy pixel blocks | **~330 KiB** | **68.80% – 80%** | **~3.22×** | **Primary Scientific Mode:** Crater and boulder textures without loss and without space vacuum |
| **L4** | Full frame verification raster through Opposing Vertical Scan | **1,056,796 Bytes** | **0.00%** | **1.00×** | Baseline verification reference (framing overhead is a maximum of **+1.58%**) |

> **Structural Validation:** Empirical correlation shows that **more than 59.9% of all found contrast landmarks are directly inside the top 10% highest-entropy blocks**. This result confirms that local Shannon entropy tracks physical surface structures.

---

## 🔒 Technical Architecture & Aerospace Constraints

The firmware obeys strict space avionics specifications (for example, the **Cobham Gaisler GR712RC Dual-Core LEON3 SPARC V8** architecture that operates at **250 MIPS**):

* **Deterministic Static Sandbox:** The firmware operates in a strict **16 MB RAM partition** (`0x3FFF0000` to `0x40FF0000`). The code does not use dynamic memory management (`malloc`, `free`, `calloc`).
* **Zero Floating-Point Unit (FPU) Overhead:** Fixed-point integer mathematical models fully replace standard math routines (`float`, `double`, `log2f`). A precomputed **Q8-format lookup table (`log2_q8[257]`)** calculates base-2 logarithms in single-cycle integer arithmetic (the image that follows shows this).
* **Hardware Trap Mitigation (SPARC Trap 0x07):** Register bit-shifts serialize multidimensional telemetry words byte-by-byte before hardware interface flushing. This method fully prevents unaligned word memory access errors (**Data Access Alignment Traps**).
* **O(N) Cache Optimization:** Histogram binning includes an active-bin tracking stack. This stack limits clearing operations to $O(N)$ complexity (where $N$ is the number of active grayscale levels for each block) and keeps internal CPU cache integrity.

![AURA log2 Q8 Visualization](https://raw.githubusercontent.com/techn0man1ac/AURA/refs/heads/main/Img/log2_q8_visualization_en.png)

---

## 🧬 Project Evolution

1. **Algorithmic Modeling (Python):** We tested multivariate Shannon entropy for fast image block selection in the open-source prototype [Entropy-Image-Prioritization](https://github.com/techn0man1ac/Entropy-Image-Prioritization).
2. **Microcontroller Proof-of-Concept (C/C++):** We tested the algorithm on small commercial microcontrollers (`EIP_ESP32S3`) to measure clock-cycle budgets and memory layouts.
3. **Aerospace Flight-Grade Port (Bare-Metal SPARC V8):** We wrote the code again in pure ANSI C for radiation-hardened LEON3 processors under ECSS Category D rules. This version removes FPU instructions and dynamic heaps.
4. **AI-Augmented Systems Engineering:** Conversational AI toolchains served as a high-level functional compiler to make the architecture translation faster. Then, we did static analysis, cross-compilation with Frontgrade Gaisler BCC2, and software-in-the-loop (SIL) tests in Renode.

---

## 📡 High-Density Telemetry Protocol & Bit-Allocation Specification

To prevent high CPU parsing overhead and communication channel saturation, AURA does not use ASCII, JSON, or text serialization in the real-time processing loop. The system packs telemetry metrics directly into big-endian **32-bit unsigned integer registers (`uint32`)** and dense byte streams down to the accurate bit boundaries.

---

### 1. Level 0 (L0): 20-Bit Ultra-Sparse Coordinate Packing (`MARKER_L0_HEADER = 0x5B`)

![AURA Level 0 visualization](https://raw.githubusercontent.com/techn0man1ac/AURA/refs/heads/main/Img/AURA_L0.png)

In L0 mode, the protocol removes 4-byte padding fully. It packs coordinates in sequence into **3 consecutive bytes (24 bits)** for each point to maximize DSN bandwidth efficiency:

* **Byte 0:** `COORD_X[9:2]` (Upper 8 bits of X)
* **Byte 1:** `COORD_X[1:0]` (Lower 2 bits of X) `|` `COORD_Y[9:6]` (Upper 4 bits of Y)
* **Byte 2:** `COORD_Y[5:0]` (Lower 6 bits of Y) `|` `00` (Zero padding).

*Efficiency Gain:* Only **300 bytes of payload** are necessary to transmit 100 surface landmarks. This method decreases data volume by **99.98%** compared to the raw frame.

---

### 2. Level 1 (L1): 32-Bit Directional Surface Landmark Word (`MARKER_L1_HEADER = 0xB1`)

![AURA Level 1 visualization](https://raw.githubusercontent.com/techn0man1ac/AURA/refs/heads/main/Img/AURA_L1.png)

Level 1 changes raw $(X, Y)$ coordinate points into orientation-aware topological descriptors without floating-point math:

| Bit Range | Field Name | Width | Type | Description |
| :---: | :--- | :---: | :---: | :--- |
| **[31:28]** | `RESERVED` | 4 bits | — | Reserved for status flags or parity check (default: `0x0`) |
| **[27:18]** | `COORD_X` | 10 bits | `uint10` | Horizontal pixel coordinate across camera matrix (range 0..1019 px) |
| **[17:8]** | `COORD_Y` | 10 bits | `uint10` | Vertical pixel coordinate across camera matrix (range 0..1019 px) |
| **[7:4]** | `GRAD_VECTOR` | 4 bits | `uint4` | Local anisotropic gradient direction angle ($0..15 \approx 22.5^\circ$ sectors) |
| **[3:0]** | `LUMINANCE` | 4 bits | `uint4` | Quantized local luminance intensity at landmark center ($I \gg 4$) |

---

### 3. Level 2 (L2): 32-Bit Shannon Entropy Grid Word (`MARKER_L2_ENTROPY = 0xD1`)

![AURA Level 2 visualization](https://raw.githubusercontent.com/techn0man1ac/AURA/refs/heads/main/Img/AURA_L2.png)

The protocol packs each spatial block in the $64 \times 64$ terrain map into one 4-byte telemetry word:

| Bit Range | Field Name | Width | Type | Description |
| :---: | :--- | :---: | :---: | :--- |
| **[31:24]** | `SYNC_MARKER` | 8 bits | `uint8` | Frame sync and protocol identifier (`0xD1`) |
| **[23:16]** | `COL_INDEX` | 8 bits | `uint8` | Block column coordinate layout ($X$-axis grid index, 0..63) |
| **[15:8]** | `ROW_INDEX` | 8 bits | `uint8` | Block row coordinate layout ($Y$-axis grid index, 0..63) |
| **[7:0]** | `ENTROPY_X10` | 8 bits | `uint8` | Scaled Shannon Entropy value ($\text{Entropy} \times 10$, range 0..80 bits/pixel) |

---

### 4. Level 3 (L3): Sparse Gated ROI Block Stream (`MARKER_L3_HEADER = 0xD3`)

![AURA Level 3 visualization](https://raw.githubusercontent.com/techn0man1ac/AURA/refs/heads/main/Img/AURA_L3.png)

L3 is the **primary scientific downlink mode** of AURA. It reconstructs the physical asteroid surface without loss and removes empty space vacuum.

> **NOTE:** We adjusted the brightness and contrast of this image to show the algorithm concept more clearly.

The system makes the transmission mask on board through a **Logical UNION**:
$$\text{ROI} = \text{Landmarks Dilation }(A) \cup \text{High-Entropy Mask }(B)$$

To get maximum scientific data during premature signal loss, an **81-bucket linear sort** arranges candidate blocks in deterministic $O(N)$ time. The system transmits the **highest-entropy blocks first**.

Each active block has a **4-byte synchronization header** followed immediately by raw 8-bit uncompressed grayscale pixel bytes ($16 \times 16 = 256$ bytes, clipped at frame edges):

#### 32-Bit ROI Block Coordinate Word (`MARKER_L3_BLOCK = 0xD5`):

| Bit Range | Field Name | Width | Type | Description |
| :---: | :--- | :---: | :---: | :--- |
| **[31:24]** | `SYNC_MARKER` | 8 bits | `uint8` | ROI block payload identifier (`0xD5`) |
| **[23:16]** | `COL_INDEX`   | 8 bits | `uint8` | Block column coordinate layout ($X$-axis grid index, 0..63) |
| **[15:8]**  | `ROW_INDEX`   | 8 bits | `uint8` | Block row coordinate layout ($Y$-axis grid index, 0..63) |
| **[7:0]**   | `RESERVED`    | 8 bits | —     | Reserved or boundary status byte (default: `0x00`) |

* **Pixel Stream:** The camera SRAM streams 256 contiguous bytes (`uint8`) directly for each block.
* **Vacuum Rejection:** An onboard gating filter (`entropy_x10 >= threshold_x10`) prevents landmark dilations from going into zero-entropy vacuum.
* **Efficiency Gain (Basic Example):** The system downlinks only approximately 31% of the total sensor area (1,242–1,292 blocks out of 4,096). This mode decreases bandwidth use by **approximately 68.8% to 80%** without loss of surface texture detail.

---

### 5. Hardware Serialization & SPARC Trap 0x07 Mitigation
On RISC/SPARC V8 architectures, unaligned 32-bit word store instructions (`st`) to physical peripheral address spaces cause a fatal hardware exception: **Data Access Alignment Trap (Trap 0x07)**.

To keep hardware operation deterministic and safe:
1. The CPU assembles all telemetry words in native 32-bit CPU registers.
2. The serialization pipeline flushes the word byte-by-byte through sequential bit-shifts:
   ```c
   void uart_send_u32(unsigned int packet) {
       for (int i = 3; i >= 0; --i) {
           while (!(*UART_LSR & LSR_THRE));
           *UART_RBR_THR = (unsigned char)((packet >> (i * 8)) & 0xFFU);
       }
   }
   ```
3. This procedure guarantees single-byte physical transfers over memory-mapped I/O (MMIO). It fully prevents unaligned bus access faults across the AMBA APB bridge.

---

## 🔧 Prerequisites & Toolchain Setup

To operate the Software-in-the-Loop (SIL) simulation, install the official Gaisler cross-compiler and the Renode emulation framework.

### 1. Frontgrade Gaisler BCC Toolchain
We tested and compiled the flight firmware with the official **BCC 2.2.3 (Bare-C Compiler V2)** 64-bit cross-compiler suite for Windows (`bcc-2.2.3-gcc-mingw64`).

The codebase obeys ANSI C without compiler-specific extensions. Thus, it stays compatible with the previous flight qualification baseline **BCC 1.0.52 (GCC 4.4.2)** and new BCC2 environments.

**Installation and Environment Setup (Windows):**
1. Download the verified **BCC 2.2.3** distribution from the official [Frontgrade Gaisler FTP repository](https://download.gaisler.com/anonftp/bcc2/bin/bcc-2.2.3-gcc-mingw64.zip).
2. Extract the archive (recommended workspace directory: `C:\Projects\bcc-2.2.3-gcc-mingw64\`).

---

## 🏁 Building and Running the Simulation

### Step 1: Cross-Compilation for LEON3 Target
Compile `Hello_AURA.c` into a space-grade bare-metal SPARC V8 ELF binary mapped at `0x40000000`.

Enter this compilation command in **Windows PowerShell**:

```powershell
& "C:\Projects\bcc-2.2.3-gcc-mingw64\bcc-2.2.3-gcc\bin\sparc-gaisler-elf-gcc.exe" -O2 -g Hello_AURA.c -o experiment_test.elf "-Wl,-Ttext=0x40000000" "-Wl,-z,muldefs" -lgcc
```

*(NOTE: If you added the compiler binary directory to your system `PATH`, you can omit the full path and enter `sparc-gaisler-elf-gcc` directly).*

**Key Compiler and Linker Flags:**
* `-O2`: Optimization Level 2 (applies deterministic inlining and low instruction latency that obey ECSS guidelines).
* `-g`: Keeps DWARF debugging symbols for register inspection in GDB and Renode.
* `"-Wl,-Ttext=0x40000000"`: Maps the executable `.text` segment to memory base address `0x40000000`. This address aligns with the entry point in `script.resc` and the 16 MB sandbox limit.
* `"-Wl,-z,muldefs"`: Linker directive that lets multiple definitions resolve symbols against bare-metal C runtime stubs (`crt0`).
* `-lgcc`: Links the low-level GCC runtime library for software integer arithmetic operations.

### Step 2: Initialize Spacecraft Emulation (Renode)
Start the virtual spacecraft environment:

```bash
renode .\script.resc
```

*Verification:* Renode starts the virtual LEON3 CPU at 250 MIPS, maps RAM at `0x3FFF0000`, and opens loopback telemetry port `12345`.

![LEON3 Remode Emulations screenshot](https://raw.githubusercontent.com/techn0man1ac/AURA/refs/heads/main/Img/LEON3_Remode_Emulations.png)

### Step 3: Start Ground Segment Console
In a different terminal, start the telemetry receiver:

```bash
python .\telemetry_live_visualizer.py
```

After the socket handshake, the Ground Station receives packed telemetry words. It plots real-time entropy topographies and surface landmark vectors.

![AURA Ground Segment Screenshot](https://github.com/techn0man1ac/AURA/blob/main/leon3_project_v_0_3/AURA_GrndSeg_Screenshot.png)

---

## 📂 Repository Structure & Mission Modules

* `Hello_AURA.c` — Standalone core flight application that executes the fixed-point block entropy pipeline and deterministic landmark extractor.
* `leon3.repl` — Renode platform description that enforces the physical 16 MB memory-mapped boundary.
* `script.resc` — Automated deployment and socket bridging script for Renode.
* `telemetry_live_visualizer.py` — Ground Segment mission console that decodes incoming binary packet streams into interactive mathematical heatmaps and point clouds.
* `image.bin` — Raw 8-bit monochromatic calibration frame mapped at `0x40600000`. We made this file for test purposes from a [NASA file](https://en.wikipedia.org/wiki/Dimorphos#/media/File:Dimorphos_North-Up_Image_Composition_reduced_bloom.png).

> **NOTE:** This open-source repository contains the standalone core algorithm and generic emulation pipeline. Segregated flight branches hold tailored flight stubs and platform drivers for official mission APIs (for example, the ESA Hera Payload Interface and PUS Service 230 packet wrappers under ESA OSIP Campaign `I-2026-13019`). This structure obeys platform distribution rules.

---

## 🔮 Live Interactive Vision Prototype (Google AI Studio)
To examine the live vision pipeline without a local cross-compilation toolchain, use the interactive web prototype on Google AI Studio.

You can open the environment directly at:
👉 **[AURA Vision Concept Tracker (Google AI Studio App)](https://aistudio.google.com/apps/51371c21-635f-4a75-856a-ea37b0097875)** *(A valid Google AI Studio login is necessary).*

### Functions Available in the Web Sandbox:
* **Real-Time Camera Input:** You can set your built-in webcam or smartphone camera to ON to stream live optical matrices directly into the tracking pipeline.
* **Configurable Spatial Filtering:** You can adjust block dimensions, stride lengths, and mathematical scaling factors to see the entropy and heatmap output immediately.
* **Deterministic Logic Verification:** You can examine how hardware limits and fixed-point optimizations operate in real-world conditions before flight compilation.

https://www.youtube.com/shorts/gKMWbWaEmZ0

---

# 🗺️ AURA Development Roadmap

![Visual represents the project](https://raw.githubusercontent.com/techn0man1ac/AURA/refs/heads/main/Img/AURA_Deep-Space_Navigation_Infographic.png)

AURA develops along four related research and engineering branches. All branches start from the same primary principle:

> Systems must process information by its informational value, and not treat all pixels equally.

The roadmap that follows shows the current development priorities and long-term vision of the project.

---

## Phase 1 — Progressive Information Reduction & Telemetry Prioritization

### Current Focus

The primary objective is to decrease deep-space telemetry needs. The system transmits more detailed representations only when they are necessary.

Pipeline concept:

```text
Raw Image
    ↓
Feature Point Cloud (~1 KB)
    ↓
Entropy Heatmap (~20 KB)
    ↓
Full Image (~1 MB)
```

### Goals

- Find local contrast maxima
- Make sparse feature point clouds
- Decrease downlink needs with hierarchical data products
- Let ground operators make a decision if more data transmission is necessary
- Send scientifically important observations before full image frames.

### Possible Result

A spacecraft can transmit a small informational summary first. This method causes a large decrease in unnecessary bandwidth use during deep-space operations.

---

## Phase 2 — Low-Information Region Suppression

### Objective

Identify regions that have small scientific value and remove them from subsequent processing.

These regions include:

- Deep-space background
- Uniform sky regions
- Low-detail surfaces
- Areas with mostly sensor noise.

### Goals

- Automatically classify low-information regions
- Decrease computational load on embedded processors
- Keep processing resources on scientifically important structures
- Make onboard decisions faster and more accurate.

### Possible Result

More processing power becomes available for high-value observations while unnecessary calculations decrease.

---

## Phase 3 — Entropy-Based Visual Navigation

### Long-Term Research Direction

Investigate if entropy-derived feature structures can support autonomous spacecraft navigation.

As an alternative to full image frames, AURA can operate on compact informational representations from the scene.

Pipeline concept:

```text
Image
   ↓
Entropy Analysis
   ↓
Feature Point Extraction
   ↓
Constellation Generation
   ↓
Inter-Frame Tracking
   ↓
Motion Estimation
   ↓
Navigation Support
```

### Feature Constellations

AURA can show high-information regions as connected structures ("feature constellations").

These constellations:

- Stay linked to physical scene features
- Move in the same direction across image sequences
- Give a small representation for visual motion estimation
- Can support subsequent visual odometry and autonomous navigation tests.

Possible applications include:

- Relative motion estimation
- Surface tracking
- Landmark identification
- Autonomous proximity operations near asteroids and small bodies.

### Research Question

Can entropy-derived feature constellations give a fast alternative to usual feature-tracking methods in spacecraft visual navigation?

---

## Phase 4 — Multidimensional Sensor Fusion & Joint Entropy

### Future Vision

Expand AURA beyond image processing and include more spacecraft sensors in one informational framework.

Possible data sources:

- Optical cameras
- Infrared sensors
- Laser ranging systems
- IMU measurements
- Star trackers
- Thermal sensors
- Scientific payload instruments.

### Goals

- Calculate multidimensional joint entropy across different sensor inputs
- Find environmental changes through information-state transitions
- Start autonomous decision processes
- Make a general information-awareness layer for subsequent spacecraft systems.

### Example Scenario

A previously empty field of view suddenly contains an object.

At the same time:

- Optical entropy increases
- Infrared indications change
- Range measurements become available.

The joint entropy signature shows an important environmental event and can automatically start higher-level mission logic.

### Possible Result

AURA changes from an image-processing subsystem into a general information-driven perception framework for autonomous space systems.

---

## Beyond the Roadmap

Subsequent development can lead to:

- Autonomous onboard scientific prioritization
- Information-driven spacecraft decision support
- Vision-assisted guidance, navigation, and control (GNC)
- Adaptive telemetry generation
- Self-directed observation planning.

The long-term vision of AURA is to change raw sensor streams into small, actionable informational representations for resource-limited deep-space missions.

---

## 📄 Disclaimer & Licensing
**Independent Technology Prototype:**
AURA is a research and engineering project made independently. References to the European Space Agency (ESA), the Hera mission, LEON3, GR712RC, or specified mission instruments are only for technical compatibility checks and operational context.

**Open Source License:**
This project is open-source software under the terms of the [MIT License](https://github.com/techn0man1ac/AURA/blob/main/LICENSE).

---

## 🤝 Code of Conduct
All contributors and users must obey the [AURA Code of Conduct](https://github.com/techn0man1ac/AURA?tab=coc-ov-file).

If you find a problem or behavior that is not permitted, obey the reporting instructions in that document.
