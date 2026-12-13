# System Architecture — SimSight 6DoF Head + Eye Tracker

> **🇮🇹 / 🇬🇧 Bilingual Developer Documentation**
>
> This document details the internal architecture, mathematical models, concurrency design, and Win32 systems engineering behind **SimSight** (`simsight-tracker`), an Italian open-source ultra-low-latency **6DoF Head + 2DoF Eye** tracker for Windows racing simulators.
>
> Ogni formula, costante di sistema, struttura dati e nome di classe riportato di seguito riflette al **100% l'implementazione reale** presente in `src/tracker/`.

<p align="center">
  <strong><a href="#english-architecture">🇬🇧 English Architecture Documentation</a></strong> &nbsp;|&nbsp; <strong><a href="#architettura-completa-in-italiano">🇮🇹 Architettura Completa in Italiano</a></strong>
</p>

---

<a id="english-architecture"></a>

## 🇬🇧 Full English Architecture Documentation

## 1. Architectural Vision & Latency Budget (Python 3.14 vs C++)

A classic question when designing real-time trackers for Sim Racing is: *"Can Python truly sustain a 6DoF Computer Vision + Eye Tracking + 240 Hz output pipeline without introducing jitter or stealing resources from the simulator?"*

The engineering answer lies in **CPU execution profile decomposition**: in SimSight, Python acts solely as the **orchestration and control plane**, while **over 95% of heavy compute cycles run in native C/C++ compiled with SIMD (AVX2 / FMA) instructions** outside the Global Interpreter Lock (GIL).

### 1.1 Per-Frame Latency Budget Breakdown (640×480 @ 60 FPS)

| Pipeline Stage | Module / Method | Execution Runtime | Typical Time | GIL Released |
| :--- | :--- | :--- | :---: | :---: |
| UVC Capture + MJPG Decode | `CameraCapture._capture_loop` (`cv2.VideoCapture.read`) | C++ DirectShow + `libjpeg-turbo` SIMD | ~0.4 ms* | Yes |
| Flip & Color Space Conversion | `cv2.flip`, `cv2.cvtColor(BGR2RGB)` | C++ OpenCV IPP / AVX2 | ~0.15 ms | Yes |
| 478-Landmark + 4×4 Pose Inference | `FaceEyeLandmarker.process_frame` (`detect_for_video`) | C++ MediaPipe Tasks / LiteRT XNNPACK | ~3.2 – 4.0 ms | Yes |
| Iris Geometry, SVD/SO(3) & 1€ Filters | `_eye_metrics`, `CalibrationManager`, `PoseFusionPipeline` | NumPy BLAS/LAPACK + CPython floats | ~0.45 ms | Partial |
| 240 Hz Analytical Upsampling | `MotionInterpolator.step` (pure scalar arithmetic) | Native CPython floats (zero NumPy) | ~0.008 ms / tick | N/A (8 µs) |
| UDP / Shared Memory Serialization | `OpenTrackUdpSender`, `FreeTrackSharedMemorySender` | C `struct.pack` / `mmap` + `memoryview` | ~0.012 ms / tick | Yes (syscall) |

*\*Active CPU time after USB DMA buffer delivery; on an empty frame without a face the fast detector finishes in ~2.2 ms total, while in steady state with the dense 478-landmark + iris regressor active, total latency of `TrackingEngine._tracking_loop` (`loop_latency_ms`) sits around **~4.0 – 5.0 ms** (under one third of the 16.67 ms budget at 60 FPS), with pure Python interpreter overhead accounting for only **~1 ms**.*

### 1.2 Why an On-Demand FastAPI/Uvicorn Web UI Beats a Desktop GUI (Qt / PySide6)

In modern racing simulators (Assetto Corsa Competizione, iRacing, Le Mans Ultimate, Automobilista 2), every GPU cycle, PCIe lane, and DirectX/OpenGL context matters to sustain rock-solid frametimes (e.g. 120–240 FPS on Triple Screens or VR).

A traditional desktop GUI (always-open Qt6 / PySide6, WPF, or Electron):
1. Keeps a **hardware-accelerated GPU context** (ANGLE/Direct3D/OpenGL) alive in VRAM, competing with the Windows WDDM graphics scheduler.
2. Forces a UI event loop to repaint widgets, bars, and video previews even when minimized or placed on a secondary monitor (~2–5% constant CPU and UI-thread micro-spikes).
3. Cannot be accessed from external rig devices without building a custom network protocol.

SimSight instead uses a **Headless Engine + On-Demand Web UI** architecture (`server.py` + `engine.py`) governed by two atomic reference counters:
* **`active_video_clients`** (`TrackingEngine.adjust_video_clients`): the MJPEG stream (`/api/video.mjpg`) increments the counter on HTTP connection open and decrements it inside `finally` on close. Inside `_tracking_loop` (`engine.py`):
  ```python
  should_encode_jpeg = video_clients > 0 and (now - self._latest_jpeg_ts) >= (1.0 / 25.0)
  ```
  When the browser tab is closed (or the user clicks *"Spegni Preview Video"*), `active_video_clients` drops to `0`: `self._latest_jpeg` is released (`None`), `draw_debug_overlay()` **is never called** (zero `frame_bgr.copy()` allocations), and `cv2.imencode(".jpg", ...)` **is completely shut off**.
* **`active_ws_clients`** (`TrackingEngine.adjust_ws_clients`): the async `/ws/telemetry` task runs only while at least one WebSocket client is connected. With 0 open clients, Uvicorn stays idle in `epoll`/`IOCP` sleep at **0.0% CPU and 0% GPU**.
* **Sim-Rig LAN Ergonomics (`--lan`):** launching `simsight --lan` (`main.py`) binds Uvicorn to `0.0.0.0:8420`. Seated in the cockpit, the driver can open the UI from a **smartphone or tablet mounted on the rig**, tune curves, toggle inversions, or recenter without ever pressing `Alt+Tab` out of a fullscreen simulator.

| Architectural Criterion | Traditional Desktop GUI (Qt / PySide6) | SimSight On-Demand Web UI (FastAPI + Vanilla JS) |
| :--- | :--- | :--- |
| **In-race GPU load (UI closed)** | GPU context allocated in VRAM (~80–250 MB) | **Absolute 0%** (no graphics process active) |
| **In-race Video Encoding / Blit** | Often active in background | **0%** (`active_video_clients == 0` disables overlay & JPEG) |
| **Rig Smartphone Control** | Impossible without a separate app | **Native over Wi-Fi LAN** (`--lan`, responsive touch UI) |
| **Binary Dependencies & Packaging** | ~150+ MB of Qt6 DLLs | A few KB of zero-build static HTML/CSS/JS |

---

## 2. Module Map & End-to-End Data Flow

The system follows a **frequency-decoupled unidirectional pipeline**: the capture/vision domain runs at the physical CMOS sensor cadence (30–120 FPS), while the simulator actuation domain runs at a high-frequency isochronous cadence (**240 Hz**).

```mermaid
flowchart LR
    subgraph HW["Hardware & OS Input"]
        WEBCAM["UVC Webcam (DirectShow MJPG)"]
        WHEEL["Keyboard & USB Wheel (user32 / winmm)"]
    end

    subgraph CAP["Capture Domain (30-120 FPS)"]
        CAM["CameraCapture (Single-Slot Buffer)"]
    end

    subgraph VIS["Vision & Fusion Domain (Thread tracking-engine)"]
        MP["FaceEyeLandmarker (MediaPipe VIDEO 478 lm + Matrix 4x4)"]
        CAL["CalibrationManager (SVD SO3 + Decoupling + Ridge 5pt)"]
        FLT["BlinkGate + OneEuroFilter (6 Head + 2 Eye)"]
        FUS["PoseFusionPipeline (Pre-Curve Signs + Soft Deadzone C1 + Curves + FaceLoss)"]
    end

    subgraph OUT240["Isochronous Upsampling Domain (240 Hz)"]
        INT["MotionInterpolator (SmoothCD Spring / Monotone Hermite)"]
        DISP["OutputDispatcher"]
    end

    subgraph SIM["Simulators & Clients"]
        UDP["OpenTrack UDP (127.0.0.1:4242, 48B 6x float64)"]
        SHM["FreeTrack 2.0 (mmap FT_SharedMem, 92B)"]
        WEB["FastAPI / Uvicorn (REST + WS 30Hz + MJPEG 25Hz)"]
    end

    WEBCAM --> CAM
    CAM -->|"wait_for_frame (Condition)"| MP
    MP -->|"VisionResult (R, t, iris_rx, iris_ry, ear)"| CAL
    CAL --> FLT
    FLT --> FUS
    FUS -->|"push_target(pose, ts_s, now_arr)"| INT
    INT -->|"step(tick_now) @ 240 Hz"| DISP
    DISP --> UDP
    DISP --> SHM
    WHEEL -->|"HotkeyListener (100 Hz)"| FUS
    FUS -.->|"On-Demand (client > 0)"| WEB
```

### Module Responsibilities in `src/tracker/`

| File | Key Classes / Functions | Architectural Responsibility |
| :--- | :--- | :--- |
| `__init__.py` | `__version__` | Python package metadata (`0.1.0`). |
| `main.py` | `main`, `parse_args`, `_detect_lan_ip` | CLI entrypoint (`simsight`), LAN IP resolution, `TrackingEngine` & `uvicorn` bootstrap. |
| `config.py` | `TrackerConfig`, `ProfileManager`, `FILTER_PRESETS`, `*Config` | Validated Pydantic v2 schemas, transparent legacy profile migration (`_migrate_legacy_eye_inversion`), and atomic JSON persistence (`.tmp` + `os.replace`). |
| `camera.py` | `CameraCapture`, `list_cameras` | Asynchronous DirectShow capture (`cv2.CAP_DSHOW`), MJPG/manual exposure setup, and queue-less *single-slot* delivery. |
| `vision.py` | `FaceEyeLandmarker`, `VisionResult`, `draw_debug_overlay`, `ensure_model_downloaded` | Atomic download of `face_landmarker.task`, MediaPipe `RunningMode.VIDEO` wrapper, $4\times 4$ skull matrix extraction, roll-invariant iris metric, EAR, and MJPEG overlay. |
| `calibration.py` | `CalibrationManager`, `CalibrationState`, `orthogonalize_rotation`, `rotation_matrix_to_euler_deg` | 1.5s startup auto-calibration with stability window, SVD projection onto $SO(3)$, 3D camera angle decoupling, `Y-X-Z` Tait-Bryan decomposition, and standardized 5-point Ridge regression. |
| `filters.py` | `OneEuroFilter`, `soft_deadzone`, `AxisResponseCurve`, `BlinkGate`, `FaceLossSmoother` | Real-time DSP: adaptive 1€ filter, $C^1$ quadratic deadzone, power response curve, adaptive-baseline blink freeze, and cubic *smoothstep* face-loss return. |
| `fusion.py` | `PoseFusionPipeline`, `TrackingFrameResult`, `AXES` | Per-frame orchestration of Calibration $\to$ Filters $\to$ Radial Eye Deadzone $\to$ Independent Inversions $\to$ Weighted Sum $\to$ 6-Axis Curves $\to$ Telemetry. |
| `interpolator.py` | `MotionInterpolator`, `_clamp_monotone_tangent` | Temporal upsampling from camera FPS to 240 Hz via analytical critically damped spring (`spring`) with micro-prediction or monotone cubic spline (`hermite`). |
| `outputs.py` | `OutputDispatcher`, `OpenTrackUdpSender`, `FreeTrackSharedMemorySender`, `FreeTrackData` | Non-blocking zero-allocation binary output to OpenTrack (48-byte UDP) and Windows `FT_SharedMem` shared memory. |
| `hotkeys.py` | `HotkeyListener`, `JOYINFOEX`, `play_feedback_tone`, `format_binding_label` | 100 Hz native Win32 global polling for keyboard (`user32`) and USB wheels/button-boxes (`winmm`), 250 ms rising-edge debounce, *Learn Mode* state machine, and async audio feedback. |
| `engine.py` | `TrackingEngine`, `_HighResPeriodicTimer`, `_elevate_process_priority` | Multithread coordinator, Windows process priority elevation, 240 Hz high-resolution kernel timer, active client tracking, and sync/async control APIs. |
| `server.py` | `create_app`, `CalibrationSampleRequest`, `HotkeyLearnRequest` | FastAPI ASGI app: REST API, on-demand MJPEG streaming, 30 Hz telemetry WebSocket, and `asyncio.to_thread` offloading for blocking calls. |
| `web/*` | `index.html`, `app.js`, `styles.css` | Zero-build Vanilla JS dashboard: 60 FPS 2D Canvas curve & cockpit reticle rendering, 90 ms debounced live config sync, and fullscreen 5-Point Wizard with head-stillness guard. |

---

## 3. Concurrency Model (4 Daemon Threads + Asyncio Event Loop) & Lock Hierarchy

Under standard operating conditions (`use_hardware=True`), the SimSight process hosts **4 dedicated daemon threads** plus the **main `uvicorn-asyncio` event-loop thread** (as well as short-lived `tone-<kind>` threads spawned by `play_feedback_tone` so `winsound.Beep` never blocks any loop).

```mermaid
sequenceDiagram
    participant CAM as Thread camera-capture
    participant ENG as Thread tracking-engine
    participant INT as MotionInterpolator (_lock)
    participant OUT as Thread output-240hz
    participant HK as Thread hotkey-listener
    participant WEB as Main Thread uvicorn-asyncio

    loop Every Sensor Frame (e.g. 16.6 ms @ 60 FPS)
        CAM->>CAM: cap.read() [blocking outside lock]
        CAM->>ENG: _latest = (id, ts, frame) + _cond.notify_all()
        ENG->>ENG: FaceEyeLandmarker.process_frame() [outside _lock]
        ENG->>ENG: Acquire TrackingEngine._lock
        ENG->>ENG: PoseFusionPipeline.process()
        ENG->>INT: push_target(final_output, ts_s, now_arr)
        ENG->>ENG: Release TrackingEngine._lock
        opt active_video_clients > 0 (max 25 Hz)
            ENG->>ENG: draw_debug_overlay + cv2.imencode('.jpg') [outside _lock]
        end
    end

    loop Kernel Clock _HighResPeriodicTimer (every 4.16 ms @ 240 Hz)
        OUT->>INT: step(tick_now) [micro-lock ~2 us, zero TrackingEngine._lock]
        OUT->>OUT: OutputDispatcher.send_pose() [UDP / FT_SharedMem]
    end

    loop Win32 Polling (every 10 ms @ 100 Hz)
        HK->>HK: GetAsyncKeyState / joyGetPosEx
        opt Rising-Edge & Debounce >= 250 ms
            HK->>ENG: recenter() / toggle_pause()
        end
    end

    opt Browser Tab Open
        WEB->>ENG: GET/PUT /api/config, /ws/telemetry (30 Hz)
    end
```

### 3.1 Single-Slot Frame Buffer (`CameraCapture`): Why We Avoid `queue.Queue`

Batch computer vision pipelines typically use a FIFO `queue.Queue(maxsize=N)` between producer and consumer. In Sim Racing head/eye tracking, **any FIFO queue is a fatal anti-pattern**:
* If a transient OS spike causes inference to take 19 ms instead of 16.6 ms, a queue accumulates 1–3 stale frames. From that moment onward, the driver suffers **33–50 ms of permanent queuing delay** (visual *bufferbloat*).
* Even draining a `Queue` with `get_nowait()` loops incurs needless node allocations, multiple mutex acquisitions, and `queue.Empty` exceptions.

`CameraCapture` (`camera.py`) instead implements a **Single-Slot Atomic Overwrite Buffer** synchronized by `self._cond = threading.Condition(self._lock)`:
1. The DirectShow driver is configured with `cv2.CAP_PROP_BUFFERSIZE = 1.0` and `MJPG` format (`_apply_capture_props`), minimizing kernel/UVC internal buffering.
2. The `camera-capture` thread blocks on `cap.read()` **without holding any lock**. As soon as a frame is decoded and optionally mirrored (`cv2.flip`), it acquires `self._cond` for tens of nanoseconds and **overwrites the single slot**:
   ```python
   ts = time.perf_counter()
   with self._cond:
       self._frame_id += 1
       self._latest = (self._frame_id, ts, frame)
       self._frame_timestamps.append(ts)
       self._cond.notify_all()
   ```
3. The `tracking-engine` thread waits via `wait_for_frame(last_frame_id, timeout_s=0.1)`: it wakes immediately on `notify_all()` as soon as `self._latest[0] != last_frame_id`. If an intermediate frame arrived while MediaPipe was processing the previous one, it is **dropped at zero cost** by overwriting the tuple reference, mathematically guaranteeing every vision cycle starts from the freshest physical instant possible.

### 3.2 240 Hz Lock Isolation & Jitter Prevention

The strictest requirement of the entire engine is that `output-240hz` (`TrackingEngine._output_loop`, period $T = 4.166\text{ ms}$) **must never suffer priority inversion or stall on disk I/O and HTTP requests**.

If `_output_loop` acquired the main `TrackingEngine._lock`:
* A REST `PUT /api/config` validating Pydantic models or updating subsystems would stall consecutive 240 Hz ticks.
* Worse, `ProfileManager.save()` performs filesystem I/O (`write_text` to `.tmp` + `os.replace`, which on NTFS can take 2–15 ms). For this reason, even inside `TrackingEngine.update_config()`, `self.profiles.save(cfg_to_save)` is invoked **outside** `with self._lock:` on an immutable deep copy.

Consequently, `_output_loop` is **completely isolated from `TrackingEngine._lock`**:
* It reads `self._paused_flag` (scalar bool) and `self._cam_dims` (immutable `(int, int)` tuple swapped atomically by reference under the GIL).
* It acquires `MotionInterpolator._lock` (non-reentrant `threading.Lock`): the critical section contains **exclusively arithmetic on lists of 6 native Python `float`s** (zero NumPy allocations, zero I/O, measured duration **< 5 µs**).
* It acquires `OutputDispatcher._lock` (`threading.RLock`) to pack 48/92 bytes in memory and emit them over a non-blocking UDP socket / `mmap`.
* It acquires the dedicated micro-lock `TrackingEngine._out_meta_lock` solely to append the timestamp into `self._output_times` (`deque(maxlen=120)`).

### 3.3 Global Lock Hierarchy (Deadlock-Freedom)

To mathematically guarantee zero deadlocks (no cycles in the lock-acquisition graph), all mutexes obey a strict top-down partial order:

| Level | Lock | Type | Protected Scope | Allowed Nested Locks |
| :---: | :--- | :---: | :--- | :--- |
| **L1** | `HotkeyListener._learn_lock` | `Lock` | Mutual exclusion of `learn_next_binding` sessions | `HotkeyListener._lock` |
| **L1** | `TrackingEngine._lock` | `RLock` | Pipeline state, active config, client counters, telemetry snapshot | `MotionInterpolator._lock`, `OutputDispatcher._lock`, `CameraCapture._lock`, `HotkeyListener._lock`, `_out_meta_lock` |
| **L2** | `ProfileManager._lock` | `RLock` | Atomic JSON read/write in `profiles/` | *None* (filesystem leaf) |
| **L2** | `CameraCapture._lock` / `_cond` | `Lock` + `Condition` | `_latest` slot, `_props_dirty` / `_reopen_needed`, `_frame_timestamps` | *None* (capture leaf) |
| **L2** | `HotkeyListener._lock` | `RLock` | `_bindings` map, `_prev_down` state, `_learning` flag | *None* (hotkeys leaf) |
| **L3** | `MotionInterpolator._lock` | `Lock` | 6DoF kinematic state (`_x`, `_v`, `_p0`, `_p1`, `_m0`, `_m1`) | *None* (ultra-fast 240 Hz leaf) |
| **L3** | `OutputDispatcher._lock` | `RLock` | UDP socket and FreeTrack `mmap` handle | *None* (240 Hz output leaf) |
| **L3** | `TrackingEngine._out_meta_lock` | `Lock` | Rolling `_output_times` window for output Hz measurement | *None* (Hz telemetry leaf) |

> **Verifiable Invariant:** No **L2** or **L3** lock ever acquires `TrackingEngine._lock` (**L1**). Furthermore, heavy `FaceEyeLandmarker.process_frame()` inference and `cv2.imencode(".jpg")` run **outside** `TrackingEngine._lock`, ensuring `/ws/telemetry` reads never block on MediaPipe.

---

## 4. Computer Vision: Metric 6DoF Skull & Roll-Invariant Iris Geometry (`vision.py`)

`vision.py` encapsulates simultaneous extraction of rigid 6DoF skull pose and normalized gaze direction from a single monocular RGB frame.

### 4.1 MediaPipe Tasks `FaceLandmarker` in `RunningMode.VIDEO` & Monotonic Timestamps

`FaceEyeLandmarker` uses the modern C++ **MediaPipe Tasks** API (`mediapipe.tasks.python.vision.FaceLandmarker`) with the float16 `face_landmarker.task` bundle (atomically downloaded on first launch by `ensure_model_downloaded` via `.task.tmp` + `os.replace`).

Key configuration choices:
* `running_mode=RunningMode.VIDEO`: unlike `IMAGE` (which re-runs the heavy BlazeFace *Face Detector* over the full frame on every call), `VIDEO` mode uses the bounding box projected from frame $k-1$ landmarks to crop frame $k$'s ROI, cutting latency to ~4 ms and dramatically reducing high-frequency eyelid/iris jitter.
* `output_facial_transformation_matrixes=True` and `output_face_blendshapes=False`: disabling the 52 expressive blendshapes skips an entire MLP branch unnecessary for Sim Racing.

**Strictly monotonic timestamp invariant:** MediaPipe's internal C++ `FlowLimiterCalculator` / `PacketCloner` raises a fatal `ValueError` in `VIDEO` mode if two frames arrive with equal or decreasing millisecond timestamps (which can happen at high FPS when two reads fall within $`< 1\text{ ms}`$ after integer truncation, or on synthetic test resets). `process_frame` enforces:

$$
t_{\text{ms}}^{(k)} = \max\!\left(\lfloor 1000 \cdot t_s^{(k)} \rfloor,\; t_{\text{ms}}^{(k-1)} + 1\right)
$$

implemented in `vision.py` (lines 132–133):
```python
ts_ms = max(int(timestamp_s * 1000.0), self._last_ts_ms + 1)
self._last_ts_ms = ts_ms
```

### 4.2 Why `facial_transformation_matrixes` Beats `cv2.solvePnP`

Many DIY head trackers extract 6 2D landmarks (nose tip, chin, eye corners, mouth corners) and run `cv2.solvePnP` on a generic 3D model. This suffers from two severe flaws in racing:
1. **Coupling to facial expressions:** when the driver speaks on voice chat (Discord/TeamSpeak), breathes open-mouthed, or clenches their jaw under heavy braking, the chin and mouth corners shift downward, and `solvePnP` misinterprets jaw movement as a **false head Pitch** of several degrees.
2. **Arbitrary Z-translation scale:** a 6-point heuristic model yields uncalibrated translational scale.

MediaPipe instead solves a **weighted 3D Procrustes alignment over the full 468-vertex canonical mesh** (`CanonicalFaceModel`), assigning dominant weights to rigid cranial landmarks (nasal bridge, zygomatic arches, temples, eye canthi) and near-zero weights to mobile jaw, lips, and eyelids. The output is a metric $4 \times 4$ homogeneous matrix (with translation directly in **centimeters** in camera space):

$$
T_{\text{cam} \leftarrow \text{face}} = \begin{bmatrix} R & \vec{t} \\ \vec{0}^T & 1 \end{bmatrix} \in SE(3), \qquad R \in SO(3),\quad \vec{t} = \begin{bmatrix} t_x \\ t_y \\ t_z \end{bmatrix}\text{ (cm)}
$$

### 4.3 Mathematical Derivation of `_eye_metrics`: Roll-Invariant & Scale-Invariant Local Basis

To extract pure eyeball rotation regardless of head tilt and distance from the camera, `FaceEyeLandmarker._eye_metrics` constructs an **intrinsic 2D Cartesian frame anchored to each eye socket**.

```mermaid
flowchart TD
    L["p_left: Left Image Canthus (33 or 362)"] --> SPAN["Inter-Canthal Vector: span = p_right - p_left"]
    R["p_right: Right Image Canthus (133 or 263)"] --> SPAN
    SPAN --> NORM["Palpebral Width: L = ||span||_2"]
    SPAN --> UX["Eye Horizontal Unit Vector: u_x = span / L"]
    UX --> UY["Orthogonal Vertical Vector: u_y = (-u_x.y, u_x.x)"]
    L --> C["Orbital Center: c = 0.5 * (p_left + p_right)"]
    R --> C
    C --> DELTA["Pupil Offset: delta = p_iris - c"]
    IRIS["p_iris: Iris Center (468 or 473)"] --> DELTA
    DELTA --> PROJ["Normalized Coords: dx = (delta . u_x)/L, dy = (delta . u_y)/L"]
    NORM --> PROJ
```

#### Consistent Left-to-Right Landmark Ordering
In image space (regardless of `flip_horizontal=True` or `False`), both eyes must share identical sign conventions for $dx$ (positive right in image) and $dy$ (positive down in image). Thus the 478-landmark indices in `vision.py` are ordered strictly **left-to-right in image space**:
* **`_EYE_A = (33, 133, 159, 145, 468)`**: left image canthus `33` (subject's outer right), right image canthus `133` (inner), upper lid `159`, lower lid `145`, iris center `468`.
* **`_EYE_B = (362, 263, 386, 374, 473)`**: left image canthus `362` (subject's inner left), right image canthus `263` (outer), upper lid `386`, lower lid `374`, iris center `473`.

#### Analytical Formulation
Let $`\vec{p}_L, \vec{p}_R, \vec{p}_U, \vec{p}_D, \vec{p}_I \in \mathbb{R}^2`$ be the pixel coordinates $`(x \cdot W,\, y \cdot H)`$ of left canthus, right canthus, upper lid, lower lid, and iris center.

1. **Inter-canthal span & characteristic length:**

$$
\vec{s} = \vec{p}_R - \vec{p}_L, \qquad L = \|\vec{s}\|_2
$$

   (with numerical guard $`L < 10^{-6} \implies (0, 0, 0)`$).
2. **Right-handed 2D orthonormal basis attached to the eye:**

$$
\vec{u}_x = \frac{\vec{s}}{L}, \qquad \vec{u}_y = \begin{bmatrix} -u_{x,y} \\ u_{x,x} \end{bmatrix}, \qquad \vec{u}_x \cdot \vec{u}_y = 0,\; \|\vec{u}_x\| = \|\vec{u}_y\| = 1
$$

3. **Inter-canthal center & relative iris displacement:**

$$
\vec{c} = \frac{1}{2}(\vec{p}_L + \vec{p}_R), \qquad \vec{\delta} = \vec{p}_I - \vec{c}
$$

4. **Dimensionless normalized projection:**

$$
dx = \frac{\vec{\delta} \cdot \vec{u}_x}{L}, \qquad dy = \frac{\vec{\delta} \cdot \vec{u}_y}{L}
$$

#### Proof of Dual Invariance (Head Roll + Z Distance)
If the driver tilts their head by a Roll angle $\phi$ around the optical axis and leans closer/farther from the webcam by a perspective scale factor $`\kappa > 0`$, every 2D vector in the image plane undergoes the similarity transform $`\vec{v}' = \kappa R_{2D}(\phi)\vec{v}`$ with $`R_{2D}(\phi) \in SO(2)`$:
* The new span length is $`L' = \|\kappa R_{2D}(\phi)\vec{s}\|_2 = \kappa L`$.
* The unit vectors co-rotate: $`\vec{u}'_x = R_{2D}(\phi)\vec{u}_x`$ and $`\vec{u}'_y = R_{2D}(\phi)\vec{u}_y`$.
* Since the dot product is invariant under orthogonal rotations:

$$
dx' = \frac{(\kappa R_{2D}(\phi)\vec{\delta}) \cdot (R_{2D}(\phi)\vec{u}_x)}{\kappa L} = \frac{\kappa (\vec{\delta} \cdot \vec{u}_x)}{\kappa L} = dx
$$

  (and similarly $dy' = dy$). Therefore `(iris_rx, iris_ry)`—computed as the binocular average $`\frac{1}{2}(dx_A + dx_B)`$ and $`\frac{1}{2}(dy_A + dy_B)`$ to reduce noise variance by $\sqrt{2}$—are **mathematically invariant to both head Roll tilt and torso lean toward the steering wheel**.

5. **Eye Aspect Ratio (EAR):**

$$
\text{EAR} = \frac{\|\vec{p}_U - \vec{p}_D\|_2}{L}, \qquad \overline{\text{EAR}} = \frac{1}{2}(\text{EAR}_A + \text{EAR}_B)
$$

   EAR is likewise normalized by $L$, staying constant (~0.25–0.32 when eyes are open) across seating distances.

---

## 5. 3D Linear Algebra, $SO(3)$ Axis Decoupling & Gaze Calibration (`calibration.py`)

`calibration.py` transforms raw camera-space poses into physically decoupled cockpit coordinates and maps iris ratios to gaze angles $(\text{Yaw}, \text{Pitch})$.

### 5.1 1.5s Startup Auto-Calibration, Robust Median & SVD Projection onto $SO(3)$

On startup (`CalibrationState.AUTO_CALIBRATING`), `CalibrationManager.feed_startup_sample` maintains a sliding window of `_StartupSample` entries (up to `1.25 * startup_duration_s`, default $1.5\text{ s}$, minimum 15 frames):

1. **Sliding-window stillness check:** across all frames in the window, per-axis standard deviations of Euler angles and 3D translation are computed:

$$
\sigma_{\text{ang}} = \max_{j \in \{\psi,\theta,\phi\}} \mathrm{std}(\text{euler}_j), \qquad \sigma_{\text{pos}} = \max_{k \in \{x,y,z\}} \mathrm{std}(t_k)
$$

   If $`\sigma_{\text{ang}} > \theta_{\mathrm{stab}}`$ ($2.5^\circ$) or $`\sigma_{\text{pos}} > d_{\mathrm{stab}}`$ ($1.5\text{ cm}$), the driver is still settling in the seat: older samples are trimmed down to the latest 10 (`self.progress = 0.25`) until the head stabilizes.
2. **Robust median estimation:** neutral translation $`\vec{t}_0`$, iris center $`\vec{\text{iris}}_0`$, and eyelid opening $`\text{ear}_0`$ (filtered to open-eye frames $`\text{ear} > 0.08`$) use the **median** (`np.median`), making zeroing immune to a single blink or outlier spike during the 1.5s window.
3. **SVD projection of mean rotation onto $SO(3)$:** the element-wise arithmetic mean $`\bar{R} = \frac{1}{N}\sum_{i=1}^N R_i`$ of rotation matrices **no longer belongs to $SO(3)$** ($\bar{R}^T \bar{R} \neq I$). `orthogonalize_rotation` finds the closest proper rotation matrix in Frobenius norm ($`\arg\min_{R \in SO(3)} \|R - \bar{R}\|_F`$, Wahba/Kabsch problem) via Singular Value Decomposition $\bar{R} = U \Sigma V^T$:

$$
R_0 = U \begin{bmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \\ 0 & 0 & \mathrm{sgn}(\det(U V^T)) \end{bmatrix} V^T \in SO(3)
$$

where the $(3,3)$ sign term prevents improper reflections ($\det = -1$, $O(3) \setminus SO(3)$).

### 5.2 Cross-Axis Decoupling: Why a Tilted Webcam Causes Parasitic Roll & How $`R_0^T`$ Cancels It

In 95% of Sim Racing rigs, the webcam is not at eye level (where the center of the monitor sits), but **perched on top of the monitor tilted downward by $\alpha \approx 15^\circ\text{--}25^\circ$** (or mounted below the monitor tilted upward).

#### The Geometric Problem
Suppose the camera is pitched down by $\alpha$ and the driver performs a **pure Yaw rotation of angle $\psi$ around their own vertical neck axis** ($`\vec{y}_{\text{head}}`$):
* In camera coordinates, the driver's neck axis is not $`\vec{y}_{\text{cam}}`$, but lies in the $YZ$ plane tilted by $\alpha$: $`\vec{n}_{\text{cam}} = [0,\, \cos\alpha,\, \sin\alpha]^T`$.
* Rotating around $`\vec{n}_{\text{cam}}`$ produces a $\psi \cos\alpha$ component around $`\vec{y}_{\text{cam}}`$ (Yaw) **plus a parasitic $\psi \sin\alpha$ component around $`\vec{z}_{\text{cam}}`$ (Roll)!**
* Naively subtracting raw Euler angles ($`\psi_{\text{cam}} - \psi_0,\, \theta_{\text{cam}} - \theta_0,\, \phi_{\text{cam}} - \phi_0`$) means turning your head $30^\circ$ toward an apex with a $20^\circ$-tilted webcam falsely tilts the cockpit horizon by $30^\circ \sin(20^\circ) \approx \mathbf{10.3^\circ}$ of Roll.

#### The $SO(3)$ Solution (`compute_relative_head_pose`)
During neutral calibration, $`R_0`$ already encodes the exact orientation of the anatomical skull frame relative to the tilted webcam frame. Left-multiplying by $`R_0^T = R_0^{-1}`$ (plus optional fine horizon trim $`R_{\text{offset}} = R_y(\psi_{\text{off}}) R_x(\theta_{\text{off}})`$):

$$
R_{\text{basis}} = R_{\text{offset}}\, R_0^T
$$

$$
R_{\text{rel}} = R_{\text{basis}}\, R_{\text{curr}} = R_{\text{offset}}\, R_0^T\, R_{\text{curr}}
$$

$$
\vec{t}_{\text{rel}} = R_{\text{basis}}\, (\vec{t}_{\text{curr}} - \vec{t}_0) = R_{\text{offset}}\, R_0^T\, (\vec{t}_{\text{curr}} - \vec{t}_0)
$$

Since a driver rotation around their anatomical axis $`\vec{u}_{\text{head}}`$ writes in camera space as $`R_{\text{curr}} = R_0 R_{\text{head}}(\vec{u}_{\text{head}}, \psi)`$, left-multiplying by $`R_0^T`$ yields:

$$
R_0^T R_{\text{curr}} = R_0^T R_0 R_{\text{head}}(\vec{u}_{\text{head}}, \psi) = R_{\text{head}}(\vec{u}_{\text{head}}, \psi)
$$

The physical webcam tilt $`R_0`$ **cancels algebraically** on both rotations and translation $`\vec{t}_{\text{curr}} - \vec{t}_0`$ (so leaning forward toward the windshield produces pure $Z$ zoom without false vertical $Y$ drop).

#### Intrinsic `Y-X-Z` Tait-Bryan Decomposition
From $`R_{\text{rel}}`$, final angles $(\psi, \theta, \phi) = (\text{Yaw}, \text{Pitch}, \text{Roll})$ are extracted in `rotation_matrix_to_euler_deg` using intrinsic `Y-X-Z` factorization:

$$
R_{\text{rel}} = R_y(\psi)\, R_x(\theta)\, R_z(\phi)
$$

$$
\theta = \arcsin(\mathrm{clamp}(-R_{1,2},\, -1,\, 1))
$$

$$
\text{if } |\cos\theta| > 10^{-5}: \quad \psi = \mathrm{atan2}(R_{0,2},\, R_{2,2}), \quad \phi = \mathrm{atan2}(R_{1,0},\, R_{1,1})
$$

$$
\text{else (Gimbal Lock } \theta \approx \pm 90^\circ\text{):} \quad \psi = \mathrm{atan2}(-R_{2,0},\, R_{0,0}), \quad \phi = 0
$$

Choosing `Y-X-Z` places the Gimbal Lock singularity at $\text{Pitch} = \pm 90^\circ$ (staring straight at the ceiling or floor), unreachable while driving, keeping Yaw and Roll smooth across the entire horizontal sweep.

### 5.3 Standardized 5-Point Ridge Regression (`fit_5point_gaze`)

Without 5-point calibration (`gaze_matrix is None`), `map_iris_to_degrees` applies decoupled default gains (`default_eye_gain_yaw = 140.0`, `default_eye_gain_pitch = 110.0` °/unit) to $`(dx, dy) = (\text{iris}_{rx} - \text{iris}_{0,x},\, \text{iris}_{ry} - \text{iris}_{0,y})`$.

The 5-Point Wizard samples $`(dx_i, dy_i)`$ at center $(0, 0)$ and 4 corners $`(\pm \frac{\text{FOV}_H}{2},\, \pm \frac{\text{FOV}_V}{2})`$ and fits an **affine matrix $M \in \mathbb{R}^{2 \times 3}$**:

$$
\begin{bmatrix} \psi_{\text{eye}} \\ \theta_{\text{eye}} \end{bmatrix} = M \begin{bmatrix} 1 \\ dx \\ dy \end{bmatrix}
$$

#### Why Anisotropic Column Standardization Is Necessary
Anatomically and perspectively, vertical normalized iris excursion $dy$ (often $\pm 0.025$ units, partially occluded by the upper eyelid when looking down) is **2–3× smaller** than horizontal excursion $dx$ ($\pm 0.07$ units). Unscaled Ridge regression $(X^T X + \lambda I)^{-1} X^T Y$ would either over-penalize Pitch (since $`\sum dy_i^2 \ll \sum dx_i^2`$) or explode vertical gain when eyelids squint.

`fit_5point_gaze` (`calibration.py`, lines 297–307) resolves conditioning in three steps:
1. **Standardization with physiological anti-degeneracy floors:**

$$
s_x = \max(\mathrm{std}(dx),\, 0.015), \qquad s_y = \max(\mathrm{std}(dy),\, 0.012)
$$

$$
X_s = \begin{bmatrix} 1 & dx_1 / s_x & dy_1 / s_y \\ \vdots & \vdots & \vdots \\ 1 & dx_N / s_x & dy_N / s_y \end{bmatrix}
$$

2. **Isotropic Tikhonov solve in standardized space ($\lambda = 10^{-3}$, near-free bias $10^{-8}$):**

$$
\Lambda = \mathrm{diag}(10^{-8},\; \lambda,\; \lambda), \qquad W = (X_s^T X_s + \Lambda)^{-1} X_s^T Y \in \mathbb{R}^{3 \times 2}
$$

3. **De-standardization & Safety Clamp:**

$$
W_{1,:} \leftarrow \frac{W_{1,:}}{s_x}, \qquad W_{2,:} \leftarrow \frac{W_{2,:}}{s_y}, \qquad M = W^T \in \mathbb{R}^{2 \times 3}
$$

   Linear gains $`M_{:, 1:3}`$ are clipped to **`[-450.0, 450.0]` °/unit** (`np.clip`), while `has_extreme_gaze_gain(config, limit=450.0)` triggers the `gaze_high_gain_warn` diagnostic in the Web UI if any gain saturates.

---

## 6. Signal Processing, $C^1$ Deadzones & Pre-Curve Fusion (`filters.py`, `fusion.py`)

### 6.1 Discrete Equations of the 1€ Filter (`OneEuroFilter`)

A fixed-cutoff RC low-pass filter forces an impossible compromise in Sim Racing: a low cutoff ($0.8\text{ Hz}$) kills pixel jitter on straights but adds $`>120\text{ ms}`$ phase lag when turning toward an apex; a high cutoff ($5\text{ Hz}$) feels snappy but shakes the camera.

The **Casiez et al. 1€ Filter** (`OneEuroFilter` in `filters.py`) adapts the cutoff frequency $`f_c`$ dynamically at every sample $k$ proportionally to the signal's filtered velocity:

1. **Exponential smoothing factor for step $`\Delta t_k = \max(t_k - t_{k-1},\, 10^{-4})`$:**

$$
\tau(f) = \frac{1}{2\pi \max(f, 10^{-4})}, \qquad \alpha(\Delta t, f) = \frac{1}{1 + \frac{\tau(f)}{\Delta t}}
$$

2. **Filtered first-derivative estimate (fixed cutoff $`f_{c,d} = f_{c,d}`$):**

$$
\dot{x}_k = \frac{x_k - \hat{x}_{k-1}}{\Delta t_k}, \qquad \hat{\dot{x}}_k = \alpha(\Delta t_k, f_{c,d})\,\dot{x}_k + \big(1 - \alpha(\Delta t_k, f_{c,d})\big)\,\hat{\dot{x}}_{k-1}
$$

3. **Adaptive cutoff & state update:**

$$
f_{c,k} = f_{c,\min} + \beta \, |\hat{\dot{x}}_k|
$$

$$
\hat{x}_k = \alpha(\Delta t_k, f_{c,k})\,x_k + \big(1 - \alpha(\Delta t_k, f_{c,k})\big)\,\hat{x}_{k-1}
$$

`PoseFusionPipeline` instantiates **8 independent 1€ filters**: 6 for head axes (`_head_filters`) and 2 for eye gaze (`_eye_filters`).

### 6.2 $C^1$ Deadzone Continuity (`soft_deadzone` & `_radial_eye_deadzone`)

A classic linear "hard-knee" deadzone ($`f_{C^0}(x) = \max(0, |x| - d)\mathrm{sgn}(x)`$) is position-continuous ($C^0$) but has a **first-derivative jump** at $|x| = d$ ($`f'_{C^0}(d^-) = 0 \neq f'_{C^0}(d^+) = 1`$). Amplified by curve gain (e.g. `2.8` on Yaw), this causes a noticeable **stick-slip jump** when leaving center.

`soft_deadzone(value, deadzone, knee_ratio=0.5)` inserts a parabolic transition knee of width $`k = \max(10^{-6},\, 0.5 \cdot d)`$ for $`u = |x| - d > 0`$:

$$
f(x) = \mathrm{sgn}(x) \cdot \begin{cases} 0 & \text{if } |x| \le d \\[6pt] \dfrac{u^2}{2k} & \text{if } 0 < u < k \\[8pt] u - \dfrac{k}{2} & \text{if } u \ge k \end{cases}
$$

At $|x| = d$, $f(d) = 0$ and $f'(d^+) = 0$ (**zero-slope departure from center**); at $u = k$, both value and slope match $u - k/2$ ($C^1$ continuity). For eye gaze (`_radial_eye_deadzone`), `soft_deadzone` is applied **radially on Euclidean norm** $`r = \sqrt{\psi_e^2 + \theta_e^2}`$ to avoid an unnatural axial "dead cross" on diagonal glances.

### 6.3 Adaptive `BlinkGate` & Cubic `FaceLossSmoother`

* **`BlinkGate` (`filters.py`):** during a blink (~100–180 ms), the descending eyelid pushes iris landmarks `468`/`473` downward (false vertical spike up to $15^\circ$). When $`\text{EAR} < \max(0.12,\; \text{EAR}_{\text{base}} \cdot r_{\mathrm{th}})`$, `BlinkGate` freezes `_last_valid_gaze` for `blink_hold_ms` (`150 ms`). When eyes are clearly open ($`\text{EAR} > 1.15 \cdot \text{EAR}_{\text{th}}`$), the baseline tracks ambient lighting via IIR: $`\text{EAR}_{\text{base}} \leftarrow 0.98\,\text{EAR}_{\text{base}} + 0.02\,\text{EAR}`$.
* **`FaceLossSmoother` (`filters.py`):** holds the last valid 6DoF pose for `HOLD_S = 0.15 s` (masking 1–5 frame dropouts), then smoothly decays all 6 axes to zero over `return_duration_s` (`1.0 s`) via a **cubic Hermite smoothstep** $\gamma(\alpha) = \alpha^2(3 - 2\alpha)$.

### 6.4 Pre-Fusion Inversion Architecture & Legacy Profile Migration

Applying a single `invert` flag *after* summing head and eyes fails when head and eye directions have opposite signs in a simulator's coordinate convention. In `PoseFusionPipeline.process`:

$$
h_i^{\pm} = (-1)^{\text{curves}[i].\text{invert}} \, \hat{h}_i \quad (i \in \{0..5\})
$$

$$
e_{\psi}^{\pm} = (-1)^{s_{\psi}} \, \mathrm{clamp}(\tilde{\psi}_e, \pm \psi_{e,\max}), \qquad e_{\theta}^{\pm} = (-1)^{s_{\theta}} \, \mathrm{clamp}(\tilde{\theta}_e, \pm \theta_{e,\max})
$$

$$
u_{\psi} = h_{\psi}^{\pm} + w_{\psi}\, e_{\psi}^{\pm}, \qquad u_{\theta} = h_{\theta}^{\pm} + w_{\theta}\, e_{\theta}^{\pm}
$$

Then `AxisResponseCurve.apply(fused_pre[i], curves[i], apply_invert=False)` evaluates the odd power curve (`REFERENCE_SPAN = 25.0`, `norm <= 4.0`). A `@model_validator(mode="before")` (`TrackerConfig._migrate_legacy_eye_inversion` in `config.py`) transparently migrates older JSON profiles lacking `eye_invert_yaw`/`eye_invert_pitch` by inheriting `curves.yaw.invert`/`curves.pitch.invert` once.

---

## 7. 240 Hz Upsampling Engine & Windows Kernel Timers (`interpolator.py`, `engine.py`)

### 7.1 Diagnosing *Sample-and-Hold* on High-Refresh Monitors

A webcam delivers frames every $16.67\text{ ms}$ (60 FPS) or $33.33\text{ ms}$ (30 FPS if `auto_exposure` lengthens shutter time in dim rooms), while the simulator renders at **120–240 FPS** ($4.17\text{--}8.33\text{ ms}$). Sending poses only on webcam arrival (*sample-and-hold*, `mode="off"`) freezes the virtual camera for 4–8 monitor frames before stepping abruptly, causing visible A-pillar *judder*. `MotionInterpolator` decouples `push_target()` from `step()` running at **240 Hz**.

### 7.2 `spring` Mode: Exact Analytical `SmoothCD` + Exponentially Decaying Micro-Prediction

Default `spring` mode integrates a **critically damped** ($\zeta = 1$) 2nd-order spring-damper $`\ddot{x} + 2\omega\dot{x} + \omega^2(x - x_{\text{target}}) = 0`$ via its **exact closed-form analytical solution** (unconditionally stable for any $\Delta t$, sharing one `math.exp(-omega * dt)` across all 6 axes):

$$
d_0 = x_n - x_{\text{target}}, \qquad c = (v_n + \omega\, d_0)\,\Delta t, \qquad E = e^{-\omega \Delta t}
$$

$$
v_{n+1} = (v_n - \omega\, c)\, E, \qquad x_{n+1} = x_{\text{target}} + (d_0 + c)\, E
$$

To prevent *stop-and-go* pulsing if `auto_exposure` drops webcam cadence to 25 FPS ($`\Delta t_{\text{cam}} = 40\text{ ms}`$), `push_target` tracks $`\Delta t_{\text{cam}}`$ via IIR ($`\Delta t_{\text{cam}} \leftarrow 0.8\,\Delta t_{\text{cam}} + 0.2\,\mathrm{clamp}(\Delta t_s, 0.004, 0.100)`$) and enforces $`\tau_{\text{eff}} = \max(T_{\mathrm{smooth}}/1000,\; 1.15\,\Delta t_{\text{cam}})`$ with $`\omega = 2 / \tau_{\text{eff}}`$. An optional micro-prediction (`prediction_ms = 4.0 ms`) decays exponentially to zero within $`2\,\Delta t_{\text{cam}}`$ (`lead = T_pred * exp(-age / max(cam_dt, 0.012))`) and clamps offset to `[-12.0, +12.0]`.

### 7.3 `hermite` Mode: Zero-Overshoot Monotone Cubic Splines

For exact point-to-point interpolation at the cost of **+1 webcam frame ($`\Delta t_{\text{cam}}`$) of structural latency**, `hermite` evaluates cubic Hermite basis polynomials on $u \in [0, 1]$ with Fritsch-Carlson-inspired monotone tangent clamping (`_clamp_monotone_tangent`: zero tangent on reversal/plateau, otherwise $|m| \le 2.5|\Delta|$), guaranteeing **zero overshoot**.

| Mode | Added Latency | Overshoot | Variable-FPS Behavior | Ideal Use Case |
| :--- | :---: | :---: | :--- | :--- |
| **`spring` (Default)** | **~0 ms** (compensated by `prediction_ms`) | None ($\zeta = 1$, clamped prediction) | Self-adapting ($`\tau_{\text{eff}} \ge 1.15\,\Delta t_{\text{cam}}`$) | Competitive GT / Formula / Rally |
| **`hermite`** | $`+1\,\Delta t_{\text{cam}}`$ (16–33 ms) | **Mathematically 0** (monotone tangents) | Exact at sampled nodes | Relaxed driving / Truck Sim / Streaming |
| **`off`** | 0 ms | 0 | *Sample-and-hold* steps | Raw debug or external OpenTrack filter |

### 7.4 Beating the Windows 11 Scheduler / EcoQoS (`_HighResPeriodicTimer`)

A naive `time.sleep(1/240)` on Windows 10/11 degrades to **15.625 ms (64 Hz)** as soon as a fullscreen DirectX game runs in foreground (Windows 11 EcoQoS background throttling + per-process timer isolation). SimSight solves this in `engine.py` using:
1. `_elevate_process_priority()`: `SetPriorityClass(GetCurrentProcess(), 0x00008000)` (`ABOVE_NORMAL_PRIORITY_CLASS`).
2. `_HighResPeriodicTimer`: creates an NT kernel high-resolution waitable timer via `CreateWaitableTimerExW(None, None, 0x00000002, 0x1F0003)` (`CREATE_WAITABLE_TIMER_HIGH_RESOLUTION`), scheduling relative deadlines in 100 ns units (`SetWaitableTimer` + `WaitForSingleObject`, with `winmm.timeBeginPeriod(1)` fallback) at **0% busy-wait CPU**.
3. **Phase-locked deadline loop:** `next_deadline += period` (eliminating cumulative timer drift), sustaining **239.9 – 240.0 Hz** under fullscreen DirectX load.

---

## 8. Zero-Allocation Output Protocols & Win32 Input (`outputs.py`, `hotkeys.py`)

### 8.1 OpenTrack UDP vs Zero-Allocation FreeTrack 2.0 Shared Memory

At 240 Hz, `OutputDispatcher.send_pose` executes **864,000 times per hour**:
* **`OpenTrackUdpSender`:** non-blocking `AF_INET`/`SOCK_DGRAM` socket packing a precompiled `struct.Struct("<6d")` (**48 bytes**, cm & degrees) to `127.0.0.1:4242` — **100% Anti-Cheat Safe** (zero process injection).
* **`FreeTrackSharedMemorySender`:** pre-allocates `self._data = FreeTrackData()` (**92 bytes**, mm & radians, populating both filtered and `Raw*` fields + 32-bit `DataID`) once in `__init__`, mutates fields in-place, and writes via **`shm.write(memoryview(self._data))`** (zero intermediate `bytes` allocations or GC pressure).

### 8.2 100 Hz Native Win32 Global Polling (`hotkeys.py`)

Third-party `SetWindowsHookEx` (`WH_KEYBOARD_LL`) libraries trigger Anti-Cheat flags (EAC/BattlEye) and ignore DirectInput steering wheels. `HotkeyListener` polls at **100 Hz** (`0.01 s`) using `user32.GetAsyncKeyState` (`KEY:<vk>`) and `winmm.joyGetPosEx` (`JOY:<joy_id>:<btn_idx>`, `JOY_RETURNBUTTONS = 0x0080`) with an explicit **13×`c_uint32` (`52`-byte) 64-bit-safe `JOYINFOEX` struct**, per-tick `joy_cache`, `250 ms` rising-edge debounce, and an O(1) bit-isolation *Learn Mode* (`(newly_pressed & -newly_pressed).bit_length() - 1`) that suppresses mouse clicks and re-syncs state before exiting.

---

## 9. Zero-Build Web UI & Calibration Guard (`server.py`, `web/`)

* **Zero-Build Frontend:** `index.html`, `app.js`, and `styles.css` use Vanilla ES2022 + HTML5 2D Canvas (no Node/Webpack step), 90 ms debounced `PUT /api/config` saves, and `asyncio.to_thread(...)` offloading in `server.py` for `/api/cameras`, `/api/calibration/5point/sample`, and `/api/hotkeys/learn` so `/ws/telemetry` stays locked at **30 Hz**.
* **Bit-Accurate Curve Parity:** `softDeadzoneC1()` and `evalAxisCurve()` in `app.js` mirror `filters.py` identically so the live amber telemetry dot sits directly on the Canvas curve at 0 ms network lag.
* **5-Point Wizard State Machine & Head-Stillness Guard (`start5PointWizard`):** enters fullscreen with a blocking briefing (`waitForWizardBriefing`), resets & recenters on `Space`/`Enter`, and checks `latestTelemetry.raw_head` every 80 ms with a **Schmitt-trigger hysteresis (`5.5°` warn / `4.5°` clear)**—pausing sampling and displaying a warning directly on the target dot if the driver turns their head instead of moving only their eyes.

---

## 10. Quick Guide to Extending the Codebase

1. **New Filter / DSP Stage:** add typed fields to `FilterConfig` (`config.py`), implement a stateless/stateful I/O-free class with `configure()`, `reset()`, `update()` (`filters.py`), wire into `PoseFusionPipeline` (`fusion.py`), and bind sliders in `index.html` + `app.js`.
2. **New Output Protocol (e.g. vJoy, TrackIR `NPClient`, SimConnect):** add toggles to `OutputConfig` (`config.py`), implement a zero-allocation sender (`set_enabled`, `send`, `close`) in `outputs.py`, and register it in `OutputDispatcher` (automatically driven at 240 Hz by `_output_loop`).
3. **New Vision Backend (e.g. ONNX Runtime DirectML/CUDA or IR Camera):** implement `process_frame(frame_bgr, timestamp_s) -> VisionResult` and `close()` matching the `VisionResult` contract (`vision.py`), and select it in `TrackingEngine.start()` (`engine.py`). All downstream 3D math, filters, and 240 Hz upsampling remain unchanged.

---

<a id="architettura-completa-in-italiano"></a>

## 🇮🇹 Architettura Completa in Italiano

Questo documento descrive in dettaglio l'architettura interna, i modelli matematici e le scelte di ingegneria dei sistemi di **SimSight** (`simsight-tracker`), il sistema di tracciamento combinato **Testa (6DoF) + Sguardo (2DoF)** a bassissima latenza progettato in Italia per simulatori di guida su Windows.

---

## 1. Visione Architetturale & Budget di Latenza (Python 3.14 vs C++)

Un dubbio classico nella progettazione di tracker real-time per il Sim Racing riguarda la scelta del linguaggio: *"Python può davvero sostenere un pipeline di Computer Vision 6DoF + Eye Tracking + output a 240 Hz senza introdurre jitter o rubare risorse al simulatore?"*

La risposta ingegneristica risiede nella **decomposizione del profilo di esecuzione CPU**: in SimSight, Python funge esclusivamente da **piano di orchestrazione e controllo**, mentre **oltre il 95% dei cicli di calcolo pesante viene eseguito in codice nativo C/C++ compilato con istruzioni vettoriali SIMD (AVX2 / FMA)** fuori dal Global Interpreter Lock (GIL).

### 1.1 Scomposizione del Budget di Latenza per Frame (640×480 @ 60 FPS)

| Stadio della Pipeline | Modulo / Metodo | Runtime Esecutivo | Tempo Tipico | Rilascio GIL |
| :--- | :--- | :--- | :---: | :---: |
| Acquisizione UVC + Decodifica MJPG | `CameraCapture._capture_loop` (`cv2.VideoCapture.read`) | C++ DirectShow + `libjpeg-turbo` SIMD | ~0.4 ms* | Sì |
| Flip & Conversione Spazio Colore | `cv2.flip`, `cv2.cvtColor(BGR2RGB)` | C++ OpenCV IPP / AVX2 | ~0.15 ms | Sì |
| Inferenza 478 Landmark + Posa 4×4 | `FaceEyeLandmarker.process_frame` (`detect_for_video`) | C++ MediaPipe Tasks / LiteRT XNNPACK | ~3.2 – 4.0 ms | Sì |
| Geometria Iride, SVD/SO(3) & Filtri 1€ | `_eye_metrics`, `CalibrationManager`, `PoseFusionPipeline` | NumPy BLAS/LAPACK + float CPython | ~0.45 ms | Parziale |
| Upsampling Analitico 240 Hz | `MotionInterpolator.step` (aritmetica scalare pura) | Float nativi CPython (zero NumPy) | ~0.008 ms / tick | N/A (8 µs) |
| Serializzazione UDP / Shared Memory | `OpenTrackUdpSender`, `FreeTrackSharedMemorySender` | C `struct.pack` / `mmap` + `memoryview` | ~0.012 ms / tick | Sì (syscall) |

*\*Tempo di CPU attivo dopo la consegna del buffer DMA USB; su frame privo di volto il detector rapido termina in ~2.2 ms complessivi, mentre a regime con il regressore denso a 478 landmark + iridi attivo la latenza totale di `TrackingEngine._tracking_loop` (`loop_latency_ms`) si attesta a **~4.0 – 5.0 ms** (meno di un terzo del budget di 16.67 ms a 60 FPS), con un overhead attribuibile all'interprete Python puro di **~1 ms**.*

### 1.2 Perché una Web UI FastAPI/Uvicorn On-Demand batte una GUI Desktop (Qt / PySide6)

Nei simulatori moderni (Assetto Corsa Competizione, iRacing, Le Mans Ultimate, Automobilista 2), ogni ciclo di GPU, banda PCIe e contesto DirectX/OpenGL è prezioso per mantenere frametime stabili (es. 120–240 FPS in Triplo Monitor o VR).

Una GUI desktop tradizionale (Qt6 / PySide6, WPF o Electron sempre aperto):
1. Mantiene attivo in memoria un **contesto GPU hardware-accelerated** (ANGLE/Direct3D/OpenGL) che compete con lo scheduler grafico WDDM di Windows.
2. Costringe un event-loop grafico a ridisegnare widget, barre e preview video anche quando la finestra è ridotta a icona o su un monitor secondario (~2–5% di CPU costante e micro-spike sul thread UI).
3. Non è raggiungibile da dispositivi esterni senza scrivere un protocollo di rete dedicato.

SimSight adotta invece un'architettura **Headless Engine + Web UI On-Demand** (`server.py` + `engine.py`) governata da due contatori atomici di riferimento:
* **`active_video_clients`** (`TrackingEngine.adjust_video_clients`): lo stream MJPEG (`/api/video.mjpg`) incrementa il contatore all'apertura della connessione HTTP e lo decrementa nel blocco `finally` alla chiusura. Nel cuore di `_tracking_loop` (`engine.py`):
  ```python
  should_encode_jpeg = video_clients > 0 and (now - self._latest_jpeg_ts) >= (1.0 / 25.0)
  ```
  Quando la scheda del browser viene chiusa (o l'utente clicca *"Spegni Preview Video"*), `active_video_clients` scende a `0`: `self._latest_jpeg` viene rilasciato (`None`), `draw_debug_overlay()` **non viene mai chiamata** (zero copie del buffer immagine `frame_bgr.copy()`) e `cv2.imencode(".jpg", ...)` **viene completamente spento**.
* **`active_ws_clients`** (`TrackingEngine.adjust_ws_clients`): il task asincrono `/ws/telemetry` esiste solo finché c'è almeno un client WebSocket connesso. Con 0 client aperti, Uvicorn rimane in stato `epoll`/`IOCP` dormiente a **0.0% CPU e 0% GPU**.
* **Ergonomia Sim Rig via LAN (`--lan`):** avviando `simsight --lan` (`main.py`), Uvicorn espone la dashboard su `0.0.0.0:8420`. Il pilota seduto nell'abitacolo può aprire l'interfaccia dallo **smartphone o tablet fissato sul rig**, tarare curve, inversioni o ricentrare, senza mai fare `Alt+Tab` fuori dal simulatore fullscreen.

| Criterio Architetturale | GUI Desktop Tradizionale (Qt / PySide6) | SimSight Web UI On-Demand (FastAPI + Vanilla JS) |
| :--- | :--- | :--- |
| **Carico GPU in gara (UI chiusa)** | Contesto GPU allocato in VRAM (~80–250 MB) | **Assoluto 0%** (nessun processo grafico attivo) |
| **Encoding / Blit Video in gara** | Spesso attivo in background | **0%** (`active_video_clients == 0` spegne overlay e JPEG) |
| **Controllo da Smartphone sul Rig** | Impossibile senza app separata | **Nativo via Wi-Fi LAN** (`--lan`, responsive touch UI) |
| **Dipendenze Binari & Packaging** | ~150+ MB di DLL Qt6 | Pochi KB di HTML/CSS/JS statici zero-build |

---

## 2. Mappa dei Moduli & Flusso Dati End-to-End

Il sistema segue una topologia **pipeline unidirezionale disaccoppiata in frequenza**: il dominio di acquisizione/visione lavora alla cadenza fisica del sensore CMOS (30–120 FPS), mentre il dominio di attuazione verso il simulatore lavora a cadenza isocrona ad alta frequenza (**240 Hz**).

```mermaid
flowchart LR
    subgraph HW["Hardware & Input OS"]
        WEBCAM["Webcam UVC (DirectShow MJPG)"]
        WHEEL["Tastiera & Volante USB (user32 / winmm)"]
    end

    subgraph CAP["Dominio Cattura (30-120 FPS)"]
        CAM["CameraCapture (Single-Slot Buffer)"]
    end

    subgraph VIS["Dominio Visione & Fusione (Thread tracking-engine)"]
        MP["FaceEyeLandmarker (MediaPipe VIDEO 478 lm + Matrix 4x4)"]
        CAL["CalibrationManager (SVD SO3 + Decoupling + Ridge 5pt)"]
        FLT["BlinkGate + OneEuroFilter (6 Head + 2 Eye)"]
        FUS["PoseFusionPipeline (Pre-Curve Signs + Soft Deadzone C1 + Curves + FaceLoss)"]
    end

    subgraph OUT240["Dominio Upsampling Isocrono (240 Hz)"]
        INT["MotionInterpolator (SmoothCD Spring / Monotone Hermite)"]
        DISP["OutputDispatcher"]
    end

    subgraph SIM["Simulatori & Client"]
        UDP["OpenTrack UDP (127.0.0.1:4242, 48B 6x float64)"]
        SHM["FreeTrack 2.0 (mmap FT_SharedMem, 92B)"]
        WEB["FastAPI / Uvicorn (REST + WS 30Hz + MJPEG 25Hz)"]
    end

    WEBCAM --> CAM
    CAM -->|"wait_for_frame (Condition)"| MP
    MP -->|"VisionResult (R, t, iris_rx, iris_ry, ear)"| CAL
    CAL --> FLT
    FLT --> FUS
    FUS -->|"push_target(pose, ts_s, now_arr)"| INT
    INT -->|"step(tick_now) @ 240 Hz"| DISP
    DISP --> UDP
    DISP --> SHM
    WHEEL -->|"HotkeyListener (100 Hz)"| FUS
    FUS -.->|"On-Demand (client > 0)"| WEB
```

### Responsabilità dei Moduli in `src/tracker/`

| File | Classi / Funzioni Chiave | Responsabilità Architetturale |
| :--- | :--- | :--- |
| `__init__.py` | `__version__` | Metadati del package Python (`0.1.0`). |
| `main.py` | `main`, `parse_args`, `_detect_lan_ip` | Entrypoint CLI (`simsight`), risoluzione IP LAN, bootstrap `TrackingEngine` e server `uvicorn`. |
| `config.py` | `TrackerConfig`, `ProfileManager`, `FILTER_PRESETS`, `*Config` | Schemi Pydantic v2 validati, migrazione trasparente profili legacy (`_migrate_legacy_eye_inversion`) e persistenza JSON atomica (`.tmp` + `os.replace`). |
| `camera.py` | `CameraCapture`, `list_cameras` | Lettura asincrona DirectShow (`cv2.CAP_DSHOW`), configurazione hardware MJPG/esposizione manuale e consegna *single-slot* senza code. |
| `vision.py` | `FaceEyeLandmarker`, `VisionResult`, `draw_debug_overlay`, `ensure_model_downloaded` | Download atomico di `face_landmarker.task`, wrapper MediaPipe `RunningMode.VIDEO`, estrazione matrice cranica $4\times 4$, metrica iride invariante al Roll, EAR e overlay MJPEG. |
| `calibration.py` | `CalibrationManager`, `CalibrationState`, `orthogonalize_rotation`, `rotation_matrix_to_euler_deg` | Autotaratura 1.5s con finestra di stabilità, proiezione SVD su $SO(3)$, disaccoppiamento 3D angolo camera, decomposizione Tait-Bryan `Y-X-Z` e regressione Ridge standardizzata a 5 punti. |
| `filters.py` | `OneEuroFilter`, `soft_deadzone`, `AxisResponseCurve`, `BlinkGate`, `FaceLossSmoother` | DSP real-time: filtro 1€ adattivo, deadzone quadratica $C^1$, curva di risposta esponenziale, congelamento ammiccamento con baseline adattiva e ritorno *smoothstep* su perdita volto. |
| `fusion.py` | `PoseFusionPipeline`, `TrackingFrameResult`, `AXES` | Orchestrazione per-frame della catena Calibrazione $\to$ Filtri $\to$ Deadzone Radiale Occhi $\to$ Inversioni Indipendenti $\to$ Somma Pesata $\to$ Curve 6 Assi $\to$ Telemetria. |
| `interpolator.py` | `MotionInterpolator`, `_clamp_monotone_tangent` | Upsampling temporale da FPS camera a 240 Hz tramite oscillatore criticamente smorzato analitico (`spring`) con micro-predizione o spline cubica monotona (`hermite`). |
| `outputs.py` | `OutputDispatcher`, `OpenTrackUdpSender`, `FreeTrackSharedMemorySender`, `FreeTrackData` | Trasmissione binaria non-bloccante a zero allocazioni verso OpenTrack (UDP 48 byte) e memoria condivisa Windows `FT_SharedMem`. |
| `hotkeys.py` | `HotkeyListener`, `JOYINFOEX`, `play_feedback_tone`, `format_binding_label` | Polling globale Win32 a 100 Hz per tastiera (`user32`) e volanti/button-box USB (`winmm`), debounce rising-edge, macchina *Learn Mode* e feedback sonoro asincrono. |
| `engine.py` | `TrackingEngine`, `_HighResPeriodicTimer`, `_elevate_process_priority` | Coordinatore multithread, elevazione priorità processo Windows, timer kernel ad alta risoluzione a 240 Hz, gestione client attivi e API sincrone/asincrone di controllo. |
| `server.py` | `create_app`, `CalibrationSampleRequest`, `HotkeyLearnRequest` | Applicazione ASGI FastAPI: REST API, streaming MJPEG on-demand, WebSocket telemetria a 30 Hz e offloading su thread-pool (`asyncio.to_thread`) delle chiamate bloccanti. |
| `web/*` | `index.html`, `app.js`, `styles.css` | Dashboard Vanilla JS zero-build: rendering Canvas 2D a 60 FPS delle curve e del reticolo cockpit, sincronizzazione live debounced (90 ms) e Wizard 5 Punti fullscreen con guardiano testa. |

---

## 3. Modello di Concorrenza (4 Thread Daemon + Event Loop Asyncio) e Gerarchia dei Lock

In condizioni operative standard (`use_hardware=True`), il processo SimSight ospita **4 thread daemon dedicati** più il **thread principale dell'event-loop `asyncio` di Uvicorn** (oltre a micro-thread effimeri `tone-<kind>` lanciati da `play_feedback_tone` per non bloccare mai alcun loop durante i beep di `winsound.Beep`).

```mermaid
sequenceDiagram
    participant CAM as Thread camera-capture
    participant ENG as Thread tracking-engine
    participant INT as MotionInterpolator (_lock)
    participant OUT as Thread output-240hz
    participant HK as Thread hotkey-listener
    participant WEB as Main Thread uvicorn-asyncio

    loop Ogni Frame Sensore (es. 16.6 ms @ 60 FPS)
        CAM->>CAM: cap.read() [bloccante fuori lock]
        CAM->>ENG: _latest = (id, ts, frame) + _cond.notify_all()
        ENG->>ENG: FaceEyeLandmarker.process_frame() [fuori da _lock]
        ENG->>ENG: Acquisisce TrackingEngine._lock
        ENG->>ENG: PoseFusionPipeline.process()
        ENG->>INT: push_target(final_output, ts_s, now_arr)
        ENG->>ENG: Rilascia TrackingEngine._lock
        opt active_video_clients > 0 (max 25 Hz)
            ENG->>ENG: draw_debug_overlay + cv2.imencode('.jpg') [fuori da _lock]
        end
    end

    loop Clock Kernel _HighResPeriodicTimer (ogni 4.16 ms @ 240 Hz)
        OUT->>INT: step(tick_now) [micro-lock ~2 us, zero TrackingEngine._lock]
        OUT->>OUT: OutputDispatcher.send_pose() [UDP / FT_SharedMem]
    end

    loop Polling Win32 (ogni 10 ms @ 100 Hz)
        HK->>HK: GetAsyncKeyState / joyGetPosEx
        opt Rising-Edge & Debounce >= 250 ms
            HK->>ENG: recenter() / toggle_pause()
        end
    end

    opt Scheda Browser Aperta
        WEB->>ENG: GET/PUT /api/config, /ws/telemetry (30 Hz)
    end
```

### 3.1 Single-Slot Frame Buffer (`CameraCapture`): Perché NON usiamo `queue.Queue`

Nella visione artificiale batch si usa tipicamente una coda FIFO (`queue.Queue(maxsize=N)`) tra produttore e consumatore. Nel tracciamento testa/occhi per Sim Racing, **qualsiasi coda FIFO è un anti-pattern letale**:
* Se per un picco momentaneo di sistema l'inferenza impiega 19 ms invece di 16.6 ms, una coda accumula 1–3 frame arretrati. Da quel momento in poi, il pilota subisce **33–50 ms di ritardo permanente di accodamento** (*bufferbloat* visivo).
* Anche svuotando una `Queue` con cicli `get_nowait()`, si pagano inutili allocazioni di nodi, contese di mutex multipli ed eccezioni `queue.Empty`.

`CameraCapture` (`camera.py`) implementa invece un **Single-Slot Atomic Overwrite Buffer** sincronizzato da `self._cond = threading.Condition(self._lock)`:
1. Il driver DirectShow viene configurato con `cv2.CAP_PROP_BUFFERSIZE = 1.0` e formato `MJPG` (`_apply_capture_props`), riducendo al minimo il buffering interno a livello kernel/UVC.
2. Il thread `camera-capture` rimane bloccato su `cap.read()` **senza tenere alcun lock**. Appena il frame è decodificato ed eventualmente specchiato (`cv2.flip`), acquisisce `self._cond` per poche decine di nanosecondi e **sovrascrive l'unico slot**:
   ```python
   ts = time.perf_counter()
   with self._cond:
       self._frame_id += 1
       self._latest = (self._frame_id, ts, frame)
       self._frame_timestamps.append(ts)
       self._cond.notify_all()
   ```
3. Il thread `tracking-engine` attende tramite `wait_for_frame(last_frame_id, timeout_s=0.1)`: si sveglia istantaneamente sul `notify_all()` non appena `self._latest[0] != last_frame_id`. Se un frame intermedio è arrivato mentre MediaPipe elaborava il precedente, viene **scartato a costo zero** per sovrascrittura del riferimento alla tupla, garantendo matematicamente che ogni ciclo di visione parta sempre dall'istante fisico più recente possibile (*freshness guarantee*).

### 3.2 Isolamento dei Lock a 240 Hz e Prevenzione del Jitter

Il requisito più stringente dell'intero motore è che il thread `output-240hz` (`TrackingEngine._output_loop`, periodo $T = 4.166\text{ ms}$) **non subisca mai inversioni di priorità o attese su I/O disco e rete HTTP**.

Se `_output_loop` dovesse acquisire il lock principale `TrackingEngine._lock`:
* Una richiesta REST `PUT /api/config` che valida modelli Pydantic, aggiorna i sottosistemi o attende una serializzazione bloccherebbe più tick consecutivi a 240 Hz.
* Ancora peggio, `ProfileManager.save()` esegue I/O su filesystem (`write_text` su `.tmp` + `os.replace`, che su NTFS può richiedere 2–15 ms). Per questo motivo, anche in `TrackingEngine.update_config()`, `self.profiles.save(cfg_to_save)` viene invocato **fuori** da `with self._lock:` su una deep-copy immutabile!

Di conseguenza, `_output_loop` è progettato per essere **completamente isolato da `TrackingEngine._lock`**:
* Legge `self._paused_flag` (booleano scalare) e `self._cam_dims` (tupla immutabile `(int, int)` sostituita atomicamente per riferimento sotto GIL).
* Acquisisce `MotionInterpolator._lock` (`threading.Lock` non ricorsivo): la sezione critica contiene **esclusivamente aritmetica su liste di 6 `float` nativi Python** (nessuna allocazione di array NumPy, nessun I/O, durata misurata **< 5 µs**).
* Acquisisce `OutputDispatcher._lock` (`threading.RLock`) per impacchettare 48/92 byte in memoria e spedirli su socket UDP non-bloccante / `mmap`.
* Acquisisce il micro-lock dedicato `TrackingEngine._out_meta_lock` solo per registrare il timestamp in `self._output_times` (`deque(maxlen=120)`).

### 3.3 Gerarchia Globale dei Lock (Deadlock-Freedom)

Per garantire l'assenza matematica di deadlock (cicli nel grafo di acquisizione), tutti i mutex rispettano un ordine parziale stretto dall'alto verso il basso:

| Livello | Lock | Tipo | Protetto / Scopo | Può Acquisire Sotto di Sé |
| :---: | :--- | :---: | :--- | :--- |
| **L1** | `HotkeyListener._learn_lock` | `Lock` | Mutua esclusione di una sessione `learn_next_binding` | `HotkeyListener._lock` |
| **L1** | `TrackingEngine._lock` | `RLock` | Stato pipeline, config attiva, contatori client, snapshot telemetria | `MotionInterpolator._lock`, `OutputDispatcher._lock`, `CameraCapture._lock`, `HotkeyListener._lock`, `_out_meta_lock` |
| **L2** | `ProfileManager._lock` | `RLock` | Lettura/scrittura atomica file JSON in `profiles/` | *Nessuno* (foglia filesystem) |
| **L2** | `CameraCapture._lock` / `_cond` | `Lock` + `Condition` | Slot `_latest`, flag `_props_dirty` / `_reopen_needed`, `_frame_timestamps` | *Nessuno* (foglia cattura) |
| **L2** | `HotkeyListener._lock` | `RLock` | Mappa `_bindings`, stato `_prev_down`, flag `_learning` | *Nessuno* (foglia hotkeys) |
| **L3** | `MotionInterpolator._lock` | `Lock` | Stato cinematica 6DoF (`_x`, `_v`, `_p0`, `_p1`, `_m0`, `_m1`) | *Nessuno* (foglia ultra-veloce 240 Hz) |
| **L3** | `OutputDispatcher._lock` | `RLock` | Socket UDP e handle `mmap` FreeTrack | *Nessuno* (foglia output 240 Hz) |
| **L3** | `TrackingEngine._out_meta_lock` | `Lock` | Finestra mobile `_output_times` per misura Hz uscita | *Nessuno* (foglia telemetria Hz) |

> **Invariante verificabile:** Nessun lock di livello **L2** o **L3** acquisisce mai `TrackingEngine._lock` (**L1**). Inoltre l'inferenza pesante `FaceEyeLandmarker.process_frame()` e la codifica `cv2.imencode(".jpg")` girano **fuori** da `TrackingEngine._lock`, cosicché le letture `/ws/telemetry` non attendono mai MediaPipe.

---

## 4. Computer Vision: Cranio Metrico 6DoF & Geometria Iride Roll-Invariante (`vision.py`)

Il modulo `vision.py` incapsula l'estrazione simultanea della posa rigida 6DoF del cranio e della direzione normalizzata dello sguardo a partire da un singolo frame RGB monocolare.

### 4.1 MediaPipe Tasks `FaceLandmarker` in `RunningMode.VIDEO` e Monotonia Temporale

`FaceEyeLandmarker` utilizza l'API moderna C++ **MediaPipe Tasks** (`mediapipe.tasks.python.vision.FaceLandmarker`) con il bundle float16 `face_landmarker.task` (scaricato atomicamente al primo avvio da `ensure_model_downloaded` tramite file temporaneo `.task.tmp` + `os.replace`).

La configurazione sceglie deliberatamente:
* `running_mode=RunningMode.VIDEO`: a differenza di `IMAGE` (che riesegue il pesante *Face Detector* BlazeFace sull'intero fotogramma ad ogni chiamata), la modalità `VIDEO` usa il bounding-box proiettato dai landmark del frame $k-1$ per ritagliare la ROI del frame $k$, abbattendo la latenza a ~4 ms e riducendo drasticamente il rumore ad alta frequenza sui contorni oculari.
* `output_facial_transformation_matrixes=True` e `output_face_blendshapes=False`: disattivare le 52 blendshape espressive risparmia un intero ramo MLP non necessario per il Sim Racing.

**Il vincolo del timestamp strettamente monotono:** il grafo interno C++ `FlowLimiterCalculator` / `PacketCloner` di MediaPipe in modalità `VIDEO` solleva un'eccezione fatale `ValueError` se riceve due frame con timestamp in millisecondi uguali o decrescenti (situazione possibile ad alti FPS quando due letture distano $`< 1\text{ ms}`$ dopo quantizzazione intera, o su reset di test sintetici). `process_frame` impone quindi l'invariante:

$$
t_{\text{ms}}^{(k)} = \max\!\left(\lfloor 1000 \cdot t_s^{(k)} \rfloor,\; t_{\text{ms}}^{(k-1)} + 1\right)
$$

implementato alle righe 132–133 di `vision.py`:
```python
ts_ms = max(int(timestamp_s * 1000.0), self._last_ts_ms + 1)
self._last_ts_ms = ts_ms
```

### 4.2 Perché `facial_transformation_matrixes` invece di `cv2.solvePnP`

Molti head-tracker amatoriali estraggono 6 landmark 2D (punta del naso, mento, angoli degli occhi, angoli della bocca) e invocano `cv2.solvePnP` su un modello 3D generico. Tale approccio soffre di due difetti strutturali gravi in gara:
1. **Accoppiamento alle deformazioni facciali:** se il pilota parla in chat vocale (Discord/TeamSpeak), respira a bocca aperta o stringe le labbra in staccata, il mento e gli angoli della bocca traslano verso il basso, e `solvePnP` interpreta l'apertura della mandibola come un **falso Pitch della testa** di diversi gradi!
2. **Scala arbitraria su traslazione Z:** un modello a 6 punti arbitrari produce componenti traslazionali fuori scala fisica.

MediaPipe risolve invece internamente un problema di **allineamento Procrustes 3D pesato sull'intera mesh canonica a 468 vertici** (`CanonicalFaceModel`), assegnando pesi dominanti alle regioni craniche rigide (radice nasale, arcate zigomatiche, tempie, cantus oculari) e pesi quasi nulli a mandibola, labbra e palpebre mobili. Il risultato è una matrice omogenea $4 \times 4$ metrica (con traslazione espressa direttamente in **centimetri** nello spazio camera):

$$
T_{\text{cam} \leftarrow \text{face}} = \begin{bmatrix} R & \vec{t} \\ \vec{0}^T & 1 \end{bmatrix} \in SE(3), \qquad R \in SO(3),\quad \vec{t} = \begin{bmatrix} t_x \\ t_y \\ t_z \end{bmatrix}\text{ (cm)}
$$

### 4.3 Derivazione Matematica di `_eye_metrics`: Base Locale Roll-Invariante & Scale-Invariante

Per estrarre la rotazione pura dei bulbi oculari indipendentemente dalla posizione e dall'inclinazione della testa nello spazio, `FaceEyeLandmarker._eye_metrics` costruisce per ciascun occhio un **sistema di riferimento cartesiano 2D intrinseco all'orbita oculare**.

```mermaid
flowchart TD
    L["p_left: Cantus Sinistro Immagine (33 o 362)"] --> SPAN["Vettore Inter-Cantale: span = p_right - p_left"]
    R["p_right: Cantus Destro Immagine (133 o 263)"] --> SPAN
    SPAN --> NORM["Larghezza Palpebrale: L = ||span||_2"]
    SPAN --> UX["Versore Orizzontale Occhio: u_x = span / L"]
    UX --> UY["Versore Ortogonale Verticale: u_y = (-u_x.y, u_x.x)"]
    L --> C["Centro Orbitale: c = 0.5 * (p_left + p_right)"]
    R --> C
    C --> DELTA["Spostamento Pupilla: delta = p_iris - c"]
    IRIS["p_iris: Centro Iride (468 o 473)"] --> DELTA
    DELTA --> PROJ["Coordinate Normalizzate: dx = (delta . u_x)/L, dy = (delta . u_y)/L"]
    NORM --> PROJ
```

#### Ordinamento Coerente Sinistra $\to$ Destra dei Landmark
Nello spazio immagine (sia con `flip_horizontal=True` che `False`), entrambi gli occhi devono condividere la stessa convenzione di segno per $dx$ (positivo verso destra nell'immagine) e $dy$ (positivo verso il basso nell'immagine). Per questo in `vision.py` gli indici della mesh a 478 punti sono ordinati rigorosamente da **sinistra verso destra nell'immagine**:
* **`_EYE_A = (33, 133, 159, 145, 468)`**: cantus sinistro `33` (esterno destro del soggetto), cantus destro `133` (interno), palpebra superiore `159`, palpebra inferiore `145`, centro iride `468`.
* **`_EYE_B = (362, 263, 386, 374, 473)`**: cantus sinistro `362` (interno sinistro del soggetto), cantus destro `263` (esterno), palpebra superiore `386`, palpebra inferiore `374`, centro iride `473`.

#### Formulazione Analitica
Siano $`\vec{p}_L, \vec{p}_R, \vec{p}_U, \vec{p}_D, \vec{p}_I \in \mathbb{R}^2`$ le coordinate in pixel $`(x \cdot W,\, y \cdot H)`$ rispettivamente di cantus sinistro, cantus destro, palpebra superiore, palpebra inferiore e centro dell'iride.

1. **Vettore di apertura palpebrale e norma caratteristica:**

$$
\vec{s} = \vec{p}_R - \vec{p}_L, \qquad L = \|\vec{s}\|_2
$$

   (con guardia numerica $`L < 10^{-6} \implies (0, 0, 0)`$).
2. **Base ortonormale destrorsa 2D solidale all'occhio:**

$$
\vec{u}_x = \frac{\vec{s}}{L}, \qquad \vec{u}_y = \begin{bmatrix} -u_{x,y} \\ u_{x,x} \end{bmatrix}, \qquad \text{con } \vec{u}_x \cdot \vec{u}_y = 0,\; \|\vec{u}_x\| = \|\vec{u}_y\| = 1
$$

3. **Centro inter-cantale e spostamento relativo dell'iride:**

$$
\vec{c} = \frac{1}{2}(\vec{p}_L + \vec{p}_R), \qquad \vec{\delta} = \vec{p}_I - \vec{c}
$$

4. **Proiezione adimensionale normalizzata:**

$$
dx = \frac{\vec{\delta} \cdot \vec{u}_x}{L}, \qquad dy = \frac{\vec{\delta} \cdot \vec{u}_y}{L}
$$

#### Dimostrazione della Doppia Invarianza (Roll + Distanza Z)
Se il pilota inclina la testa di un angolo di Roll $\phi$ attorno all'asse ottico e si avvicina/allontana dalla webcam di un fattore di scala prospettico $`\kappa > 0`$, tutti i vettori 2D nel piano immagine subiscono la trasformazione di similitudine $`\vec{v}' = \kappa R_{2D}(\phi)\vec{v}`$ con $`R_{2D}(\phi) \in SO(2)`$:
* La nuova norma vale $`L' = \|\kappa R_{2D}(\phi)\vec{s}\|_2 = \kappa L`$.
* I nuovi versori ruotano solidalmente: $`\vec{u}'_x = R_{2D}(\phi)\vec{u}_x`$ e $`\vec{u}'_y = R_{2D}(\phi)\vec{u}_y`$.
* Il prodotto scalare è invariante per rotazioni ortogonali:

$$
dx' = \frac{(\kappa R_{2D}(\phi)\vec{\delta}) \cdot (R_{2D}(\phi)\vec{u}_x)}{\kappa L} = \frac{\kappa (\vec{\delta} \cdot \vec{u}_x)}{\kappa L} = dx
$$

  (e analogamente $dy' = dy$). Pertanto `(iris_rx, iris_ry)` — ottenuti come media binoculare $`\frac{1}{2}(dx_A + dx_B)`$ e $`\frac{1}{2}(dy_A + dy_B)`$ per abbattere la varianza del rumore di $\sqrt{2}$ — sono **esattamente invarianti sia all'inclinazione Roll della testa sia allo zoom/avanzamento del busto verso il volante**.

5. **Eye Aspect Ratio (EAR):**

$$
\text{EAR} = \frac{\|\vec{p}_U - \vec{p}_D\|_2}{L}, \qquad \overline{\text{EAR}} = \frac{1}{2}(\text{EAR}_A + \text{EAR}_B)
$$

   Anche l'EAR è normalizzato per $L$, rimanendo costante (~0.25–0.32 ad occhi aperti) al variare della distanza del pilota dallo schermo.

---

## 5. Algebra Lineare 3D, Disaccoppiamento Assi $SO(3)$ e Calibrazione Sguardo (`calibration.py`)

Il modulo `calibration.py` trasforma le grandezze grezze nello spazio camera in coordinate cockpit fisicamente disaccoppiate e mappa i rapporti iridei in angoli di sguardo $(\text{Yaw}, \text{Pitch})$.

### 5.1 Autotaratura Startup (1.5s), Mediana Robusta e Proiezione SVD su $SO(3)$

All'avvio (`CalibrationState.AUTO_CALIBRATING`), `CalibrationManager.feed_startup_sample` raccoglie una finestra temporale scorrevole di campioni `_StartupSample` (mantenendo fino a `1.25 * startup_duration_s`, default $1.5\text{ s}$, minimo 15 frame):

1. **Verifica di immobilità su finestra mobile:** su tutti i frame della finestra vengono calcolate le deviazioni standard per asse degli angoli di Eulero e della posizione 3D:

$$
\sigma_{\text{ang}} = \max_{j \in \{\psi,\theta,\phi\}} \mathrm{std}(\text{euler}_j), \qquad \sigma_{\text{pos}} = \max_{k \in \{x,y,z\}} \mathrm{std}(t_k)
$$

   Se $`\sigma_{\text{ang}} > \theta_{\mathrm{stab}}`$ ($2.5^\circ$) oppure $`\sigma_{\text{pos}} > d_{\mathrm{stab}}`$ ($1.5\text{ cm}$), l'utente si sta ancora sistemando sul sedile: il buffer scarta i campioni vecchi conservando solo gli ultimi 10 (`self.progress = 0.25`) finché la testa non si stabilizza.
2. **Stima robusta tramite mediana:** per traslazione neutra $`\vec{t}_0`$, centro irideo $`\vec{\text{iris}}_0`$ e apertura palpebrale $`\text{ear}_0`$ (filtrata sui soli frame ad occhi aperti con $`\text{ear} > 0.08`$) viene usata la **mediana** (`np.median`), rendendo lo zero completamente immune ad un eventuale battito di ciglia o spike singolo durante il secondo e mezzo di taratura.
3. **Proiezione della rotazione media su $SO(3)$ via SVD:** la media aritmetica elemento per elemento $`\bar{R} = \frac{1}{N}\sum_{i=1}^N R_i`$ di matrici di rotazione **non appartiene più a $SO(3)$** ($\bar{R}^T \bar{R} \neq I$). La funzione `orthogonalize_rotation` trova la matrice di rotazione propria più vicina in norma di Frobenius ($`\arg\min_{R \in SO(3)} \|R - \bar{R}\|_F`$, problema di Wahba/Kabsch) tramite Decomposizione ai Valori Singolari $\bar{R} = U \Sigma V^T$:

$$
R_0 = U \begin{bmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \\ 0 & 0 & \mathrm{sgn}(\det(U V^T)) \end{bmatrix} V^T \in SO(3)
$$

dove l'elemento $(3,3)$ previene qualsiasi riflessione impropria ($\det = -1$, gruppo $O(3) \setminus SO(3)$).

### 5.2 Cross-Axis Decoupling: Perché una Webcam Inclinata Genera Roll Parassita e Come $`R_0^T`$ lo Annulla

Nel 95% delle postazioni Sim Racing, la webcam non è all'altezza degli occhi (dove c'è il centro del monitor), ma è **appoggiata sul bordo superiore del monitor e inclinata verso il basso di $\alpha \approx 15^\circ\text{--}25^\circ$** (oppure montata sotto il monitor inclinata verso l'alto).

#### Il Problema Geometrico
Supponiamo che la camera sia inclinata di un angolo di Pitch $\alpha$ e che il pilota compia una **rotazione pura di Yaw di angolo $\psi$ attorno all'asse verticale del proprio collo** ($`\vec{y}_{\text{head}}`$):
* Nel riferimento della camera, l'asse del collo del pilota non coincide con $`\vec{y}_{\text{cam}}`$, ma giace nel piano $YZ$ inclinato di $\alpha$: $`\vec{n}_{\text{cam}} = [0,\, \cos\alpha,\, \sin\alpha]^T`$.
* Una rotazione attorno a $`\vec{n}_{\text{cam}}`$ possiede una componente $\psi \cos\alpha$ attorno a $`\vec{y}_{\text{cam}}`$ (Yaw) **e una componente parassita $\psi \sin\alpha$ attorno a $`\vec{z}_{\text{cam}}`$ (Roll)!**
* Se ci si limitasse a sottrarre gli angoli di Eulero grezzi ($`\psi_{\text{cam}} - \psi_0,\, \theta_{\text{cam}} - \theta_0,\, \phi_{\text{cam}} - \phi_0`$), girando la testa di $30^\circ$ verso l'apice di una curva con una webcam inclinata di $20^\circ$, l'orizzonte virtuale nell'abitacolo si inclinerebbe falsamente di $30^\circ \sin(20^\circ) \approx \mathbf{10.3^\circ}$ di Roll!

#### La Soluzione in $SO(3)$ (`compute_relative_head_pose`)
Durante la taratura neutra, la posa catturata $`R_0`$ codifica già l'orientamento esatto della terna anatomica del cranio rispetto alla terna ottica della webcam inclinata. Operando il cambio di base a sinistra tramite la trasposta $`R_0^T = R_0^{-1}`$ (ed eventuale correzione fine d'orizzonte $`R_{\text{offset}} = R_y(\psi_{\text{off}}) R_x(\theta_{\text{off}})`$):

$$
R_{\text{basis}} = R_{\text{offset}}\, R_0^T
$$

$$
R_{\text{rel}} = R_{\text{basis}}\, R_{\text{curr}} = R_{\text{offset}}\, R_0^T\, R_{\text{curr}}
$$

$$
\vec{t}_{\text{rel}} = R_{\text{basis}}\, (\vec{t}_{\text{curr}} - \vec{t}_0) = R_{\text{offset}}\, R_0^T\, (\vec{t}_{\text{curr}} - \vec{t}_0)
$$

Poiché una rotazione del pilota attorno al proprio asse anatomico $`\vec{u}_{\text{head}}`$ si scrive nello spazio camera come $`R_{\text{curr}} = R_0 R_{\text{head}}(\vec{u}_{\text{head}}, \psi)`$, moltiplicando a sinistra per $`R_0^T`$ si ottiene:

$$
R_0^T R_{\text{curr}} = R_0^T R_0 R_{\text{head}}(\vec{u}_{\text{head}}, \psi) = R_{\text{head}}(\vec{u}_{\text{head}}, \psi)
$$

L'inclinazione fisica della webcam $`R_0`$ **si cancella algebricamente in modo esatto** sia sulle rotazioni sia sul vettore traslazione $`\vec{t}_{\text{curr}} - \vec{t}_0`$ (cosicché sporgersi in avanti verso il parabrezza produce solo $Z$ puro e non un falso abbassamento verticale $Y$).

#### Decomposizione Intrinseca Tait-Bryan `Y-X-Z`
Da $`R_{\text{rel}}`$ gli angoli finali $(\psi, \theta, \phi) = (\text{Yaw}, \text{Pitch}, \text{Roll})$ vengono estratti in `rotation_matrix_to_euler_deg` secondo la fattorizzazione intrinseca `Y-X-Z`:

$$
R_{\text{rel}} = R_y(\psi)\, R_x(\theta)\, R_z(\phi) = \begin{bmatrix} c_\psi c_\phi + s_\psi s_\theta s_\phi & -c_\psi s_\phi + s_\psi s_\theta c_\phi & s_\psi c_\theta \\ c_\theta s_\phi & c_\theta c_\phi & -s_\theta \\ -s_\psi c_\phi + c_\psi s_\theta s_\phi & s_\psi s_\phi + c_\psi s_\theta c_\phi & c_\psi c_\theta \end{bmatrix}
$$

da cui:

$$
\theta = \arcsin(\mathrm{clamp}(-R_{1,2},\, -1,\, 1))
$$

$$
\text{se } |\cos\theta| > 10^{-5}: \quad \psi = \mathrm{atan2}(R_{0,2},\, R_{2,2}), \quad \phi = \mathrm{atan2}(R_{1,0},\, R_{1,1})
$$

$$
\text{altrimenti (Gimbal Lock } \theta \approx \pm 90^\circ\text{):} \quad \psi = \mathrm{atan2}(-R_{2,0},\, R_{0,0}), \quad \phi = 0
$$

La scelta dell'ordine `Y-X-Z` posiziona la singolarità di Gimbal Lock a $\text{Pitch} = \pm 90^\circ$ (guardare verticalmente il soffitto o il pavimento), una configurazione fisicamente irraggiungibile alla guida, mantenendo Yaw e Roll completamente regolari su tutto l'arco orizzontale.

### 5.3 Regressione Ridge Standardizzata a 5 Punti (`fit_5point_gaze`)

Senza taratura dedicata (`gaze_matrix is None`), `map_iris_to_degrees` applica guadagni scalari disaccoppiati di default (`default_eye_gain_yaw = 140.0`, `default_eye_gain_pitch = 110.0` °/unità) a $`(dx, dy) = (\text{iris}_{rx} - \text{iris}_{0,x},\, \text{iris}_{ry} - \text{iris}_{0,y})`$.

Tuttavia, ogni pilota ha una geometria palpebrale, una distanza dal monitor e un leggero angolo camera-occhio differenti. Il Wizard a 5 Punti campiona $`(dx_i, dy_i)`$ mentre lo sguardo fissa il centro $(0, 0)$ e i 4 angoli $`(\pm \frac{\text{FOV}_H}{2},\, \pm \frac{\text{FOV}_V}{2})`$ e stima una **matrice affine $M \in \mathbb{R}^{2 \times 3}$** (che compensa anche il cross-talk diagonale occhio-camera):

$$
\begin{bmatrix} \psi_{\text{eye}} \\ \theta_{\text{eye}} \end{bmatrix} = M \begin{bmatrix} 1 \\ dx \\ dy \end{bmatrix}
$$

#### Perché Serve la Standardizzazione Anisotropa per Colonna
Anatomicamente e prospetticamente, l'escursione verticale normalizzata dell'iride $dy$ (spesso $\pm 0.025$ unità, parzialmente occlusa dall'abbassamento della palpebra superiore quando si guarda in basso) è **2–3 volte più piccola** dell'escursione orizzontale $dx$ ($\pm 0.07$ unità).

Se applicassimo una regressione Ridge ordinaria $(X^T X + \lambda I)^{-1} X^T Y$ direttamente su $[1, dx, dy]$:
1. Dato che $dy^2 \ll dx^2$, il termine diagonale $`\sum dy_i^2`$ in $X^T X$ sarebbe minuscolo (~$2 \cdot 10^{-3}$), per cui una penalità $\lambda$ tarata su $dx$ schiaccerebbe eccessivamente il guadagno Pitch, oppure una $\lambda$ troppo piccola causerebbe l'esplosione del guadagno verticale in caso di occhi socchiusi.

`fit_5point_gaze` (`calibration.py`, righe 297–307) risolve il condizionamento in tre passi:
1. **Standardizzazione con floor fisiologico anti-degenerazione:**

$$
s_x = \max(\mathrm{std}(dx),\, 0.015), \qquad s_y = \max(\mathrm{std}(dy),\, 0.012)
$$

$$
X_s = \begin{bmatrix} 1 & dx_1 / s_x & dy_1 / s_y \\ \vdots & \vdots & \vdots \\ 1 & dx_N / s_x & dy_N / s_y \end{bmatrix}
$$

   I floor `0.015` e `0.012` impediscono la divisione per quasi-zero se l'utente per errore non ha mosso gli occhi durante il wizard.
2. **Risoluzione Tikhonov isotropa nello spazio standardizzato ($\lambda = 10^{-3}$, bias quasi libero $10^{-8}$):**

$$
\Lambda = \mathrm{diag}(10^{-8},\; \lambda,\; \lambda), \qquad W = (X_s^T X_s + \Lambda)^{-1} X_s^T Y \in \mathbb{R}^{3 \times 2}
$$

3. **De-standardizzazione e Clamp di Sicurezza:**

$$
W_{1,:} \leftarrow \frac{W_{1,:}}{s_x}, \qquad W_{2,:} \leftarrow \frac{W_{2,:}}{s_y}, \qquad M = W^T \in \mathbb{R}^{2 \times 3}
$$

   Infine i guadagni lineari $`M_{:, 1:3}`$ vengono limitati nell'intervallo **`[-450.0, 450.0]` °/unità** (`np.clip`), mentre `has_extreme_gaze_gain(config, limit=450.0)` attiva il flag diagnostico `gaze_high_gain_warn` nella Web UI qualora uno dei guadagni raggiunga la saturazione (sintomo di palpebre socchiuse nei punti bassi).

---

## 6. Elaborazione Segnali, Deadzone $C^1$ e Fusione Pre-Curva (`filters.py`, `fusion.py`)

### 6.1 Equazioni Discrete del Filtro 1€ (`OneEuroFilter`)

Un filtro passa-basso RC a frequenza fissa impone un compromesso inconciliabile nel Sim Racing: una frequenza di taglio bassa ($0.8\text{ Hz}$) elimina il tremolio del pixel in rettilineo ma introduce $`>120\text{ ms}`$ di ritardo di fase quando si gira la testa verso il punto di corda; una frequenza alta ($5\text{ Hz}$) è reattiva ma fa vibrare la telecamera.

Il **Filtro 1€ di Casiez et al.** (`OneEuroFilter` in `filters.py`) adatta dinamicamente la frequenza di taglio $`f_c`$ ad ogni campione $k$ in proporzione alla velocità stimata del segnale:

1. **Fattore di smoothing esponenziale per passo $`\Delta t_k = \max(t_k - t_{k-1},\, 10^{-4})`$:**

$$
\tau(f) = \frac{1}{2\pi \max(f, 10^{-4})}, \qquad \alpha(\Delta t, f) = \frac{1}{1 + \frac{\tau(f)}{\Delta t}}
$$

2. **Stima filtrata della derivata prima (con taglio fisso $`f_{c,d} = f_{c,d}`$):**

$$
\dot{x}_k = \frac{x_k - \hat{x}_{k-1}}{\Delta t_k}, \qquad \hat{\dot{x}}_k = \alpha(\Delta t_k, f_{c,d})\,\dot{x}_k + \big(1 - \alpha(\Delta t_k, f_{c,d})\big)\,\hat{\dot{x}}_{k-1}
$$

3. **Frequenza di taglio adattiva e filtraggio dello stato:**

$$
f_{c,k} = f_{c,\min} + \beta \, |\hat{\dot{x}}_k|
$$

$$
\hat{x}_k = \alpha(\Delta t_k, f_{c,k})\,x_k + \big(1 - \alpha(\Delta t_k, f_{c,k})\big)\,\hat{x}_{k-1}
$$

* **In rettilineo** ($`|\hat{\dot{x}}_k| \approx 0`$): $`f_{c,k} \to f_{c,\min}`$ (`0.8 Hz` testa, `1.2 Hz` occhi) $\implies$ attenuazione fortissima del micro-jitter.
* **In staccata / tornante** ($`|\hat{\dot{x}}_k| = 80^\circ/\text{s}`$ con $\beta = 0.04$): $`f_{c,k} = 0.8 + 3.2 = 4.0\text{ Hz}`$ $\implies$ la costante di tempo crolla da $199\text{ ms}$ a $40\text{ ms}$, azzerando il lag percepito.

`PoseFusionPipeline` istanzia **8 filtri 1€ indipendenti**: 6 per gli assi della testa (`_head_filters`) e 2 dedicati ai canali oculari (`_eye_filters`).

### 6.2 Continuità $C^1$ delle Deadzone (`soft_deadzone` e `_radial_eye_deadzone`)

Una deadzone lineare tradizionale a soglia ("hard-knee", $`f_{C^0}(x) = \max(0, |x| - d)\mathrm{sgn}(x)`$) è continua in posizione ($C^0$), ma presenta una **discontinuità di derivata prima** in $|x| = d$:

$$
f'_{C^0}(d^-) = 0 \neq f'_{C^0}(d^+) = 1
$$

Amplificata dal guadagno della curva (es. `gain = 2.8` su Yaw), questa discontinuità produce un brusco **effetto *stick-slip*** (scatto improvviso della visuale appena si esce dal centro).

`soft_deadzone(value, deadzone, knee_ratio=0.5)` introduce una regione di raccordo parabolico di larghezza $`k = \max(10^{-6},\, 0.5 \cdot d)`$ per $`u = |x| - d > 0`$:

$$
f(x) = \mathrm{sgn}(x) \cdot \begin{cases} 0 & \text{se } |x| \le d \\[6pt] \dfrac{u^2}{2k} & \text{se } 0 < u < k \\[8pt] u - \dfrac{k}{2} & \text{se } u \ge k \end{cases}
$$

Verifica di continuità $C^1$ ai due estremi del ginocchio:
* In $u = 0^+$ ($|x| = d$): $f(d) = 0$ e $`f'(d^+) = \left.\frac{u}{k}\right|_{u=0} = 0 \implies`$ **distacco dal centro a pendenza zero (infinitamente morbido)**.
* In $u = k$ ($|x| = d + k$): $\frac{k^2}{2k} = \frac{k}{2} = k - \frac{k}{2}$ (continuità $C^0$) e $`\left.\frac{u}{k}\right|_{u=k} = 1 = \frac{d}{du}(u - \frac{k}{2})`$ (continuità $C^1$ con pendenza unitaria a regime).

Per lo sguardo (`PoseFusionPipeline._radial_eye_deadzone`), applicare due deadzone cartesiane separate su Yaw e Pitch creerebbe una "croce morta" assiale innaturale nei movimenti obliqui della pupilla. SimSight applica quindi `soft_deadzone` **radialmente in norma euclidea** $`r = \sqrt{\psi_e^2 + \theta_e^2}`$:

$$
(\tilde{\psi}_e, \tilde{\theta}_e) = \begin{cases} (0, 0) & \text{se } r \le d_e \\[4pt] \dfrac{\mathrm{softDeadzone}(r, d_e)}{r} \, (\psi_e, \theta_e) & \text{se } r > d_e \end{cases}
$$

preservando esattamente l'angolo azimutale del vettore sguardo in ogni direzione 2D.

### 6.3 `BlinkGate` Adattivo e `FaceLossSmoother` Cubico

* **`BlinkGate` (`filters.py`):** durante un battito di ciglia (~100–180 ms), la palpebra superiore scende coprendo la pupilla e spingendo il landmark dell'iride `468`/`473` verso il basso (un falso spike verticale fino a $15^\circ$ di Pitch!). `BlinkGate` confronta l'EAR istantaneo con una soglia adattiva:

$$
\text{EAR}_{\text{th}} = \max(0.12,\; \text{EAR}_{\text{base}} \cdot r_{\mathrm{th}})
$$

  Appena $`\text{EAR} < \text{EAR}_{\text{th}}`$, congela l'ultimo vettore valido `_last_valid_gaze` e imposta una finestra di guardia `hold_until_s = timestamp_s + hold_ms / 1000` (default `150 ms`) per coprire anche la fase di riapertura della palpebra. Quando invece gli occhi sono ben aperti ($`\text{EAR} > 1.15 \cdot \text{EAR}_{\text{th}}`$), la baseline si adatta lentamente alle variazioni di illuminazione ambientale tramite un filtro IIR:

$$
\text{EAR}_{\text{base}} \leftarrow 0.98\,\text{EAR}_{\text{base}} + 0.02\,\text{EAR}
$$

* **`FaceLossSmoother` (`filters.py`):** se il pilota si china per un istante fuori dall'inquadratura o si passa una mano davanti al viso:
  1. Per i primi **`HOLD_S = 0.15` secondi** mantiene congelata l'ultima posa 6DoF valida (mascherando i dropout di 1–5 frame senza alcuno scossone).
  2. Superati i 150 ms senza volto, riporta dolcemente tutti i 6 assi verso `(0, 0, 0, 0, 0, 0)` nell'arco di `return_duration_s` (default `1.0 s`) moltiplicando l'ultima posa per un polinomio **smoothstep cubico di Hermite** ($C^1$ sia all'inizio che all'arrivo a zero):

$$
\alpha(t) = \mathrm{clamp}\!\left(1 - \frac{t - T_{\text{hold}}}{T_{\text{return}}},\; 0,\; 1\right), \qquad \gamma(\alpha) = 3\alpha^2 - 2\alpha^3 = \alpha^2(3 - 2\alpha)
$$

### 6.4 Architettura delle Inversioni Pre-Fusione e Migrazione Profili Legacy

Nelle prime architetture di head+eye tracking, un singolo flag `curves.yaw.invert` applicato **dopo** la curva finale invertiva contemporaneamente sia la testa che gli occhi. Questo fallisce nella pratica per due ragioni:
1. **Conflitti di convenzione fisica/ottica:** a seconda di `flip_horizontal`, del montaggio capovolto della camera o delle convenzioni del singolo simulatore (es. FreeTrack vs OpenTrack UDP), la testa può avere il verso corretto mentre il solo vettore oculare risulta invertito (o viceversa).
2. **Coerenza geometrica della curva non-lineare dispari:** applicando i segni **prima** della fusione (`PoseFusionPipeline.process`, righe 199–217):

$$
h_i^{\pm} = (-1)^{\text{curves}[i].\text{invert}} \, \hat{h}_i \quad (i \in \{0..5\})
$$

$$
e_{\psi}^{\pm} = (-1)^{s_{\psi}} \, \mathrm{clamp}(\tilde{\psi}_e, \pm \psi_{e,\max}), \qquad e_{\theta}^{\pm} = (-1)^{s_{\theta}} \, \mathrm{clamp}(\tilde{\theta}_e, \pm \theta_{e,\max})
$$

$$
u_{\psi} = h_{\psi}^{\pm} + w_{\psi}\, e_{\psi}^{\pm}, \qquad u_{\theta} = h_{\theta}^{\pm} + w_{\theta}\, e_{\theta}^{\pm}
$$

i due contributi sommati in `fused_pre_curve` ($`u_i`$) sono **già concordi con il sistema di coordinate di uscita**. A quel punto la curva di risposta `AxisResponseCurve.apply(fused_pre[i], curves[i], apply_invert=False)` (con `REFERENCE_SPAN = 25.0` e clamp di sicurezza `norm <= 4.0`):

$$
y_i = \mathrm{clamp}\!\left(\mathrm{sgn}(\tilde{u}_i) \cdot 25.0 \cdot \left(\min\!\left(\frac{|\tilde{u}_i|}{25.0},\, 4.0\right)\right)^{\text{exponent}} \cdot \text{gain},\; -y_{\max},\; +y_{\max}\right)
$$

è una funzione strettamente dispari ($C(-u) = -C(u)$) dove il punto mobile giallo sull'editor Canvas della Web UI (`fused_input` su X, `output` su Y) giace sempre esattamente sul quadrante reale visto nel simulatore!

**Retrocompatibilità JSON (`TrackerConfig._migrate_legacy_eye_inversion`):** un `@model_validator(mode="before")` in `config.py` intercetta automaticamente i profili JSON salvati con versioni precedenti prive delle chiavi `eye_invert_yaw` / `eye_invert_pitch`, copiando in esse il valore di `curves.yaw.invert` e `curves.pitch.invert` in modo da non alterare il comportamento dei profili già tarati dall'utente.

---

## 7. Motore di Upsampling a 240 Hz & Timer Kernel di Windows (`interpolator.py`, `engine.py`)

### 7.1 Diagnosi del *Sample-and-Hold* nei Simulatori ad Alto Refresh Rate

Una webcam comune consegna frame ogni $16.67\text{ ms}$ (60 FPS) o addirittura ogni $33.33\text{ ms}$ (30 FPS se l'`auto_exposure` allunga il tempo di posa in una stanza poco illuminata). Al contrario, il motore grafico del simulatore renderizza la visuale cockpit a **120, 144, 165 o 240 FPS** (un frame ogni $4.17\text{--}8.33\text{ ms}$).

Se il tracker invia pacchetti solo all'arrivo di un frame webcam (*sample-and-hold*, modalità `off`), la telecamera virtuale rimane inchiodata sulla stessa angolazione per 4–8 frame consecutivi del monitor e poi compie uno **scalino discreto** (es. $1.8^\circ$ di colpo durante una rotazione rapida). L'occhio umano percepisce questa scalettatura temporale come **sdoppiamento e micro-scatti dei montanti del parabrezza** (*judder*), anche se il gioco gira a 200 FPS fissi.

`MotionInterpolator` (`interpolator.py`) risolve il problema disaccoppiando l'arrivo dei campioni `push_target(pose, sample_ts, arrival_ts)` dal campionamento ad alta frequenza `step(now_ts)` eseguito a **240 Hz**.

### 7.2 Modalità `spring`: Oscillatore Criticamente Smorzato Analitico (`SmoothCD`) + Micro-Predizione

La modalità predefinita `spring` modella ciascuno dei 6 assi come un sistema massa-molla-smorzatore del secondo ordine **criticamente smorzato** ($\zeta = 1$), che insegue il target a latenza di buffer zero senza mai oscillare (zero overshoot su gradino):

$$
\ddot{x}(t) + 2\omega\,\dot{x}(t) + \omega^2\big(x(t) - x_{\text{target}}\big) = 0
$$

#### Soluzione Chiusa Esatta (Incondizionatamente Stabile)
Invece di integrare l'ODE con Eulero esplicito (che divergerebbe se uno spike del sistema operativo dilatasse un singolo passo $\Delta t$), `MotionInterpolator.step` applica la **soluzione analitica esatta in forma chiusa** per passo $`\Delta t = t_{n} - t_{n-1}`$:

$$
d_0 = x_n - x_{\text{target}}, \qquad c = (v_n + \omega\, d_0)\,\Delta t, \qquad E = e^{-\omega \Delta t}
$$

$$
v_{n+1} = (v_n - \omega\, c)\, E
$$

$$
x_{n+1} = x_{\text{target}} + (d_0 + c)\, E
$$

Questa formulazione è **incondizionatamente stabile per qualsiasi $`\Delta t > 0`$** (clamping prudenziale $\Delta t \in [10^{-5}, 0.05]\text{ s}$) e richiede un'unica chiamata a `math.exp(-omega * dt)` condivisa da tutti e 6 gli assi.

#### Adattamento Automatico di $`\tau_{\text{eff}}`$ contro l'Effetto *Stop-and-Go*
Cosa accade se l'utente imposta `smooth_time_ms = 15 ms`, ma l'auto-exposure della webcam abbassa la frequenza reale a 25 FPS ($`\Delta t_{\text{cam}} = 40\text{ ms}`$)? Con una molla troppo rigida ($`\tau \ll \Delta t_{\text{cam}}`$), la posizione raggiungerebbe il 99% del target nei primi 15 ms e poi **resterebbe ferma per i restanti 25 ms** in attesa del frame successivo, ricreando una pulsazione *stop-and-go* a 25 Hz!

Per impedirlo matematicamente, `push_target` traccia la cadenza reale della webcam con uno stimatore IIR esponenziale:

$$
\Delta t_{\text{cam}} \leftarrow 0.8\,\Delta t_{\text{cam}} + 0.2\,\mathrm{clamp}(\Delta t_s,\, 0.004,\, 0.100)
$$

e `step` impone un limite inferiore dinamico alla costante di tempo efficace:

$$
\tau_{\text{eff}} = \max\!\left(\frac{T_{\mathrm{smooth}}}{1000},\; 1.15\,\Delta t_{\text{cam}}\right), \qquad \omega = \frac{2}{\tau_{\text{eff}}}
$$

Il fattore `1.15 * cam_dt` assicura che la traiettoria di raccordo mantenga velocità residua positiva fino all'istante esatto di arrivo del frame successivo, producendo un moto fluido e continuo anche su webcam economiche a 25–30 FPS.

#### Micro-Predizione Cinematica con Decadimento Esponenziale
Per compensare il lieve ritardo di fase intrinseco dello smorzatore, `push_target` stima la velocità di ciascun asse con deadband anti-rumore a riposo ($`|\dot{x}_{\text{raw}}| < 0.15 \implies 0`$) e filtro IIR ($`\hat{v}_i \leftarrow 0.55\,\dot{x}_{\text{raw}} + 0.45\,\hat{v}_i`$). Ad ogni tick a 240 Hz, detta $`\text{age} = t_{\text{now}} - t_{\text{arrival}} \ge 0`$ l'età dell'ultimo frame ricevuto, il target viene proiettato in avanti con un orizzonte `prediction_ms` (default `4.0 ms`) che **decade esponenzialmente a zero** se non arrivano nuovi frame:

$$
\text{lead}(\text{age}) = \begin{cases} T_{\text{pred}} \cdot \exp\!\left(-\dfrac{\text{age}}{\max(\Delta t_{\text{cam}},\, 0.012)}\right) & \text{se } \text{age} < 2\,\Delta t_{\text{cam}} \\[8pt] 0 & \text{altrimenti} \end{cases}
$$

$$
x_{\text{target}, i} = x_{\text{latest}, i} + \mathrm{clamp}\big(\hat{v}_i \cdot \text{lead}(\text{age}),\; -12.0,\; +12.0\big)
$$

Se il pilota si ferma di colpo o la camera perde un frame, l'esponenziale estingue dolcemente la predizione entro $`2\,\Delta t_{\text{cam}}`$, evitando qualsiasi deriva non limitata.

### 7.3 Modalità `hermite`: Polinomi Cubici Monotoni a Overshoot Zero

Per chi preferisce un'interpolazione esatta punto-punto (stile replay cinematografico) accettando **+1 intervallo di frame camera ($`\Delta t_{\text{cam}}`$) di latenza strutturale**, la modalità `hermite` costruisce sull'intervallo normalizzato $`u = \mathrm{clamp}\!\big((t_{\text{now}} - t_{t_{\mathrm{seg}}}) / \Delta t_{\text{cam}},\, 0,\, 1\big)`$ la spline cubica tra $`p_0 = x_{k-1}`$ e $`p_1 = x_k`$:

$$
p(u) = (2u^3 - 3u^2 + 1)p_0 + (u^3 - 2u^2 + u)m_0 + (-2u^3 + 3u^2)p_1 + (u^3 - u^2)m_1
$$

Una spline di Catmull-Rom classica oscilla (*ringing*) quando la testa si arresta bruscamente ($`\Delta = p_1 - p_0 = 0`$ ma $`m_0 \neq 0`$). La funzione `_clamp_monotone_tangent(cand, delta)` applica una variante del **vincolo di monotonia di Fritsch-Carlson**:
* Se $\Delta = 0$ oppure $\text{cand} \cdot \Delta \le 0$ (inversione di direzione), pone la tangente esattamente a **`0.0`**.
* Altrimenti limita l'ampiezza a $`|m| \le 2.5\,|\Delta|`$ (ben dentro il cerchio sufficiente di monotonia $|m| \le 3|\Delta|$), garantendo **overshoot matematicamente nullo** su ogni segmento.

| Modalità | Latenza Aggiuntiva | Overshoot | Comportamento a FPS Variabili | Caso d'Uso Ideale |
| :--- | :---: | :---: | :--- | :--- |
| **`spring` (Default)** | **~0 ms** (compensata da `prediction_ms`) | Assente ($\zeta = 1$, predizione clampata) | Auto-adattivo ($`\tau_{\text{eff}} \ge 1.15\,\Delta t_{\text{cam}}`$) | Gare competitive GT / Formula / Rally |
| **`hermite`** | $`+1\,\Delta t_{\text{cam}}`$ (16–33 ms) | **Matematicamente 0** (tangenti monotone) | Esatto sui nodi campionati | Guida rilassata / Truck Sim / Streaming |
| **`off`** | 0 ms | 0 | Scalini *sample-and-hold* | Debug grezzo o filtro esterno OpenTrack |

### 7.4 Sfida Windows 11 Scheduler / EcoQoS & `_HighResPeriodicTimer`

Su Windows 10/11, un semplice ciclo Python basato su `time.sleep(1 / 240)` (`4.16 ms`) fallisce clamorosamente non appena si lancia un simulatore DirectX 11/12 a schermo intero:
1. Il quanto predefinito del timer di sistema Windows è **15.625 ms (64 Hz)**. Inoltre, da Windows 10 2004 e Windows 11, le chiamate a `timeBeginPeriod(1)` effettuate da un altro processo non accelerano più globalmente `Sleep()` per i processi in background.
2. Lo scheduler **Windowing / EcoQoS di Windows 11** declassa i processi privi di finestra in primo piano (*background throttling*), trasformando `time.sleep(0.004)` in pause di 15.6–31.2 ms.

SimSight supera entrambi gli ostacoli in `engine.py` combinando tre tecniche di programmazione di sistema Win32:
1. **Elevazione della Classe di Priorità (`_elevate_process_priority`):** all'avvio invoca `kernel32.SetPriorityClass(GetCurrentProcess(), 0x00008000)` (`ABOVE_NORMAL_PRIORITY_CLASS`). Questo impedisce allo scheduler di Windows 11 di applicare il throttling EcoQoS al tracker mentre il simulatore satura i core in foreground, senza tuttavia usare `HIGH_PRIORITY_CLASS` o `REALTIME` (che rischierebbero di affamare i thread audio o di rendering del gioco).
2. **Waitable Timer Kernel ad Alta Risoluzione (`_HighResPeriodicTimer`):** istanzia direttamente nel kernel NT un oggetto timer ad alta precisione (introdotto da Windows 10 RS4+):
   ```python
   handle = kernel32.CreateWaitableTimerExW(
       None, None,
       0x00000002,  # CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
       0x1F0003,    # TIMER_ALL_ACCESS
   )
   ```
   Ad ogni ciclo, `sleep_until(remaining_s)` programma una scadenza relativa espressa in **unità di 100 nanosecondi** (negativa = relativa all'istante corrente):
   ```python
   due = ctypes.c_longlong(-max(1, int(remaining_s * 10_000_000)))
   SetWaitableTimer(handle, ctypes.byref(due), 0, None, None, False)
   WaitForSingleObject(handle, 50)
   ```
   Questo meccanismo sospende il thread nel kernel a **0% busy-wait CPU** e lo risveglia con risoluzione sub-millisecondo (~0.5 ms), includendo un fallback automatico a `winmm.timeBeginPeriod(1)` + `time.sleep` per eventuali build legacy di Windows.
3. **Phase-Locked Deadline Loop (`_output_loop`):** invece di sommare `now + period` (che accumulerebbe il drift di esecuzione ad ogni iterazione abbassando 240 Hz a ~215 Hz), la scadenza avanza in aggancio di fase rigido: `next_deadline += period`, dormendo solo se `remaining > 0.0002` (200 µs) e riallineando `next_deadline = now` solo in caso di stallo anomalo $`> 2 \cdot \text{period}`$. Il risultato misurato in produzione su Windows 11 sotto carico DirectX è **239.9 – 240.0 Hz stabili**.

---

## 8. Protocolli di Uscita Zero-Allocation & Input Win32 (`outputs.py`, `hotkeys.py`)

### 8.1 UDP OpenTrack vs Memoria Condivisa FreeTrack 2.0 Zero-Allocation

A 240 Hz il metodo `OutputDispatcher.send_pose` viene eseguito **864.000 volte all'ora**. Ridurre a zero le allocazioni dinamiche sul garbage collector generazionale di CPython è essenziale per evitare micro-pause GC.

| Caratteristica | `OpenTrackUdpSender` | `FreeTrackSharedMemorySender` |
| :--- | :--- | :--- |
| **Meccanismo IPC** | Socket UDP IPv4 (`AF_INET`, `SOCK_DGRAM`, `setblocking(False)`) | Windows Named Shared Memory (`mmap.mmap(-1, 92, tagname="FT_SharedMem")`) |
| **Target predefinito** | `127.0.0.1:4242` (Input `"UDP over network"` di OpenTrack) | Lettura diretta in-process da simulatori compatibili FreeTrack 2.0 |
| **Layout Binario** | `struct.Struct("<6d")` precompilato: **48 byte** (6 `float64` IEEE-754 little-endian) | `FreeTrackData(ctypes.Structure)`: **92 byte** (`uint32 DataID`, `2x int32`, `20x float32`) |
| **Unità di Misura** | Traslazione in **centimetri** (`x_cm, y_cm, z_cm`), Rotazione in **gradi** (`yaw, pitch, roll`) | Traslazione in **millimetri** (`cm * 10.0`), Rotazione in **radianti** (`math.radians(deg)`) |
| **Strategia Zero-GC / Anti-Cheat** | Nessun hook nel processo del gioco (**100% Anti-Cheat Safe** per EAC / iRacing); `BlockingIOError` ignorato senza attesa | Istanza `self._data = FreeTrackData()` pre-allocata una sola volta in `__init__`, mutata *in-place* e copiata tramite **`shm.write(memoryview(self._data))`** (zero copie intermedie `bytes`) |

In `FreeTrackSharedMemorySender.send`, il contatore `DataID` avanza con wrap-around unsigned a 32 bit (`(self._data_id + 1) & 0xFFFFFFFF`), popolando sia i campi filtrati (`Yaw..Z`) sia i campi `RawYaw..RawZ` per massima compatibilità con i parser storici dei simulatori.

### 8.2 Polling Globale Win32 a 100 Hz: Tastiera & Volanti USB (`hotkeys.py`)

Quando un simulatore gira a schermo intero esclusivo e il browser è chiuso, le scorciatoie JavaScript non esistono più, e librerie Python di terze parti basate su `SetWindowsHookEx` (`WH_KEYBOARD_LL`) vengono spesso segnalate o bloccate dai sistemi Anti-Cheat (EasyAntiCheat, BattlEye) come potenziali keylogger, oltre a non leggere i pulsanti dei volanti DirectInput.

`HotkeyListener` (`hotkeys.py`) implementa un poller nativo `ctypes` a **100 Hz** (`_POLL_INTERVAL_S = 0.01`) leggero e non invasivo:
* **Tastiera (`KEY:<vk>`):** interroga `user32.GetAsyncKeyState(vk)` testando il bit più significativo (`state & 0x8000`).
* **Volanti, Pedaliere e Button-Box USB (`JOY:<joy_id>:<btn_idx>`):** interroga l'API multimediale Windows `winmm.joyGetPosEx(joy_id, ctypes.byref(info))` con flag `_JOY_RETURNBUTTONS = 0x0080` (fino a `_MAX_JOY_IDS = 16` periferiche e 32 pulsanti ciascuna).
  * **Compatibilità 64-bit (`JOYINFOEX`):** nella Win32 API C originale i campi di `JOYINFOEX` sono dichiarati `DWORD`. Su Python 64-bit o portabilità cross-platform, usare erroneamente `ctypes.c_ulong` o puntatori non fissati può corrompere l'allineamento; perciò `JOYINFOEX` è definita esplicitamente con **13 campi `ctypes.c_uint32` esatti (`sizeof == 52` byte)** e i risultati di ogni `joy_id` vengono memorizzati in `joy_cache` all'interno dello stesso tick per evitare syscall duplicate se entrambi i comandi (`recenter` e `pause`) risiedono sullo stesso volante.
* **Rising-Edge Detection & Debounce (250 ms):** un'azione scatta esclusivamente sul fronte di salita (`is_down and not was_down`) purché siano trascorsi almeno `_DEBOUNCE_S = 0.25` secondi dall'ultimo innesco (eliminando i rimbalzi meccanici dei microswitch sui volanti da corsa). All'avvio o al cambio binding, `_sync_prev_state_locked()` campiona lo stato corrente per evitare falsi trigger se un pulsante era già premuto.
* **Macchina di *Learn Mode* (`learn_next_binding`):**
  1. Acquisisce `_learn_lock` e imposta `_learning = True` (sospendendo temporaneamente le callback normali in `_poll_loop`).
  2. Fotografa una baseline di tutti i tasti validi `_LEARNABLE_VKS` (escludendo `_SKIPPED_LEARN_VKS`: click del mouse `1, 2, 4, 5, 6` — così il click sul bottone *"Assegna"* nella Web UI non viene catturato come hotkey! — e i modificatori generici `16, 17, 18` a favore dei codici specifici Left/Right `160..165`) e la maschera `dwButtons` di tutti i joystick collegati.
  3. Rileva il primo fronte di salita reale; per i pulsanti volante isola l'indice del bit meno significativo appena premuto (`newly_pressed = buttons & ~prev_buttons`) in $O(1)$ tramite l'identità bitwise two's-complement:
     ```python
     btn_idx = (newly_pressed & -newly_pressed).bit_length() - 1
     ```
  4. Nel blocco `finally`, risincronizza `_prev_down` prima di riabilitare `_learning = False`, così il tasto appena appreso non innesca subito una pausa o un ricentramento involontario mentre il dito lo sta ancora rilasciando.

---

## 9. Web UI Zero-Build & Guardiano Taratura (`server.py`, `web/`)

### 9.1 Scelta Zero-Build Vanilla JS + HTML5 Canvas e Offloading Asincrono

L'intera interfaccia utente (`src/tracker/web/index.html`, `app.js`, `styles.css`) è scritta in **Vanilla ES2022 + CSS Grid/Custom Properties + HTML5 Canvas 2D**, servita direttamente da FastAPI senza alcun passo di compilazione Node.js / Webpack / Vite:
* **Modificabilità immediata:** qualunque modifica a `app.js` o `styles.css` è attiva con un semplice `F5` nel browser.
* **Debouncing Configurazione (90 ms):** muovendo uno slider, `scheduleConfigSave()` aggiorna istantaneamente il grafico locale a 60 FPS e raggruppa le chiamate HTTP `PUT /api/config` con un timer di debounce di `90 ms`, evitando di inondare il server REST durante il trascinamento continuo.
* **Protezione dell'Event Loop Asyncio (`asyncio.to_thread`):** in `server.py`, i tre endpoint intrinsecamente bloccanti:
  * `GET /api/cameras` (probing hardware sequenziale DirectShow `0..4`),
  * `POST /api/calibration/5point/sample` (`time.sleep(duration_s)` durante la raccolta campioni iride),
  * `POST /api/hotkeys/learn` (attesa fino a 5.0 s della pressione fisica),
  vengono delegati al thread-pool tramite `await asyncio.to_thread(...)`, così il loop principale di Uvicorn continua a servire il WebSocket `/ws/telemetry` a **30 Hz costanti** senza mai congelarsi. (Questo è fondamentale proprio durante il Wizard 5 Punti!)

### 9.2 Parità Matematica Bit-Accurate Python $\leftrightarrow$ JavaScript

Per permettere all'editor visuale delle curve (`drawCurveCanvas` su `curveCanvas` 460×250) di rispondere a **0 ms di latenza di rete** mentre si trascinano gli slider di `gain`, `exponent`, `deadzone` e `max_output`, `app.js` replica con **identica formulazione matematica** le funzioni di `filters.py`:
* `softDeadzoneC1(val, dz, kneeRatio = 0.5)` $\equiv$ `filters.soft_deadzone(value, deadzone, knee_ratio=0.5)`
* `evalAxisCurve(val, cfg)` $\equiv$ `AxisResponseCurve.apply(value, cfg, apply_invert=False)` (stesso `REFERENCE_SPAN = 25.0`, stesso clamp `norm <= 4.0`).

Contemporaneamente, il pallino ambra live disegnato sopra la curva legge dalla telemetria WebSocket la coppia `(latestTelemetry.fused_input[axis], latestTelemetry.output[axis])` calcolata in Python, permettendo di verificare visivamente che punto reale del backend e curva renderizzata dal frontend coincidano al sub-pixel.

### 9.3 Macchina a Stati Asincrona del Wizard 5 Punti e Guardiano Rotazione Testa

L'errore umano più frequente durante la taratura dello sguardo consiste nel **ruotare istintivamente il collo verso gli angoli del monitor** invece di muovere soltanto le pupille: se la testa ruota verso il pallino, le iridi rimangono al centro delle orbite ($dx \approx 0, dy \approx 0$) e la regressione produce una matrice degenerata.

`start5PointWizard()` (`app.js`, righe 666–765) implementa una macchina a stati asincrona dotata di **Guardiano Attivo della Posa Testa** alimentato dal flusso WebSocket live (`latestTelemetry.raw_head`):

```mermaid
flowchart TD
    START(["Click Avvia Wizard (Fullscreen API)"]) --> BRIEF["Briefing Interattivo (waitForWizardBriefing)"]
    BRIEF -->|"Utente preme SPAZIO / INVIO / Bottone"| INIT["POST /api/calibration/5point/reset + POST /api/recenter"]
    BRIEF -->|"ESC / Annulla"| EXIT(["Chiusura Wizard & Exit Fullscreen"])
    INIT --> WAIT["Attesa Fissazione Punto i (1..5): contatore stableMs"]
    WAIT -->|"abs(raw_head.yaw) > 5.5 deg OR abs(raw_head.pitch) > 5.5 deg"| WARN["Allarme Testa Ruotata: stableMs = 0, Dot Rosso"]
    WARN -->|"Ancora oltre soglia"| WARN
    WARN -->|"abs(raw_head.yaw) <= 4.5 deg AND abs(raw_head.pitch) <= 4.5 deg (Isteresi 1.0 deg)"| WAIT
    WAIT -->|"Testa ferma per stableMs >= 900 ms"| SAMPLE["POST /api/calibration/5point/sample (0.6s mediana iridi) + Dot Verde"]
    SAMPLE -->|"Prossimo punto (i < 5)"| WAIT
    SAMPLE -->|"Tutti i 5 punti acquisiti"| FIT["POST /api/calibration/5point/finish (Fit Matrice Ridge 2x3)"]
    FIT --> EXIT
```

Dettagli implementativi notevoli:
1. **Schermata di Briefing Bloccante (`waitForWizardBriefing`):** entra in Fullscreen prima ancora di iniziare, così l'utente può appoggiare la nuca al poggiatesta del sedile e premere `SPAZIO` o `INVIO` quando è già perfettamente centrato, momento in cui vengono invocati in sequenza `/api/calibration/5point/reset` e `/api/recenter`.
2. **Isteresi Schmitt-Trigger ($5.5^\circ$ / $4.5^\circ$):** ad ogni step di `80 ms`, il guardiano controlla `Math.abs(raw_head.yaw)` e `Math.abs(raw_head.pitch)`. Se superano **`5.5°`**, entra in `headWarn = true`, azzera il timer di fissazione `stableMs = 0` e mostra l'allarme visivo sul pallino stesso (dove lo sguardo è già puntato!). Per evitare sfarfallii sulla soglia, lo sblocco richiede che entrambi gli angoli rientrino sotto **`4.5°`** (banda di isteresi di $1.0^\circ$), dopodiché l'utente deve mantenere la fissazione stabile per **900 ms continui** prima che parta il campionamento mediano sul backend (`duration_s: 0.6`).

---

## 10. Guida Rapida all'Estensione Futura del Codice

L'architettura modulare a interfacce esplicite consente di estendere SimSight senza effetti collaterali sugli altri sottosistemi:

### 10.1 Aggiungere un Nuovo Filtro o Stadio DSP
1. **Parametri & Validazione (`src/tracker/config.py`):** aggiungi i nuovi campi tipizzati con limiti `Field(default=..., ge=..., le=...)` in `FilterConfig` (ed eventualmente nei dizionari di `FILTER_PRESETS`). Pydantic gestirà retrocompatibilità e default in automatico sui profili JSON esistenti.
2. **Algoritmo Puro (`src/tracker/filters.py`):** implementa la classe stateful dotandola dei tre metodi standard `configure(...)`, `reset()` e `update(...)` / `filter(value, timestamp_s)`. Mantieni il modulo privo di dipendenze da I/O o threading per testarlo deterministicamente in isolamento.
3. **Cablaggio Pipeline (`src/tracker/fusion.py`):** istanzia il filtro in `PoseFusionPipeline.__init__`, propaga gli aggiornamenti live in `apply_config()`, azzera la memoria in `recenter_now()` e inseriscilo nel punto desiderato di `process()`.
4. **Controlli UI (`src/tracker/web/index.html` + `app.js`):** aggiungi lo slider HTML, sincronizzalo in `syncControlsFromConfig()` e collegalo con l'helper `bindNum(...)` o `bindBool(...)` in `bindEvents()`.

### 10.2 Aggiungere un Nuovo Protocollo d'Uscita (es. vJoy, TrackIR `NPClient`, SimConnect)
1. **Configurazione (`src/tracker/config.py`):** aggiungi il toggle booleano (ed eventuali parametri porta/device) in `OutputConfig`.
2. **Sender Zero-Allocation (`src/tracker/outputs.py`):** crea una nuova classe (es. `VJoySender` o `TrackIRSharedMemSender`) rispettando il contratto a tre metodi `set_enabled(bool)`, `send(x_cm, y_cm, z_cm, yaw_deg, pitch_deg, roll_deg)` e `close()`.
   * *Regola d'oro per i 240 Hz:* pre-alloca qualsiasi buffer `ctypes` o `struct.Struct` in `__init__` e non eseguire mai chiamate bloccanti dentro `send()`.
3. **Registrazione nel Dispatcher (`src/tracker/outputs.py`):** aggiungi l'istanza in `OutputDispatcher.__init__`, aggiornala in `apply_config()`, invocala in `send_pose()` e chiudila in `close()`. Il thread `output-240hz` inizierà automaticamente ad alimentarla a 240 Hz senza toccare `engine.py`.

### 10.3 Aggiungere un Nuovo Backend di Visione (es. ONNX Runtime DirectML / CUDA GPU o Sensore IR)
1. **Contratto Dati (`src/tracker/vision.py`):** tutta la pipeline a valle (`CalibrationManager`, `PoseFusionPipeline`, `TrackingEngine`) dipende **esclusivamente** dal dataclass `VisionResult`:
   * `face_detected: bool`
   * `R: Optional[np.ndarray]` (matrice di rotazione $3\times 3$ nello spazio camera: $+X$ destra, $+Y$ alto, $+Z$ verso la camera)
   * `t: Optional[np.ndarray]` (vettore traslazione $3\times 1$ in centimetri)
   * `iris_rx: float`, `iris_ry: float` (rapporti adimensionali normalizzati sulla larghezza palpebrale)
   * `ear: float` (Eye Aspect Ratio adimensionale)
   * `landmarks_norm: Optional[List[Tuple[float, float]]]` (usato solo da `draw_debug_overlay` quando la preview video è aperta).
2. **Implementazione Adapter:** scrivi una classe con la stessa firma `process_frame(frame_bgr: np.ndarray, timestamp_s: float) -> VisionResult` e `close() -> None` (ad esempio caricando un grafo ONNX su `DmlExecutionProvider` per GPU AMD/NVIDIA/Intel su Windows).
3. **Selezione Backend (`src/tracker/config.py` + `src/tracker/engine.py`):** aggiungi un campo `vision_backend: Literal["mediapipe_cpu", "onnx_dml"]` e istanzia il backend scelto in `TrackingEngine.start()`. Tutto il resto del sistema (autotaratura SVD, disaccoppiamento 3D, regressione 5 punti, filtri 1€ e upsampling a 240 Hz) continuerà a funzionare invariato.
