# SimSight — 6DoF Head + 2DoF Eye Tracker for Sim Racing

![Python 3.12 - 3.14](https://img.shields.io/badge/Python-3.12%20--%203.14-3776AB?style=for-the-badge&logo=python&logoColor=white)
![Platform Windows 10/11](https://img.shields.io/badge/Platform-Windows%2010%2F11%20(DirectShow%20%2F%20Win32)-0078D6?style=for-the-badge&logo=windows&logoColor=white)
![Output 240 Hz SmoothCD](https://img.shields.io/badge/Output-240%20Hz%20SmoothCD%20%7C%20OpenTrack%20UDP%20%26%20FreeTrack%20SHM-10B981?style=for-the-badge)
![UI FastAPI + Uvicorn](https://img.shields.io/badge/UI-FastAPI%20%2B%20Uvicorn%20Zero--Overhead-009688?style=for-the-badge&logo=fastapi&logoColor=white)
![Made in Italy](https://img.shields.io/badge/Origin-Made%20in%20Italy%20%F0%9F%87%AE%F0%9F%87%B9-008C45?style=for-the-badge)

> **🇮🇹 / 🇬🇧 Italian Open-Source Engineering for Sim Racing**
>
> **SimSight** is an **Italian open-source project**, conceived and engineered in Italy for Sim Racing enthusiasts who want smooth, accurate, and ultra-lightweight combined **6DoF Head + 2DoF Eye** tracking using nothing more than a standard USB webcam.
>
> **SimSight** è un **progetto open-source italiano**, ideato e ingegnerizzato in Italia per gli appassionati di Sim Racing che desiderano un tracciamento combinato **Testa (6DoF) + Sguardo (2DoF)** fluido, preciso e leggerissimo utilizzando una semplice webcam USB.

<p align="center">
  <strong><a href="#english-documentation">🇬🇧 English Documentation</a></strong> &nbsp;|&nbsp; <strong><a href="#documentazione-completa-in-italiano">🇮🇹 Documentazione Completa in Italiano</a></strong>
</p>

---

<a id="english-documentation"></a>

## 🇬🇧 Full English Documentation

### About the Project (Italian Sim-Racing Engineering)

Born in Italy inside the sim-racing community, **SimSight** was built around a **"zero-compromise"** engineering philosophy: delivering hardware-tracker-grade smoothness and sub-5 ms vision latency without requiring proprietary IR hardware, heavy background overlays, or complex configuration files.

Unlike general-purpose face trackers that stutter on 120–240 Hz gaming monitors or waste GPU/CPU cycles rendering an always-on preview window during a race, SimSight decouples high-speed computer vision, mathematical filtering, 240 Hz motion upsampling, and an on-demand Web UI—giving you cockpit-ready precision with **0% UI overhead while on track**.

---

### Why SimSight? (Key Highlights)

- **240 Hz High-Rate Motion Upsampling (`SmoothCD` & `Hermite`)**
  Eliminates the "staircase" (*sample-and-hold*) judder between 30–60 FPS webcams and 120–240 Hz gaming monitors. SimSight drives a dedicated 240 Hz output thread using an analytical critically damped 2nd-order spring (`SmoothCD`, zero frame-buffering delay) or monotone cubic Hermite interpolation, scheduled via a native Windows High-Resolution Waitable Timer (`CreateWaitableTimerExW`) with elevated process priority.

- **Zero-Overhead On-Demand Web UI (`FastAPI` + `Uvicorn`)**
  Configure camera exposure, 1€ filter presets, 6-axis response curves, and calibrations in your browser—then simply **close the browser tab before going on track**. The MJPEG video stream and 30 Hz WebSocket telemetry shut down immediately (`0%` video encoding CPU, `0 MB` extra VRAM), preventing any conflict with Exclusive Fullscreen or Triple Screen setups.

- **Sim-Rig Smartphone / Tablet Dashboard (`--lan`)**
  Just like *SimHub*, launching SimSight with `--lan` exposes the Web UI over your local network (`0.0.0.0:8420`). Mount your phone or tablet on your rig to tweak filter responsiveness, inspect live axes, or hit *Recenter* mid-session without ever pressing `Alt+Tab` out of your simulator.

- **6DoF Skull Pose + Roll-Invariant Iris Gaze + Blink Gate**
  Powered by MediaPipe Face Landmarker C++/XNNPACK (478 3D landmarks + iris centers), SimSight computes a rigid skull-pose matrix immune to jaw/mouth movements (speaking on Discord or radio will never jitter the camera). Eye gaze uses roll-invariant iris projection, a $C^1$-continuous radial anti-nausea deadzone around the center HUD, and an automatic **150 ms Blink Gate** (`blink_hold_ms = 150`) that freezes gaze angles during natural blinks.

- **Independent Head (6-Axis) & Eye (2-Axis) Inversion**
  Features **8 independent inversion switches** (X, Y, Z, Yaw, Pitch, Roll for head + Yaw, Pitch for eye gaze) applied *pre-fusion* so you can adapt SimSight to any simulator's camera coordinate conventions in seconds without recalibrating.

- **1.5s Startup Auto-Calibration, 3D Cross-Axis Decoupling ($`R_0^T R`$) & Guided 5-Point Eye Wizard**
  Every launch performs a 1.5-second neutral alignment that computes the 3D decoupling matrix $`R_0^T R`$, eliminating parasitic Roll/Pitch cross-coupling even when your webcam is mounted tilted above a monitor or behind a steering wheel base. The fullscreen **5-Point Eye Calibration Wizard** adds a pre-start briefing, on-dot gaze prompts, and a live **"Head-Stillness" guard (±5.5°)** that pauses sampling if you accidentally turn your head.

- **Native Global Keyboard & USB Steering Wheel Bindings**
  A native Win32 polling listener (`user32` `GetAsyncKeyState` + `winmm` `joyGetPosEx`) runs at 100 Hz with a **"Learn Button"** mode directly in the Web UI. Bind *Recenter* (default `F12`) and *Pause* (default `F9`) to any keyboard key or physical USB steering wheel / button-box button—and they keep working reliably even with the browser closed.

---

### Supported Racing Simulators

SimSight works with every simulator supporting **OpenTrack / FreeTrack 2.0 / TrackIR-compatible** head tracking on Windows:

- **Assetto Corsa Competizione (ACC)**
- **Assetto Corsa** (Content Manager / CSP)
- **iRacing**
- **Le Mans Ultimate (LMU)**
- **Automobilista 2 (AMS2)**
- **rFactor 2**
- **Euro Truck Simulator 2 (ETS2) & American Truck Simulator (ATS)**
- **BeamNG.drive**
- **EA Sports F1 Series**
- **DiRT Rally 2.0 & EA Sports WRC**

---

### Requirements & Installation

#### System Requirements
- **OS:** Windows 10 or Windows 11 (64-bit, DirectShow / Win32 APIs)
- **Python:** `3.12` – `3.14` (installed and added to `PATH`)
- **Webcam:** Any USB webcam (60 FPS MJPG at `640x480` recommended, ideally with *Auto-Exposure* disabled for locked frame pacing)

#### Method A — One-Click Setup & Launch (Recommended)
1. Clone or download the repository to a local folder.
2. Double-click **`setup.bat`** (or run it from a terminal) to automatically create `.venv` and install all dependencies.
3. Launch SimSight anytime by double-clicking **`run.bat`**.

#### Method B — Manual Installation
```bat
python -m venv .venv
.venv\Scripts\activate
python -m pip install --upgrade pip
pip install -e ".[dev]"
```

> **Note on MediaPipe Model:** The `models/face_landmarker.task` file is downloaded automatically on first startup if not already present in the `models/` directory.

---

### Usage & CLI Options

You can start SimSight via `run.bat`, via the installed `simsight` script (with `.venv` activated), or with `python -m tracker.main`. Any flags passed to `run.bat` are forwarded directly to the application:

| Command / Flag | Default | Description |
| :--- | :--- | :--- |
| `run.bat` | `127.0.0.1:8420` | Starts the tracking engine and automatically opens the Web UI in your default browser. |
| `run.bat --lan` | `0.0.0.0:8420` | Exposes the Web UI on your local network and prints your LAN IP so a smartphone or tablet on the rig can connect. |
| `run.bat --no-browser` | *Disabled* | Runs headlessly in the background without opening a browser tab automatically. |
| `--host <ADDR>` | `127.0.0.1` | Custom bind IP address (overridden to `0.0.0.0` when `--lan` is set). |
| `--port <PORT>` | `8420` | Custom HTTP / WebSocket port for the FastAPI Web UI. |

---

### Simulator Connection Guide

#### Option 1 — OpenTrack UDP Bridge (Recommended & Anti-Cheat Safe)
Using OpenTrack as the local bridge is the safest and most compatible method across all online racing sims (including *iRacing* and *ACC*):

1. Open **OpenTrack** and set **Input** to **`UDP over network`** on port **`4242`** (SimSight's default UDP target).
2. Set **Filter** to **`None`** — SimSight already applies its low-latency One-Euro filter and 240 Hz `SmoothCD` upsampling internally, so adding an extra OpenTrack filter only introduces lag.
3. Set **Output** to **`freetrack 2.0 Enhanced`**, click **Start** in OpenTrack, and then launch your simulator.

#### Option 2 — Direct FreeTrack 2.0 Shared Memory (`FT_SharedMem`)
For offline simulators or titles that natively read FreeTrack shared memory without restrictive kernel anti-cheat checks, you can bypass OpenTrack completely:
- Open the SimSight Web UI, go to the **6-Axis Curves & Output** tab, and enable **`FreeTrack 2.0 Shared Memory`** with one click (writes directly to the `FT_SharedMem` Windows memory mapping at 240 Hz).

---

### Calibration Best Practices

Understanding the difference between SimSight's two calibration stages guarantees rock-solid tracking:

1. **Startup Auto-Calibration (1.5s) — *Head AND Eyes Neutral***
   - Triggered automatically when SimSight starts (and whenever you press **Recenter**).
   - Look naturally straight ahead at the center of your monitor with **both your head and your eyes completely still** for ~1.5 seconds until you hear the confirmation tone.
   - This locks your 3D neutral skull frame $`R_0`$ (eliminating camera-tilt cross-talk) and sets your baseline iris center.

2. **5-Point Gaze Wizard — *Head LOCKED Still, Move ONLY Your Pupils***
   - Launch the fullscreen wizard from the Web UI to map how your iris motion scales to screen Yaw/Pitch angles.
   - Read the pre-start briefing, then keep your **head and nose pointed straight at the center of the monitor**. Move **ONLY your eyes** to fixate on each glowing target dot as it moves across the 5 points.
   - If your head rotates beyond **±5.5°**, the live *Head-Stillness* guard immediately pauses capture and warns you to recenter your nose before continuing.

3. **Disable Webcam `Auto-Exposure` for 60 FPS Lock**
   - In the **Camera** tab of the Web UI, keep **`Auto-Exposure` disabled** and tune **`Exposure`** (e.g. `-6` to `-4`) with decent ambient/monitor lighting. Webcams with Auto-Exposure enabled often silently drop from 60 FPS down to 15–30 FPS and introduce severe motion blur in dim sim-racing rooms.

---

### Project Structure & Developer Documentation

```text
Head-eye tracker/
├── docs/
│   └── ARCHITECTURE.md        # Deep-dive into threads, math, filters & protocols
├── models/                    # Auto-downloaded face_landmarker.task model
├── profiles/                  # Saved JSON rig/sim profiles & active selection
├── src/tracker/
│   ├── main.py                # CLI entrypoint & Uvicorn launcher
│   ├── engine.py              # Multi-thread coordinator & 240 Hz Waitable Timer loop
│   ├── camera.py              # Async DirectShow MJPG webcam capture
│   ├── vision.py              # MediaPipe FaceLandmarker + iris/EAR extraction
│   ├── fusion.py              # 6DoF head + 2DoF gaze fusion pipeline
│   ├── filters.py             # One-Euro filter, C¹ deadzone, Blink Gate, curves
│   ├── calibration.py         # 1.5s startup calibration, R₀ᵀR decoupling & 5-pt solver
│   ├── interpolator.py        # 240 Hz SmoothCD spring & Hermite motion upsampler
│   ├── outputs.py             # OpenTrack UDP (4242) & FreeTrack SHM (FT_SharedMem)
│   ├── hotkeys.py             # Win32 user32 + winmm 100 Hz keyboard/wheel listener
│   ├── config.py              # Pydantic schemas, filter presets & atomic profiles
│   ├── server.py              # FastAPI + WebSocket + on-demand MJPEG Web UI
│   └── web/                   # Zero-dependency HTML/CSS/JS cockpit dashboard
├── tests/                     # Automated unit & integration test suite
├── pyproject.toml             # Package metadata & dependencies
├── run.bat                    # One-click Windows launcher
└── setup.bat                  # One-click .venv environment installer
```

Run the test suite with:
```bat
.\.venv\Scripts\pytest.exe -v
```

For a complete technical deep dive into thread architecture, quaternion/rotation math, One-Euro tuning, and `SmoothCD` interpolation, see **[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)**.

---

<a id="documentazione-completa-in-italiano"></a>

## 🇮🇹 Documentazione Completa in Italiano

### Il Progetto (Ingegneria Italiana per il Sim Racing)

Nato in Italia all'interno della community dei simulatori di guida, **SimSight** è stato progettato con una filosofia **"senza compromessi"**: offrire la fluidità di un tracker hardware dedicato e una latenza di visione inferiore a 5 ms senza richiedere sensori infrarossi proprietari, pesanti overlay in background o complessi file di configurazione.

A differenza dei tracker generici che scattano sui monitor gaming da 120–240 Hz o sprecano cicli CPU/GPU renderizzando anteprime video sempre attive mentre sei in pista, SimSight separa in modo netto acquisizione video, filtraggio matematico, ricampionamento del movimento a 240 Hz e interfaccia Web on-demand: il risultato è una precisione da postazione professionale con **0% di carico UI durante la gara**.

---

### Perché SimSight? (Caratteristiche Principali)

- **Ricampionamento del Movimento a 240 Hz (`SmoothCD` & `Hermite`)**
  Elimina l'effetto "scalino" (*sample-and-hold*) tra webcam a 30–60 FPS e monitor gaming a 120–240 Hz. SimSight esegue un thread di output dedicato a 240 Hz basato su una molla analitica del 2° ordine criticamente smorzata (`SmoothCD`, zero ritardo da buffer) oppure su interpolazione cubica monotona di Hermite, temporizzato tramite Windows High-Resolution Waitable Timer (`CreateWaitableTimerExW`) con priorità di processo elevata.

- **Web UI On-Demand a Zero Overhead (`FastAPI` + `Uvicorn`)**
  Regola esposizione webcam, preset del filtro 1€, curve su 6 assi e tarature comodamente dal browser, poi **chiudi la scheda prima di scendere in pista**. Lo stream video MJPEG e il push WebSocket a 30 Hz si spengono immediatamente (`0%` CPU video e `0 MB` VRAM aggiuntiva), evitando qualsiasi conflitto con modalità Fullscreen Esclusivo o configurazioni Triple Screen.

- **Dashboard Smartphone / Tablet per il Sim-Rig (`--lan`)**
  Proprio come *SimHub*, avviando SimSight con `--lan` l'interfaccia Web viene esposta sulla rete locale (`0.0.0.0:8420`). Puoi aprire la dashboard dal telefono o tablet montato sul cockpit per ritoccare curve, filtri o premere *Ricentra* in tempo reale senza mai dover fare `Alt+Tab` dal simulatore.

- **Posa Rigida Cranio 6DoF + Sguardo Iride Invariante al Roll + Blink Gate**
  Basato su MediaPipe Face Landmarker C++/XNNPACK (478 landmark 3D + centri iride), SimSight calcola una matrice rigida del cranio immune ai movimenti della bocca (parlare su Discord o in radio non genera vibrazioni della visuale). Il tracciamento dello sguardo utilizza una proiezione dell'iride invariante al rollio della testa, una deadzone radiale continua $C^1$ anti-nausea sulla zona centrale dell'HUD e un **Blink Gate automatico di 150 ms** (`blink_hold_ms = 150`) che blocca gli angoli oculari durante il battito delle ciglia.

- **Inversione Indipendente Testa (6 Assi) e Occhi (2 Assi)**
  Dispone di **8 interruttori di inversione indipendenti** (X, Y, Z, Yaw, Pitch, Roll per la testa + Yaw, Pitch per lo sguardo) applicati *prima della fusione*, permettendo di adattarsi alle convenzioni di qualsiasi simulatore in pochi clic e senza dover rifare la calibrazione.

- **Autotaratura Startup 1.5s, Disaccoppiamento 3D ($`R_0^T R`$) & Wizard Guidato a 5 Punti**
  Ad ogni avvio viene eseguita una taratura neutra automatica di 1,5 secondi che calcola la matrice di disaccoppiamento 3D $`R_0^T R`$, eliminando Roll e Pitch parassiti anche quando la webcam è montata inclinata sopra il monitor o dietro il corpo motore del volante. Il **Wizard di Calibrazione Occhi a 5 Punti** a schermo intero include un briefing pre-partenza, istruzioni dirette sul pallino e un guardiano live **"Head-Stillness" (±5.5°)** che mette in pausa l'acquisizione se ruoti involontariamente la testa.

- **Scorciatoie Globali Native su Tastiera & Volante USB**
  Un listener nativo Win32 (`user32` `GetAsyncKeyState` + `winmm` `joyGetPosEx`) interroga tastiera e periferiche USB a 100 Hz con modalità **"Learn Button"** integrata nella Web UI. Puoi associare *Ricentra* (predefinito `F12`) e *Pausa* (predefinito `F9`) a qualsiasi tasto o pulsante fisico del volante/button-box, continuando a funzionare perfettamente anche a browser chiuso.

---

### Simulatori Supportati

SimSight è compatibile con tutti i simulatori Windows che supportano protocolli **OpenTrack / FreeTrack 2.0 / TrackIR**:

- **Assetto Corsa Competizione (ACC)**
- **Assetto Corsa** (Content Manager / CSP)
- **iRacing**
- **Le Mans Ultimate (LMU)**
- **Automobilista 2 (AMS2)**
- **rFactor 2**
- **Euro Truck Simulator 2 (ETS2) & American Truck Simulator (ATS)**
- **BeamNG.drive**
- **Serie EA Sports F1**
- **DiRT Rally 2.0 & EA Sports WRC**

---

### Requisiti e Installazione

#### Requisiti di Sistema
- **Sistema Operativo:** Windows 10 o Windows 11 (64-bit, API DirectShow / Win32)
- **Python:** `3.12` – `3.14` (installato e presente nel `PATH` di sistema)
- **Webcam:** qualsiasi webcam USB (consigliata 60 FPS in formato MJPG `640x480`, preferibilmente con *Auto-Esposizione* disattivata per mantenere il framerate stabile)

#### Metodo A — Installazione e Avvio One-Click (Consigliato)
1. Clona o scarica il repository in una cartella locale.
2. Fai doppio clic su **`setup.bat`** (oppure eseguilo da terminale) per creare automaticamente `.venv` e installare tutte le dipendenze.
3. Avvia SimSight in qualsiasi momento con un doppio clic su **`run.bat`**.

#### Metodo B — Installazione Manuale
```bat
python -m venv .venv
.venv\Scripts\activate
python -m pip install --upgrade pip
pip install -e ".[dev]"
```

> **Nota sul modello MediaPipe:** il file `models/face_landmarker.task` viene scaricato automaticamente al primo avvio se non è già presente nella cartella `models/`.

---

### Utilizzo e Opzioni CLI

Puoi avviare SimSight tramite `run.bat`, tramite il comando `simsight` (con `.venv` attivo) oppure con `python -m tracker.main`. Tutti i parametri passati a `run.bat` vengono inoltrati direttamente all'applicazione:

| Comando / Flag | Valore Predefinito | Descrizione |
| :--- | :--- | :--- |
| `run.bat` | `127.0.0.1:8420` | Avvia il motore di tracciamento e apre automaticamente la Web UI nel browser predefinito. |
| `run.bat --lan` | `0.0.0.0:8420` | Espone la Web UI sulla rete locale e stampa l'IP LAN per collegare smartphone o tablet montati sul rig. |
| `run.bat --no-browser` | *Disattivato* | Avvia il tracker in background silenzioso senza aprire automaticamente una scheda del browser. |
| `--host <INDIRIZZO>` | `127.0.0.1` | Indirizzo IP di bind personalizzato (sovrascritto a `0.0.0.0` quando si usa `--lan`). |
| `--port <PORTA>` | `8420` | Porta HTTP / WebSocket personalizzata per la Web UI FastAPI. |

---

### Guida al Collegamento con il Simulatore

#### Opzione 1 — Ponte UDP OpenTrack (Consigliata e Sicura per Anti-Cheat)
L'uso di OpenTrack come bridge locale è il metodo più affidabile e compatibile con tutti i simulatori online competitivi (inclusi *iRacing* e *ACC*):

1. Apri **OpenTrack** e imposta **Input = `UDP over network`** sulla porta **`4242`** (porta UDP predefinita di SimSight).
2. Imposta **Filter = `None`** — SimSight applica già internamente il filtro 1€ a bassa latenza e il ricampionamento `SmoothCD` a 240 Hz; aggiungere un secondo filtro in OpenTrack introdurrebbe solo ritardo superfluo.
3. Imposta **Output = `freetrack 2.0 Enhanced`**, premi **Start** su OpenTrack e poi avvia il simulatore.

#### Opzione 2 — FreeTrack 2.0 Shared Memory Diretta (`FT_SharedMem`)
Per simulatori offline o titoli che leggono direttamente la memoria condivisa FreeTrack senza anti-cheat restrittivi, puoi evitare OpenTrack:
- Apri la Web UI di SimSight, vai nella scheda **Curve 6 Assi & Output** e attiva **`FreeTrack 2.0 Shared Memory`** con un clic (scrive direttamente nella memoria condivisa Windows `FT_SharedMem` a 240 Hz).

---

### Consigli Pratici per una Taratura Perfetta

Comprendere la differenza tra le due fasi di calibrazione garantisce una visuale stabile e naturale in pista:

1. **Autotaratura Startup (1.5s) — *Testa E Occhi Fermi al Centro***
   - Si avvia automaticamente all'apertura di SimSight (e ad ogni pressione del comando **Ricentra**).
   - Guarda naturalmente davanti a te verso il centro del monitor tenendo **fermi sia la testa sia gli occhi** per circa 1,5 secondi, fino al segnale acustico di conferma.
   - Questa fase blocca il riferimento 3D neutro del cranio $`R_0`$ (annullando gli assi incrociati dovuti all'inclinazione della webcam) e fissa il centro base dell'iride.

2. **Wizard Sguardo a 5 Punti — *Testa IMMOBILE al Centro, Muovi SOLO le Pupille***
   - Avvia il wizard a schermo intero dalla Web UI per mappare con precisione quanto lo spostamento delle pupille si traduce in angoli Yaw/Pitch sullo schermo.
   - Leggi il briefing iniziale, poi mantieni **testa e naso immobili e puntati al centro del monitor**: muovi **SOLO gli occhi** per fissare il bersaglio luminoso in ciascuno dei 5 punti.
   - Se la testa ruota oltre **±5.5°**, il guardiano live *Head-Stillness* mette immediatamente in pausa il campionamento avvisandoti di riportare il naso al centro.

3. **Disattiva `Auto-Exposure` della Webcam per Bloccare i 60 FPS**
   - Nella scheda **Camera** della Web UI mantieni **`Auto-Exposure` disattivata** e regola manualmente **`Exposure`** (es. tra `-6` e `-4`) con una buona illuminazione frontale. Con l'esposizione automatica attiva, in stanze poco illuminate molte webcam scendono silenziosamente da 60 FPS a 15–30 FPS introducendo mosso da movimento (*motion blur*).

---

### Struttura del Progetto e Documentazione per Sviluppatori

```text
Head-eye tracker/
├── docs/
│   └── ARCHITECTURE.md        # Approfondimento su thread, matematica, filtri e protocolli
├── models/                    # Modello face_landmarker.task scaricato in automatico
├── profiles/                  # Profili JSON salvati per rig/simulatore e profilo attivo
├── src/tracker/
│   ├── main.py                # Entrypoint CLI e avvio server Uvicorn
│   ├── engine.py              # Coordinatore multi-thread & loop 240 Hz con Waitable Timer
│   ├── camera.py              # Acquisizione webcam DirectShow MJPG asincrona
│   ├── vision.py              # MediaPipe FaceLandmarker + estrazione iridi/EAR
│   ├── fusion.py              # Pipeline di fusione Testa 6DoF + Sguardo 2DoF
│   ├── filters.py             # Filtro 1€, deadzone C¹, Blink Gate e curve risposta
│   ├── calibration.py         # Autotaratura 1.5s, disaccoppiamento R₀ᵀR & solver 5 punti
│   ├── interpolator.py        # Ricampionamento 240 Hz SmoothCD & Hermite
│   ├── outputs.py             # OpenTrack UDP (4242) & FreeTrack SHM (FT_SharedMem)
│   ├── hotkeys.py             # Listener Win32 user32 + winmm a 100 Hz (tastiera/volante)
│   ├── config.py              # Schemi Pydantic, preset filtri e profili atomici
│   ├── server.py              # Web UI FastAPI + WebSocket + MJPEG on-demand
│   └── web/                   # Dashboard cockpit HTML/CSS/JS senza dipendenze esterne
├── tests/                     # Suite di test automatici unitari e di integrazione
├── pyproject.toml             # Metadati pacchetto e dipendenze
├── run.bat                    # Avvio rapido Windows one-click
└── setup.bat                  # Installazione automatica ambiente virtuale .venv
```

Esegui la suite di test con:
```bat
.\.venv\Scripts\pytest.exe -v
```

Per un'analisi tecnica completa su architettura dei thread, matematica delle rotazioni, taratura del filtro 1€ e interpolazione `SmoothCD`, consulta **[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)**.
