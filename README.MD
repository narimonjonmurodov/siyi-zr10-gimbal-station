
<div align="center">

# SIYI ZR10 Gimbal Station

<p>
  <img src="./assets/logo.png" alt="Ground Control Station Logo" width="140">
</p>

**Standalone desktop gimbal control, optical zoom, autofocus, and low-latency RTSP video viewer for the SIYI ZR10.**

*Engineered by Murodov Narimonjon Muxtorovich*

![Platform](https://img.shields.io/badge/PLATFORM-WINDOWS_%7C_LINUX_(UBUNTU%2FDEBIAN)-111827?style=for-the-badge)
![Hardware](https://img.shields.io/badge/HARDWARE-SIYI_ZR10_%7C_FW_v0.4.3-0284C7?style=for-the-badge)
![Release](https://img.shields.io/badge/RELEASE-STANDALONE_DESKTOP_STATION-16A34A?style=for-the-badge)

</div>

---



## 🎯 The Problem It Solves



Operators and developers working with the SIYI ZR10 often need direct, reliable camera and gimbal control without deploying a full Ground Control Station (GCS) suite (such as QGroundControl or Mission Planner) or relying on an MK32 ground unit configured for gimbal sticks. In setups where the MK32 acts strictly as a transparent wireless receiver/transmitter data link—or when teams want a dedicated, single-purpose operator workstation—heavy GCS software introduces unnecessary complexity, resource overhead, and RTSP/UDP conflicts.



**ZR10 Gimbal Station** solves this by providing a focused, standalone desktop application (installable via native `.deb` on Linux and `.exe` setup on Windows) that communicates directly with the ZR10 over IP (`UDP 37260` + passive `RTSP 8554`) while safely coexisting alongside an MK32 link and companion computers.



---



## ✨ Key Features



- **Low-Latency Passive RTSP Live Video:** Connects passively to `rtsp://192.168.144.25:8554/main.264` over TCP without altering camera encoder settings or interfering with parallel streams.

- **Direct Gimbal Attitude Control (`CMD 0x0D` / `CMD 0x0E`):**

  - Set target **Yaw** (`-135.0°` to `+135.0°`) and **Pitch** (`-90.0°` to `+25.0°`) via sliders or exact numeric inputs.

  - Query live gimbal attitude (`GET Angle`) with firmware-specific pitch offset unwrapping (`+180°` wrap correction) and integer degree readouts.

- **10x Optical Zoom Control (`CMD 0x0F` / `CMD 0x18`):**

  - Set absolute optical zoom from `1.0x` to `10.0x` with `0.1x` precision.

  - Read current zoom level (`GET Zoom`) using the SDK `zoom_int + zoom_float / 10.0` format.

- **One-Click Center Auto Focus (`CMD 0x04`):** Triggers single-shot center autofocus directly from the control panel.

- **Zero-Dependency End-User Deployment:** Packaged as standalone native installers for Ubuntu/Debian (`.deb`) and Windows (`.exe` installer) with no Python environment required on target machines.



---



## ⚠️ Hardware & Firmware Compatibility (Strict Requirement)



> **Important:** This release is calibrated and verified specifically for the **SIYI ZR10** running **Gimbal Firmware v0.4.3** over the standard SIYI IP network (`192.168.144.25`).

> - On **Gimbal Firmware v0.4.3**, `CMD 0x0D` reports the pitch field shifted by $-180^\circ$ (wrapped to $\pm 180^\circ$). This application explicitly compensates for that exact firmware behavior (`PITCH_READ_OFFSET_DEG = 180.0`).

> - Using this build with different SIYI camera models or different gimbal firmware versions may result in inverted or offset pitch readouts.



---



## 🔍 Known Limitations & Parameter Telemetry Behavior



To ensure transparent operation in field deployments, please note the following hardware/protocol behaviors when querying parameters:



1. **Minor Telemetry Uncertainty on `GET` Queries:**

   - Because `CMD 0x0E` moves the gimbal smoothly via closed-loop motor control rather than instantaneously, querying `GET Angle` (`CMD 0x0D`) before the gimbal finishes slewing or settling will capture intermediate IMU-fused positions. Wait `1.5–2.0` seconds after `SET Angle` before clicking `GET Angle`.

   - Around `0°` yaw, minor IMU/stabilization micro-drift ($\le 1.0^\circ$) is normalized by a `1.0°` zero-deadband to prevent `0°`/`1°` readout toggle.

   - `GET Zoom` (`CMD 0x18`) reflects the camera's live optical step register (`1.0x–10.0x`), which may show minor `0.1x` step variance immediately after lens travel until the optical assembly settles.

2. **Manual Query Workflow:** Telemetry (`GET Angle` and `GET Zoom`) is requested on demand rather than continuously polled to keep UDP traffic minimal and deterministic over wireless links.



---



## 🌐 Network & System Requirements



- **Camera IP / Ports:**

  - Control (UDP): `192.168.144.25:37260`

  - Video Stream (RTSP/TCP): `rtsp://192.168.144.25:8554/main.264`

- **Host Network Configuration:** Set the host PC's Ethernet/Wi-Fi adapter IP to the `192.168.144.x` subnet (e.g., `192.168.144.100`, subnet mask `255.255.255.0`).

- **Camera Boot Time:** Allow ~30 seconds after powering on the ZR10 before sending UDP commands.



---



## 📦 Installation & Usage

### Linux (Ubuntu / Debian `amd64`) [`zr10-gimbal-station_1.0.0_amd64.deb`](https://github.com/narimonjonmurodov/siyi-zr10-gimbal-station/releases/download/v1.0.0/zr10-gimbal-station_1.0.0_amd64.deb)

```bash

sudo apt install ./zr10-gimbal-station_1.0.0_amd64.deb

zr10-gimbal-station

```



### Windows (64-bit) [`ZR10-Gimbal-Station-Setup.exe`](https://github.com/narimonjonmurodov/siyi-zr10-gimbal-station/releases/download/v1.0.0/ZR10-Gimbal-Station-Setup.exe)

1. Run `ZR10-Gimbal-Station-Setup.exe` and complete the installation wizard.

2. Launch **ZR10 Gimbal Station** from the Start Menu or Desktop shortcut.

3. If prompted by **Windows Defender Firewall**, allow UDP/TCP access on Private and Public networks so replies from `192.168.144.25:37260` are received.



---



## 🛠️ Building from Source (Developers)



Requires **Python 3.12** (CPython) with `PyQt5`, `opencv-python`, `pillow`, and `nuitka`:



```bash

pip install PyQt5 opencv-python pillow nuitka zstandard ordered-set

python zr10_tactical_gui_v2.py

```



---



## 📋 Protocol Reference Summary


| Function | SIYI SDK Command | Range / Format |
| :--- | :--- | :--- |
| Request Gimbal Attitude | `CMD 0x0D` | Yaw `-135°` to `+135°`, Pitch `-90°` to `+25°` (v0.4.3 offset-corrected) |
| Set Gimbal Angle | `CMD 0x0E` | `int16_t` little-endian (`0.1°` units) |
| Absolute Optical Zoom | `CMD 0x0F` | `1.0x` to `10.0x` (`uint8` whole + `uint8` tenth) |
| Request Current Zoom | `CMD 0x18` | `zoom_int + zoom_float / 10.0` (`1.0x` to `10.0x`) |
| Center Auto Focus | `CMD 0x04` | Single-shot center focus trigger |