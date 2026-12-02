# Adeept RaspTank Metal Desktop Client

Desktop client for the Adeept RaspTank Metal tracked robot. It ships in two flavours that match the two server profiles: a browser shell (`web_client.py`) and a full control panel (`app_client.py`). The only third-party dependency is **PySide6** (Qt 6, with QtWebEngine).

The chassis drives with two tracks: no steering servo, no MPU6050. Turns are made by counter-rotating the tracks. Five servos sit on the PCA9685 — `ch0` arm, `ch1` hand, `ch2` wrist, `ch3` grip, `ch4` tilt (camera gimbal up/down).

| Mode | Client file | What it does |
| ---- | ----------- | ------------ |
| **web** | `web_client.py` | Desktop browser shell. Enter the robot IP, it loads the console the robot publishes on `http://<ip>:5000`. Controls, video and login all come from that web page. |
| **app** | `app_client.py` | Single-file client. WebSocket `8888` for commands plus MJPEG `5000` for video; transport and UI live in one file. |

## app_client controls

| Panel | Controls | Wire commands |
| ----- | -------- | ------------- |
| **Drive** | Forward / Backward, Left / Right (differential turn), speed slider 1–10 | `forward`, `backward`, `left`, `right`, `stop`, `wsB n` |
| **Arm** | Arm Up / Down, Hand Up / Down, Wrist Left / Right, Grab / Loose — press and hold, release stops that joint | `armUp` `armDown` `armStop`, `handUp` `handDown` `handStop`, `lookLeft` `lookRight` `lrStop`, `grab` `loose` `glStop` |
| **Gimbal** | Gimbal Up / Down — its own module, press and hold to tilt the camera mount | `up` `down`, release `udstop` |
| **Modes** | Automatic, Track Line, Keep Distance, Motion Get — exclusive toggles | `automatic`, `trackLine`, `keepDistance` / `KD`, `motionGet`, `stop` |
| **Auxiliary** | Home, Buzzer Music | `home`, `Buzzer_Music` / `Buzzer_Music_Off` |
| **WS2812 Lights** | Police, Rainbow, Flowing, Breath, RGB picker, Police Off | `police`, `lightMode` + RGB dict, `policeOff` |
| **Find Color** | Toggle, RGB picker, click the video to sample a colour | `findColorSet` dict, `findColor`, `stopCV` |
| **Line Follower** | CVFL toggle, CVFLSP threshold, CVFLColorSet white / black | `CVFL`, `CVFLSP n`, `CVFLColorSet n`, `stop` |
| **Status bar** | TEMP / LOAD / RAM / BATT, polled every 3 s | `get_info` |

Keyboard: arrow keys drive, `Esc` clears modes and stops the robot.

## Quick Start

Four steps: Python → PySide6 → server → client. The server runs on the Raspberry Pi, the client runs on your PC.

### 1. Install Python

Install **Python 3.10 or newer** (3.13 recommended) on the machine that will run the client.

**Windows**

Download the installer from [python.org](https://www.python.org/downloads/) and tick *Add python.exe to PATH*. Verify:

```powershell
python --version
```

**Linux (Debian / Ubuntu / Raspberry Pi OS)**

```bash
sudo apt update && sudo apt install -y python3 python3-venv python3-pip
python3 --version
```

**macOS**

Install with Homebrew, or use the python.org package:

```bash
brew install python@3.13
python3 --version
```

### 2. Install PySide6

Use a virtual environment so the system Python stays clean.

**Windows (PowerShell)**

```powershell
python -m pip install --upgrade pip
pip install PySide6
```

**Linux / macOS**

```bash
cd ~/Adeept_RaspTank_Metal
python3 -m pip install --upgrade pip
pip install PySide6
```

### 3. Start the server in a mode (on the robot)

`Server/Server.py` takes `--mode app` or `--mode web`. The CLI flag overrides `server.mode` in `Server/runtime.yml`, which defaults to `web`.

On the Raspberry Pi, in the repository root:

```bash
sudo killall python3
cd ~/Adeept_RaspTank_Metal

# app
sudo python3 Server/Server.py --mode app

# web
sudo python3 Server/Server.py --mode web
```

Match the client to the mode: `app_client.py` against the `app` profile, `web_client.py` against the `web` profile.

> Fresh Pi OS image? Run `sudo python3 install.py` once first. It enables SPI/I2C, installs the server requirements and registers the autostart service. After that the robot starts `Server.py` on boot using `server.mode` from `runtime.yml`.

### 4. Run the client

Run the client that matches the server mode.
Please confirm your Raspberry Pi IP address and ensure this PC and the robot are on the same local area network.

**Windows**

```powershell
python Client\web_client.py --host 192.168.4.1     # web profile server
python Client\app_client.py --host 192.168.4.1     # app profile server
```

**Linux / macOS**

```bash
cd ~/Adeept_RaspTank_Metal

python3 Client/web_client.py --host 192.168.4.1     # web profile server
python3 Client/app_client.py --host 192.168.4.1     # app profile server
```

Leave `--host` off and type the IP in the window instead; press Enter or click **Connect**.


## Files

| File | Purpose |
| ---- | ------- |
| `web_client.py` | web-mode desktop shell (QtWebEngine + address bar + fullscreen + JS log switch) |
| `app_client.py` | app-mode client, transport and UI merged into one file |
| `logo.png` | brand mark, shown in the top bar and used as the window icon |

## Notes and limits

- The web shell only covers the web profile (`admin/123456` handshake). If the server runs in app mode, web login will fail — use `app_client.py` instead.
- Web-mode command semantics are bound to the `web` block of `Server/runtime.yml`; `app_client.py` speaks the `app` block (case-insensitive on the server).
- Radar scan, voice commands, the P1–P3 switches and the onboard status LEDs were dropped from the server, so the client no longer offers them. Radar-style side stepping survives only inside obstacle avoidance.
- Power the servos from a charged pack: with too many servos hanging off the 5 V rail the Pi browns out and the buzzer keeps beeping on boot.
