# <img src="docs/readme-icon.png" width="96" style="vertical-align: middle;"> O Gauge Command Control Bridge

**Run your MTH trains with your Lionel remote.**

[![License: AGPL v3](https://img.shields.io/badge/License-AGPL_v3-blue.svg)](https://www.gnu.org/licenses/agpl-3.0)

---

## What does this do?

If you have MTH Proto-Sound locomotives (PS2 or PS3) and a Lionel remote (Cab-1L, Cab-2, or Cab-3), this software lets you run the MTH engines with the remote you already know. Speed, direction, whistle, bell, smoke, couplers, lights, startup and shutdown all work, including lashups.

It runs on a Raspberry Pi or any small Linux computer next to your layout. The computer listens to the commands coming out of your Lionel Base 3 and translates them over WiFi into commands the MTH WTIU understands. The engines can't tell the difference.

Speed matching is based on real measurements. We measured how fast Lionel locomotives actually go at each speed step and fitted the conversion to that data, so an MTH engine at step 50 runs side-by-side with a Lionel engine at step 50.

```
Your remote → Base 3 → SER2 cable → Pi/Linux PC → WiFi → WTIU → your MTH engines
```

## What you'll need

| Piece | What it's for |
|-------|---------------|
| Lionel Base 3 (6-82972) | Receives your remote's commands |
| Lionel Cab-1L, Cab-2, or Cab-3 remote | The controller in your hand |
| Lionel LCS SER2 (6-81326) | Serial output from the Base 3 |
| FTDI USB-to-serial adapter | Connects the SER2 to the computer |
| MTH WTIU (50-1039) | Talks to your MTH engines on the track |
| Raspberry Pi (3B+ or newer) or any small Linux PC | Runs the bridge software |

Everything needs to be on the same home network, especially the bridge computer and the WTIU.

## Before you start

Add your MTH engines to the WTIU with the MTH DCS app on your phone, if you haven't already (open the app, tap Add Engine, follow the prompts). The bridge can only drive engines the WTIU already knows. Remember the engine number the app shows. You'll use the same number on your Lionel remote.

## Installing

You don't need to know Linux for this part. Sit down at the Pi or Linux PC itself, with its desktop on screen.

1. Open a web browser on that machine and go to:
   ```
   https://github.com/allenrnemetz/O-Gauge-Command-Control-Bridge/releases/latest
   ```
2. Under Assets, download **Source code (tar.gz)**. Use the tar.gz, not the zip, because the zip loses the permissions that make the installer clickable.
3. Extract the archive (right-click, Extract Here) and open the folder.
4. Double-click **Install Bridge** and follow the wizard. It asks for your username and whether you have WLED lighting. On the WTIU question just leave it as "auto". The bridge finds the WTIU on the network by itself.
5. Type your password when asked. It's needed to set up the background service.

That's it. The bridge is running, and it will start itself every time the machine boots.

> If nothing happens when you double-click: right-click the icon, then *Allow launching* (or Properties, Permissions, allow executing). The file **START HERE.txt** in the download walks through the same steps in even plainer language.

### Checking that it's alive

Open a terminal and run:

```bash
sudo journalctl -u lionel-mth-bridge -f
```

You want to see something like:

```
Connected to Lionel Base 3 on /dev/ttyUSB0
Connected to MTH WTIU at 192.168.x.x
Monitoring Lionel Base 3 for TMCC packets...
```

Now pick up your Lionel remote, select the engine number from the MTH app, and give it some throttle. Press Ctrl-C to stop watching the log (the bridge keeps running).

## What the buttons do

### Legacy remotes (Cab-2 / Cab-3)

| Control | What your MTH engine does |
|---------|---------------------------|
| Speed dial | 200-step speed control, matched to real Lionel speeds |
| Direction | Forward/reverse |
| Whistle slider | ProtoWhistle with pitch control |
| Bell (hold) | Bell on/off |
| Bell (quick tap) | Single ring |
| Power / Shutdown buttons | Full startup / shutdown sequences |
| AUX1 | Quick startup |
| Keypad 1 / 4 | Volume up / down |
| Keypad 2 | Passenger/freight announcements |
| Keypad 5 | Quick shutdown |
| Smoke up/down | Steps through off, low, medium, high |
| Front / rear coupler | Fires the coupler |
| Boost / brake | Speed nudge up / down |
| Momentum | Sets acceleration and braking weight |
| Marker, Mars, cab, ditch, strobe lights | Mapped to the matching MTH lights |

### TMCC remotes (Cab-1L)

| Control | What your MTH engine does |
|---------|---------------------------|
| Speed knob | 32-step speed control |
| Direction | Forward/reverse toggle |
| Whistle (hold) | Whistle sounds while held |
| Bell | Bell on/off |
| AUX1 | Quick startup |
| Keypad 1 / 4 | Volume up / down |
| Keypad 2 | Announcements |
| Keypad 5 | Quick shutdown |
| Keypad 8 / 9 | Smoke off / on |
| Front / rear coupler | Fires the coupler |

## Lashups

Build the lashup on your Lionel remote exactly like you would for Lionel engines. The bridge notices, creates a matching lashup on the WTIU, and keeps everything in step:

- Speed and direction go to all engines
- Horn and bell come from the lead engine only, like the prototype
- Headlights take care of themselves: lead engine lit, trailing units dark, updated when you change direction
- Couplers fire on the correct end of the consist
- An engine placed backwards in the consist is handled automatically

When you break up the lashup on the remote, the bridge breaks it up on the WTIU too. Lionel and MTH engines can share the same lashup. The Lionel ones answer the Base 3 directly and the MTH ones follow along through the bridge.

## Extras

**WLED layout lighting.** If you have a WLED-driven LED strip (the usual ESP32 setup), the bridge can run your layout lighting from the remote too, including a 15-minute day/night cycle with a moon at night. Say yes to WLED during the install and give it the controller's IP address.

**PyTrain / other software.** The bridge shares the serial port over TCP on port 5111, so programs like PyTrain can watch and talk to the Base 3 at the same time. It's on by default. The `tcp_proxy` section in the config turns it off if you don't want it.

**Home Assistant.** There's a companion integration in this repo: connection status, engine counts, and per-engine sensors in your HA dashboard. It's read-only. It can't move your trains. Install through HACS:

[![Open your Home Assistant instance and open a repository inside the Home Assistant Community Store.](https://my.home-assistant.io/badges/hacs_repository.svg)](https://my.home-assistant.io/redirect/hacs_repository/?category=integration&owner=allenrnemetz&repository=O-Gauge-Command-Control-Bridge)

Details are in [home_assistant/README.md](home_assistant/README.md).

## Updating

Installed with the wizard? Double-click **Update Bridge** in the same folder. It downloads the newest release, keeps your settings, and restarts the service.

Installed by hand? Run:

```bash
cd ~/lionel-mth-bridge
./update.sh
```

## Advanced: installing by hand

If you'd rather use SSH and the terminal than the wizard:

```bash
cd ~
git clone https://github.com/allenrnemetz/O-Gauge-Command-Control-Bridge.git lionel-mth-bridge
cd lionel-mth-bridge
chmod +x install.sh
./install.sh
```

The installer creates a Python virtual environment, installs dependencies, writes the config, and sets up the systemd service. Config lives at `~/.lionel-mth-bridge/bridge_config.json`. Most people never need to open it, because the bridge finds the WTIU and engines on its own. If you do need a manual engine mapping, there's an `engine_mappings` section and the comments in `bridge_config.example.json` explain the format.

## Uninstalling

The bridge only exists in a few places. To remove it completely:

```bash
sudo systemctl stop lionel-mth-bridge
sudo systemctl disable lionel-mth-bridge
sudo rm /etc/systemd/system/lionel-mth-bridge.service
sudo systemctl daemon-reload

rm -rf ~/lionel-mth-bridge
rm -rf ~/.lionel-mth-bridge
rm "$HOME/Desktop/Install Bridge.desktop" "$HOME/Desktop/Update Bridge.desktop"
```

The first `rm` is the program itself, the second is your settings. Skip the second one if you think you might reinstall later and want to keep your configuration. The folder you originally extracted the download into can be deleted whenever you like.

If you added the Home Assistant integration, remove it in HACS the usual way.

## Credits and license

With thanks to **Mark DiVecchio**, who reverse-engineered the MTH DCS protocol and documented the WTIU's command set, and **Dave Swindell**, whose PyTrain project documents the Lionel TMCC and Legacy serial protocol. This project wouldn't exist without their work.

GNU Affero General Public License v3.0 - Copyright (c) 2026 Allen Nemetz
