# SpaceMouse Control Center (USB/IP)

Run legacy Magellan / SpaceMouse devices (USB-serial) with modern drivers over USB/IP.

A single-file Python app that decodes Magellan/SpaceMouse serial data and exposes a SpaceMouse Pro–compatible HID over USB/IP so remote clients (for example, 3DxWare) can attach.

Most of this code was AI-generated and curated by the author. Review and test in your environment before production use.

## Features
- Decode Magellan (SpaceMouse) serial protocol (Magellan v3.1) in real time.
- GUI for device control, logging and visualization (Tkinter).
- Built-in USB/IP server that emulates a SpaceMouse Pro HID (default port 3240).
- Bridge legacy SpaceMouse hardware to modern driver stacks across the network.

## Why this project
Many classic Magellan/SpaceMouse devices only speak a legacy USB-serial protocol and rely on older drivers. This tool lets you attach those devices to modern systems by exposing them as a compatible HID over USB/IP.

## Requirements
- Windows 10/11
- Python 3.10+ (tested with 3.13)
- A Magellan/SpaceMouse connected via USB-serial and the device's original drivers installed so it enumerates as a COM port
- Packages: `pyserial` (see `requirements.txt`)
- Optional: usbip tools (e.g., `usbipd-win`) on Windows for client/server attachment

## Install (PowerShell)

```powershell
python -m venv .venv
. .venv\Scripts\Activate.ps1
pip install -r requirements.txt
```

## Run
Start the UI and the built-in USB/IP server:

```powershell
python .\space-mouse-server.py
```

The USB/IP server auto-starts on port `3240` by default. Change the port in the app Settings tab.

## Typical workflow
1. Connect your legacy Magellan/SpaceMouse using its USB-serial cable and ensure the original driver is installed so it appears as a COM port.
2. Launch this app and select the COM port on the Control tab, then click Connect.
3. The app decodes motion data and (when USB/IP is running) exposes a SpaceMouse Pro–compatible HID over the network.
4. From a client machine, use usbip to list and attach the exported virtual device.

## Quick attach (client example)
On the client machine (adjust commands for your OS/tooling):

- List devices exported by the server:

```
usbip list -r <server-ip>
```

- Attach the device (use the busid reported by the list command):

```
usbip attach -r <server-ip> -b <busid>
```

If you're on Windows, `usbipd-win` provides equivalent attach workflows.

## Troubleshooting
- No COM ports listed: check cables, device power and that drivers are installed.
- "Port in use" or permission errors: close other software using the COM port or reboot; run the app with appropriate privileges if required.
- USB/IP attach fails: ensure the server firewall allows port `3240`, confirm the server IP is reachable from the client, and verify `usbip` tooling versions.

## License
Provided as-is, without warranty. See file headers for details.
