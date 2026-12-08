#!/usr/bin/env python3
"""
Farpatch Black Magic Probe & USB CDC - Unified Live Telemetry Bridge
for KARMA BaseCode V1.1 (STM32F411).

Supports dual-mode streaming:
  1. Wi-Fi: Farpatch native RTT WebSocket (ws://10.10.0.1/ws/rtt)
            Parses Teleplot '>key:val' streams from SEGGER RTT Channel 0.
  2. USB CDC: Virtual COM Port (auto-detected)
            Parses both Teleplot '>key:val' lines and BaseCode V1.1 JSON telemetry.

Broadcasts normalized telemetry to ws://localhost:8765 for index.html (http://localhost:8000).
"""

import sys
import os
import argparse
import asyncio
import json
import time
import re
import threading
from http.server import ThreadingHTTPServer, SimpleHTTPRequestHandler

try:
    import websockets
except ImportError:
    print("[ERROR] 'websockets' library is required. Install it using:")
    print("        python -m pip install websockets")
    sys.exit(1)

try:
    import serial
    import serial.tools.list_ports
    HAS_SERIAL = True
except ImportError:
    HAS_SERIAL = False

DEFAULT_PROBE_IP = "10.10.0.1"
DEFAULT_WS_PORT = 8765
DEFAULT_HTTP_PORT = 8000
DEFAULT_BAUD = 115200

connected_websockets = set()
current_telemetry = {
    "yaw": 0.0,
    "ax": 0.0,
    "ay": 0.0,
    "az": 0.0,
    "wx": 0.0,
    "wy": 0.0,
    "wz": 0.0,
    "ok": 0,
    "e1": 0,
    "e2": 0,
    "e3": 0,
    "m1": 0,
    "m2": 0,
    "m3": 0,
    "m4": 0,
    "cur": 0.0,
    "vb": 0.0,
    "cs": 0,
    "uptime": 0,
    "loop": 0,
    "cycles": 0,
    "last_updated": 0,
}
probe_status = {
    "connected": False,
    "source": "None",
    "details": "Initializing...",
}

ANSI_ESCAPE = re.compile(r"\x1B(?:[@-Z\\-_]|\[[0-?]*[ -/]*[@-~])")
TELEPLOT_REGEX = re.compile(r">([a-zA-Z0-9_\-]+):([+-]?(?:[0-9]*[.])?[0-9]+(?:[eE][+-]?[0-9]+)?)")


def find_stm32_comport():
    """Auto-detect STM32 Virtual ComPort or return first available COM port."""
    if not HAS_SERIAL:
        return None
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        desc = p.description.upper()
        hwid = p.hwid.upper()
        if "STM" in desc or "VIRTUAL" in desc or "0483" in hwid:
            return p.device
    return ports[0].device if ports else None


def start_http_server(directory, port):
    """Serve index.html and static dashboard files via HTTP."""
    class QuietHandler(SimpleHTTPRequestHandler):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, directory=directory, **kwargs)

        def log_message(self, format, *args):
            pass

    server = ThreadingHTTPServer(("0.0.0.0", port), QuietHandler)
    server_thread = threading.Thread(target=server.serve_forever, daemon=True)
    server_thread.start()
    return server


async def ws_handler(websocket):
    """Handle incoming WebSocket client connections from index.html."""
    connected_websockets.add(websocket)
    try:
        init_payload = {
            "type": "init",
            "status": probe_status,
            "telemetry": current_telemetry,
        }
        await websocket.send(json.dumps(init_payload))
        async for _ in websocket:
            pass
    except websockets.exceptions.ConnectionClosed:
        pass
    finally:
        connected_websockets.discard(websocket)


async def broadcast(message_dict):
    """Broadcast JSON message to all connected dashboard WebSockets."""
    if not connected_websockets:
        return
    payload = json.dumps(message_dict)
    disconnected = set()
    for ws in connected_websockets:
        try:
            await ws.send(payload)
        except Exception:
            disconnected.add(ws)
    connected_websockets.difference_update(disconnected)


async def emit_kv(key, val):
    key = key.lower()
    current_telemetry[key] = val
    current_telemetry["last_updated"] = time.time()
    await broadcast({
        "type": "telemetry",
        "key": key,
        "value": val,
        "timestamp": time.time(),
        "snapshot": current_telemetry,
    })


async def process_telemetry_line(raw_line):
    """Parse Teleplot (>key:val), BaseCode JSON telemetry, or log text."""
    clean_line = ANSI_ESCAPE.sub("", raw_line).strip("\r").strip()
    if not clean_line:
        return

    matches = TELEPLOT_REGEX.findall(clean_line)
    if matches:
        for key_raw, val_str in matches:
            try:
                val = float(val_str) if ("." in val_str or "e" in val_str.lower()) else int(val_str)
            except ValueError:
                continue
            await emit_kv(key_raw, val)
        return

    if clean_line.startswith("{") and clean_line.endswith("}"):
        try:
            data = json.loads(clean_line)
            if isinstance(data, dict) and "t" in data:
                mapping = {
                    "t": "uptime",
                    "yaw": "yaw",
                    "ax": "ax",
                    "ay": "ay",
                    "wx": "wx",
                    "wy": "wy",
                    "e1": "e1",
                    "e2": "e2",
                    "e3": "e3",
                    "ok": "ok",
                    "cur": "cur",
                    "vb": "vb",
                    "cs": "cs",
                }
                for src_k, dst_k in mapping.items():
                    if src_k in data and isinstance(data[src_k], (int, float)):
                        await emit_kv(dst_k, data[src_k])
                pwm = data.get("pwm")
                if isinstance(pwm, list) and len(pwm) == 4:
                    for idx, pval in enumerate(pwm):
                        if isinstance(pval, (int, float)):
                            await emit_kv(f"m{idx + 1}", pval)
                return
        except json.JSONDecodeError:
            pass

    print(f"[LOG] {clean_line}")
    await broadcast({
        "type": "log",
        "text": clean_line,
        "timestamp": time.time(),
    })


async def farpatch_rtt_ws_client(probe_ip):
    """Maintain connection to Farpatch ws://<probe_ip>/ws/rtt."""
    global probe_status
    ws_url = f"ws://{probe_ip}/ws/rtt"

    while True:
        try:
            print(f"[Wi-Fi] Attempting connection to Farpatch RTT at {ws_url}...")
            async with websockets.connect(ws_url, open_timeout=2) as farpatch_ws:
                probe_status["connected"] = True
                probe_status["source"] = f"Wi-Fi RTT ({probe_ip})"
                probe_status["details"] = f"Connected to {ws_url}"
                print(f"[Wi-Fi] >>> CONNECTED to Farpatch RTT Stream ({ws_url})! <<<\n")
                await broadcast({"type": "status", "status": probe_status})

                buffer = ""
                async for message in farpatch_ws:
                    text = message.decode("utf-8", errors="ignore") if isinstance(message, bytes) else message
                    buffer += text
                    lines = buffer.split("\n")
                    buffer = lines[-1]

                    for raw_line in lines[:-1]:
                        await process_telemetry_line(raw_line)

        except (OSError, asyncio.TimeoutError, websockets.exceptions.WebSocketException):
            if probe_status["source"].startswith("Wi-Fi"):
                probe_status["connected"] = False
                probe_status["source"] = "None"
                probe_status["details"] = "Wi-Fi disconnected"
                await broadcast({"type": "status", "status": probe_status})
            await asyncio.sleep(3)
        except Exception:
            await asyncio.sleep(3)


async def usb_serial_reader(com_port):
    """Stream live telemetry from STM32 Virtual COM Port."""
    global probe_status
    if not HAS_SERIAL:
        return

    while True:
        target_port = com_port or find_stm32_comport()
        if not target_port:
            await asyncio.sleep(2)
            continue

        try:
            print(f"[USB] Opening Serial COM Port {target_port} at {DEFAULT_BAUD} baud...")
            ser = serial.Serial(target_port, DEFAULT_BAUD, timeout=0.5)
            if not probe_status["connected"]:
                probe_status["connected"] = True
                probe_status["source"] = f"USB CDC ({target_port})"
                probe_status["details"] = f"Streaming via {target_port}"
                await broadcast({"type": "status", "status": probe_status})
            print(f"[USB] >>> CONNECTED to STM32 Virtual ComPort ({target_port})! <<<\n")

            buffer = ""
            while ser.is_open:
                data = await asyncio.to_thread(ser.read, 256)
                if data:
                    text = data.decode("utf-8", errors="ignore")
                    buffer += text
                    if "\n" in buffer:
                        lines = buffer.split("\n")
                        buffer = lines[-1]
                        for raw_line in lines[:-1]:
                            await process_telemetry_line(raw_line)
                else:
                    await asyncio.sleep(0.01)

        except serial.SerialException as e:
            if probe_status["source"].startswith("USB"):
                probe_status["connected"] = False
                probe_status["source"] = "None"
                probe_status["details"] = f"USB disconnected ({e})"
                await broadcast({"type": "status", "status": probe_status})
            await asyncio.sleep(2)
        except Exception:
            await asyncio.sleep(2)


async def main():
    parser = argparse.ArgumentParser(description="Farpatch BMP & USB CDC Telemetry Bridge (KARMA BaseCode V1.1)")
    parser.add_argument("--probe-ip", default=DEFAULT_PROBE_IP, help=f"Farpatch IP (default: {DEFAULT_PROBE_IP})")
    parser.add_argument("--serial-port", default=None, help="Specific COM port (e.g. COM10). Auto-detected if omitted.")
    parser.add_argument("--ws-port", type=int, default=DEFAULT_WS_PORT, help=f"Local WebSocket port (default: {DEFAULT_WS_PORT})")
    parser.add_argument("--http-port", type=int, default=DEFAULT_HTTP_PORT, help=f"Local HTTP dashboard port (default: {DEFAULT_HTTP_PORT})")
    args = parser.parse_args()

    base_dir = os.path.dirname(os.path.abspath(__file__))
    start_http_server(base_dir, args.http_port)

    print("=" * 68)
    print("   KARMA BASECODE V1.1 - FARPATCH BMP WI-FI RTT TELEMETRY BRIDGE   ")
    print("=" * 68)
    print(f" * Web Dashboard URL:   http://localhost:{args.http_port}")
    print(f" * Local WebSocket:     ws://localhost:{args.ws_port}")
    print(f" * Wi-Fi Target:        ws://{args.probe_ip}/ws/rtt")
    if args.serial_port:
        print(f" * USB CDC Target:      {args.serial_port}")
    else:
        print(" * Mode:                Wi-Fi RTT only (pass --serial-port COMx to enable USB)")
    print("=" * 68)
    print("Dashboard is listening for Farpatch Wi-Fi RTT telemetry!\n")

    ws_server = await websockets.serve(ws_handler, "0.0.0.0", args.ws_port)
    tasks = [
        ws_server.wait_closed(),
        asyncio.create_task(farpatch_rtt_ws_client(args.probe_ip)),
    ]
    if args.serial_port:
        tasks.append(asyncio.create_task(usb_serial_reader(args.serial_port)))

    try:
        await asyncio.gather(*tasks)
    except asyncio.CancelledError:
        pass


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n[INFO] Telemetry Bridge stopped by user.")
        sys.exit(0)
