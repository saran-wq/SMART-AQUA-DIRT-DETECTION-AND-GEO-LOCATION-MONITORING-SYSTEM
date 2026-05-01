

import serial
import serial.tools.list_ports
import json
import time
import sys
import os
import threading
from urllib.parse import urlparse, parse_qs
from datetime import datetime
from http.server import HTTPServer, BaseHTTPRequestHandler
import paho.mqtt.client as mqtt

# ── Configuration ─────────────────────────────────────────────────
SERIAL_PORT  = "COM12"          # Arduino USB-SERIAL CH340
BAUD_RATE    = 115200
MQTT_BROKER  = "broker.hivemq.com"
MQTT_PORT    = 1883
MQTT_TOPIC   = "robot/telemetry"
CMD_TOPIC    = "robot/commands"
HISTORY_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "movement_history.json")
HTTP_PORT    = 8080
SAVE_EVERY_N = 10               # Save file every N packets (reduces disk I/O)

# ── Shared State (thread-safe through GIL for simple reads) ───────
latest_packet = {}
packet_count  = 0
start_time    = time.time()
history_buf   = []
mqtt_ok       = False

# ── Load Existing History ──────────────────────────────────────────
def load_history():
    global history_buf
    if os.path.exists(HISTORY_FILE):
        try:
            with open(HISTORY_FILE, "r") as f:
                data = json.load(f)
                if isinstance(data, list):
                    history_buf = data
                    print(f"[LOG] Loaded {len(history_buf)} existing records from history file")
        except Exception:
            history_buf = []

def save_history():
    try:
        with open(HISTORY_FILE, "w") as f:
            json.dump(history_buf, f, separators=(',', ':'))
    except Exception as e:
        print(f"[LOG] Save error: {e}")

# ── HTTP Server ────────────────────────────────────────────────────
class RobotAPIHandler(BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        pass   # Suppress default access logs

    def send_json(self, data, code=200):
        body = json.dumps(data).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def do_OPTIONS(self):
        self.send_response(200)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET")
        self.end_headers()

    def do_GET(self):
        if self.path == "/history":
            self.send_json(history_buf)

        elif self.path == "/latest":
            self.send_json(latest_packet if latest_packet else {"error": "no data yet"})

        elif self.path == "/stats":
            uptime = int(time.time() - start_time)
            gps_fix = latest_packet.get("gps", False)
            self.send_json({
                "packets":   packet_count,
                "uptime_s":  uptime,
                "history":   len(history_buf),
                "gps_fix":   gps_fix,
                "mqtt":      mqtt_ok,
                "port":      SERIAL_PORT
            })

        elif self.path.startswith("/command"):
            # API for MacroDroid / Phone HTTP Requests
            # Example: http://<IP>:8080/command?cmd=STOP
            parsed = urlparse(self.path)
            query = parse_qs(parsed.query)
            cmd = query.get("cmd", [""])[0].strip().upper()
            print(f"[HTTP] << Request received: cmd='{cmd}'")

            if not cmd:
                print("[HTTP] !! No cmd param in URL")
                self.send_json({"error": "Missing ?cmd= parameter"}, 400)
            elif serial_port and serial_port.is_open:
                try:
                    serial_port.write((cmd + "\n").encode())
                    print(f"[HTTP] >> Sent to Arduino: {cmd}")
                    if mqtt_client and mqtt_ok:
                        mqtt_client.publish("robot/commands", cmd)
                        print(f"[HTTP] >> Synced to MQTT: {cmd}")
                    self.send_json({"status": "ok", "cmd": cmd})
                except Exception as e:
                    print(f"[HTTP] !! Error sending to serial: {e}")
                    self.send_json({"error": str(e)}, 500)
            else:
                print("[HTTP] !! Serial port not open — command cannot be forwarded to Arduino")
                # Still publish to MQTT so dashboard updates
                if mqtt_client and mqtt_ok:
                    mqtt_client.publish("robot/commands", cmd)
                    print(f"[HTTP] >> Sent to MQTT only (no serial): {cmd}")
                    self.send_json({"status": "mqtt_only", "cmd": cmd})
                else:
                    self.send_json({"error": "Serial and MQTT both unavailable"}, 503)

        elif self.path == "/dashboard":
            # Serve the actual Mission Control Dashboard UI
            dashboard_path = os.path.join(os.path.dirname(__file__), "gps_robot_dashboard.html")
            try:
                with open(dashboard_path, "rb") as f:
                    body = f.read()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            except Exception as e:
                self.send_json({"error": f"Could not load dashboard file: {e}"}, 404)

        elif self.path == "/":
            # Simple status page
            html = f"""<!DOCTYPE html><html><head>
            <title>Robot Bridge</title>
            <meta http-equiv="refresh" content="2">
            <style>body{{font-family:monospace;background:#060810;color:#00f2ff;padding:2rem}}
            table{{border-collapse:collapse;width:100%}}
            td,th{{border:1px solid #222;padding:8px 14px;text-align:left}}
            th{{color:#7000ff}}
            .btn{{display:inline-block; margin-top:1rem; padding:10px 20px; background:#4361ee; color:white; text-decoration:none; border-radius:6px; font-family:sans-serif; font-weight:bold}}
            </style></head><body>
            <h2>🤖 GPS Robot Bridge — Live Status</h2>
            <a href="/dashboard" class="btn">🌍 Open Mission Control Dashboard</a>
            <table style="margin-top:1rem">
            <tr><th>Field</th><th>Value</th></tr>
            <tr><td>Packets Sent</td><td>{packet_count}</td></tr>
            <tr><td>History Records</td><td>{len(history_buf)}</td></tr>
            <tr><td>GPS Fix</td><td>{'✅ YES' if latest_packet.get('gps') else '❌ No Fix'}</td></tr>
            <tr><td>MQTT Status</td><td>{'✅ Connected' if mqtt_ok else '❌ Disconnected'}</td></tr>
            <tr><td>Uptime</td><td>{int(time.time()-start_time)}s</td></tr>
            <tr><td>Last State</td><td>{latest_packet.get('state','--')}</td></tr>
            <tr><td>Last Dist</td><td>{latest_packet.get('dist','--')} cm</td></tr>
            </table>
            <p style="color:#444;margin-top:1rem">
            API: <a href="/latest" style="color:#00f2ff">/latest</a> |
                 <a href="/history" style="color:#00f2ff">/history</a> |
                 <a href="/stats" style="color:#00f2ff">/stats</a>
            </p></body></html>"""
            body = html.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            self.send_json({"error": "Not found"}, 404)

def run_http_server():
    server = HTTPServer(("0.0.0.0", HTTP_PORT), RobotAPIHandler)
    print(f"[HTTP] Server running at http://localhost:{HTTP_PORT}")
    server.serve_forever()

# ── MQTT Setup ────────────────────────────────────────────────────
# Global references accessible from HTTP handler thread
serial_port = None
mqtt_client = None

def build_mqtt():
    global mqtt_ok
    c = mqtt.Client(client_id=f"gps_bridge_{int(time.time())}")

    def on_connect(client, ud, flags, rc):
        global mqtt_ok
        mqtt_ok = (rc == 0)
        print(f"[MQTT] {'Connected OK' if rc==0 else f'Failed rc={rc}'}")
        if rc == 0:
            client.subscribe("robot/commands")
            print("[MQTT] Subscribed to robot/commands")

    def on_disconnect(client, ud, rc):
        global mqtt_ok
        mqtt_ok = False
        print(f"[MQTT] Disconnected (rc={rc})")

    def on_message(client, ud, msg):
        global serial_port
        try:
            cmd = msg.payload.decode("utf-8").strip().upper()
            print(f"[CMD] << {cmd}")
            if serial_port and serial_port.is_open:
                serial_port.write((cmd + "\n").encode())
                print(f"[CMD] >> Sent to Arduino: {cmd}")
            else:
                print("[CMD] Serial not available")
        except Exception as e:
            print(f"[CMD] Error: {e}")

    c.on_connect    = on_connect
    c.on_disconnect = on_disconnect
    c.on_message    = on_message
    return c

# ── Main ──────────────────────────────────────────────────────────
def main():
    global latest_packet, packet_count, history_buf

    print("=" * 52)
    print("  GPS Robot — Serial-MQTT Bridge + Cloud Server")
    print("=" * 52)

    load_history()

    # Start HTTP server thread
    t = threading.Thread(target=run_http_server, daemon=True)
    t.start()

    # Connect MQTT
    global mqtt_client
    mqtt_client = build_mqtt()
    try:
        mqtt_client.connect(MQTT_BROKER, MQTT_PORT, keepalive=60)
        mqtt_client.loop_start()
        print(f"[MQTT] Connecting to {MQTT_BROKER}...")
    except Exception as e:
        print(f"[MQTT] Could not connect: {e}. Running without MQTT.")

    # Open Serial
    try:
        global serial_port
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=2)
        serial_port = ser
        time.sleep(2)
        ser.reset_input_buffer()
        print(f"[SERIAL] Opened {SERIAL_PORT} at {BAUD_RATE} baud")
    except serial.SerialException as e:
        print(f"\n[ERROR] Serial: {e}")
        print("  Available ports:")
        for p in serial.tools.list_ports.comports():
            print(f"    {p.device} – {p.description}")
        print("\n  Fix: Close Arduino Serial Monitor, then retry.")
        sys.exit(1)

    print("\nBridge running. Open http://localhost:8080 to monitor.")
    print("Press Ctrl+C to stop.\n")
    errors = 0

    try:
        while True:
            try:
                if ser.in_waiting > 0:
                    raw = ser.readline().decode("utf-8", errors="replace").strip()
                    if not raw or raw.startswith("{\"status\""):
                        if raw:
                            print(f"[INFO] {raw}")
                        continue

                    try:
                        data = json.loads(raw)
                    except json.JSONDecodeError:
                        errors += 1
                        if errors <= 3:
                            print(f"[WARN] Bad JSON: {raw[:60]}")
                        continue

                    errors = 0
                    packet_count += 1
                    latest_packet = data

                    # Publish MQTT
                    if mqtt_ok:
                        mqtt_client.publish(MQTT_TOPIC, json.dumps(data), qos=0)

                    # Log to history
                    entry = data.copy()
                    entry["ts"] = datetime.now().isoformat()
                    history_buf.append(entry)

                    # Save every N packets
                    if packet_count % SAVE_EVERY_N == 0:
                        save_history()

                    # Console — convert everything to str first to avoid format errors
                    st   = str(data.get("state", "?"))
                    dist = f"{data.get('dist', 0):.1f}"
                    hdg  = f"{data.get('hdg',  0):.2f}"
                    v    = f"{data.get('v',    0):.2f}"
                    w    = f"{data.get('w',    0):.2f}"
                    lat  = f"{data.get('lat',  0):.6f}"
                    lng  = f"{data.get('lng',  0):.6f}"
                    gps  = "🛰" if data.get("gps") else "❌"
                    print(f"[{packet_count:05d}] {st:>5s} | "
                          f"dist={dist:>6s}cm | "
                          f"hdg={hdg:>6s}° | "
                          f"v={v} w={w} | "
                          f"{gps} {lat},{lng}")


            except serial.SerialException as e:
                print(f"[ERROR] Serial read: {e}")
                time.sleep(1)

            time.sleep(0.005)

    except KeyboardInterrupt:
        print("\n\nStopping Bridge...")
    finally:
        save_history()
        ser.close()
        mqtt_client.loop_stop()
        mqtt_client.disconnect()
        print(f"[DONE] {packet_count} packets | {len(history_buf)} records saved")

if __name__ == "__main__":
    main()
