#!/usr/bin/env python3
import os, argparse, json, socket, time, glob, serial, csv, threading, re
from datetime import datetime
from dronekit import connect, VehicleMode, LocationGlobalRelative
import math

LOG_DIR = "logs"

# shared latest sensor+GPS data (updated in telemetry)
current_data = None  # will be dict with keys timestamp, latitude, longitude, methane_ppm

# Utility: compute equirectangular distance
def get_distance_meters(a, b):
    dlat = math.radians(b.lat - a.lat)
    dlon = math.radians(b.lon - a.lon)
    avg_lat = math.radians((a.lat + b.lat) / 2.0)
    R = 6371000.0
    x = dlon * math.cos(avg_lat)
    y = dlat
    return R * math.hypot(x, y)

# Arduino helpers
def find_arduino_port():
    ports = glob.glob('/dev/ttyACM*') + glob.glob('/dev/ttyUSB*')
    return ports[0] if ports else None


def parse_arduino(line):
    # Debug: show the raw Arduino output
    print(f"RAW ARDUINO LINE: {line!r}")
    m = re.search(r'raw[:=]?\s*(\d+).*?voltage[:=]?\s*([0-9]*\.?[0-9]+)', line, re.IGNORECASE)
    if not m:
        parts = line.split()
        print(f"Parsed parts: {parts}")
        raise ValueError(f"Cannot parse Arduino line: {line}")
    return int(m.group(1)), float(m.group(2))


def calibrate(voltage):
    return voltage


def iso_timestamp():
    return datetime.utcnow().isoformat(timespec='microseconds') + 'Z'

# Pixhawk connect, arm & guided mode
def arm_and_connect(conn_str):
    print(f"[Pi] Connecting to Pixhawk on {conn_str}…")
    vehicle = connect(conn_str, baud=57600, wait_ready=False)
    print("[Pi] Waiting for armable, EKF & GPS fix…")
    while not (vehicle.is_armable and vehicle.ekf_ok and vehicle.gps_0.fix_type >= 3):
        print(f"  armable={vehicle.is_armable}, ekf_ok={vehicle.ekf_ok}, gps_fix={vehicle.gps_0.fix_type}")
        time.sleep(1)
    print("[Pi] Setting mode GUIDED and arming…")
    vehicle.mode = VehicleMode('GUIDED')
    while vehicle.mode.name != 'GUIDED': time.sleep(0.5)
    vehicle.armed = True
    while not vehicle.armed: time.sleep(0.5)
    print("[Pi] Vehicle is GUIDED and armed.")
    return vehicle

# Telemetry thread: continuously send sensor+GPS JSON to MATLAB and update current_data
def telemetry_loop(conn, vehicle, ser):
    global current_data
    while True:
        raw = ser.readline().decode('ascii', errors='ignore').strip()
        if not raw:
            time.sleep(0.1)
            continue
        try:
            gas_raw, gas_volt = parse_arduino(raw)
        except Exception:
            continue
        loc = vehicle.location.global_frame
        packet = {
            'timestamp': iso_timestamp(),
            'latitude': loc.lat,
            'longitude': loc.lon,
            'methane_ppm': round(calibrate(gas_volt), 3)
        }
        current_data = packet
        # include raw/volt in sent packet
        full_packet = packet.copy()
        full_packet['gas_raw'] = gas_raw
        full_packet['gas_voltage_V'] = round(gas_volt, 3)
        try:
            conn.sendall((json.dumps(full_packet) + "\n").encode('utf8'))
        except:
            break
        time.sleep(1)

# Command thread: read waypoints, send to vehicle, wait for arrival and log
def command_loop(conn, vehicle, writer, csv_file, tgt_alt=10):
    buf = ''
    tgt = None
    arrival_sent = False
    tolerance = 2  # meters

    while True:
        try:
            data = conn.recv(1024).decode('utf8')
        except socket.timeout:
            data = None
        if data:
            buf += data

        while '\n' in buf:
            line, buf = buf.split('\n', 1)
            if not line:
                continue
            try:
                msg = json.loads(line)
            except ValueError:
                continue
            # skip telemetry msgs
            if 'timestamp' in msg and 'gas_raw' in msg:
                continue
            if 'latitude' not in msg or 'longitude' not in msg:
                continue
            next_lat = float(msg['latitude'])
            next_lon = float(msg['longitude'])
            print(f"[Pi] → Received CMD: {next_lat:.6f},{next_lon:.6f}")
            # ensure GUIDED & armed
            if vehicle.mode.name != 'GUIDED':
                vehicle.mode = VehicleMode('GUIDED')
                while vehicle.mode.name != 'GUIDED': time.sleep(0.5)
            if not vehicle.armed:
                vehicle.armed = True
                while not vehicle.armed: time.sleep(0.5)

            tgt = LocationGlobalRelative(next_lat, next_lon, tgt_alt)
            vehicle.simple_goto(tgt)
            print(f"[Pi] simple_goto → {next_lat:.6f},{next_lon:.6f}")
            arrival_sent = False

        if tgt is not None:
            dist = get_distance_meters(vehicle.location.global_frame, tgt)
            print(f"[Pi] dist to target: {dist:.2f} m")
            if dist <= tolerance and not arrival_sent:
                if current_data:
                    writer.writerow([
                        current_data['timestamp'],
                        f"{current_data['latitude']:.6f}",
                        f"{current_data['longitude']:.6f}",
                        f"{current_data['methane_ppm']:.3f}"
                    ])
                    csv_file.flush()
                    print(f"[Pi] Logged arrival at {current_data['timestamp']}")
                try:
                    conn.sendall((json.dumps({'arrived': True}) + "\n").encode('utf8'))
                    print("[Pi] Sent arrival confirmation to MATLAB")
                except Exception as e:
                    print(f"[Pi] ERROR sending arrival: {e}")
                arrival_sent = True
                tgt = None

        time.sleep(0.1)

# Main server setup
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--connect', required=True)
    parser.add_argument('--port', type=int, default=65432)
    parser.add_argument('--ard-baud', type=int, default=9600)
    args = parser.parse_args()

    os.makedirs(LOG_DIR, exist_ok=True)
    fname = datetime.now().strftime("gps_methane_%Y%m%d_%H%M%S.csv")
    path = os.path.join(LOG_DIR, fname)
    csv_file = open(path, 'w', newline='')
    writer = csv.writer(csv_file)
    writer.writerow(["timestamp", "latitude", "longitude", "methane_ppm"] )
    print(f"📄 Logging to {path}\n  (Ctrl-C to stop)\n")

    vehicle = arm_and_connect(args.connect)
    ard_port = find_arduino_port()
    if not ard_port:
        raise RuntimeError("No Arduino found on /dev/ttyACM* or /dev/ttyUSB*")
    ser = serial.Serial(ard_port, args.ard_baud, timeout=2)
    print(f"[Pi] Arduino on {ard_port} @ {args.ard_baud} baud")

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.bind(("", args.port)); srv.listen(1)
    print(f"[Pi] Listening on port {args.port}…")
    conn, addr = srv.accept(); conn.settimeout(0.2)
    print(f"[Pi] MATLAB connected from {addr}")

    raw0 = ser.readline().decode('ascii', errors='ignore').strip()
    try:
        gas_raw, gas_volt = parse_arduino(raw0)
    except Exception:
        gas_raw = gas_volt = None
    loc0 = vehicle.location.global_frame
    init_pkt = {
        'timestamp': iso_timestamp(),
        'latitude': loc0.lat,
        'longitude': loc0.lon,
        'gas_raw': gas_raw,
        'gas_voltage_V': round(gas_volt, 3) if gas_volt else None,
        'methane_ppm': round(calibrate(gas_volt), 3) if gas_volt else None
    }
    conn.sendall((json.dumps(init_pkt) + "\n").encode('utf8'))
    
    # ▼ Log START coordinates once at the top of the CSV
    writer.writerow([init_pkt['timestamp'], f"{loc0.lat:.6f}", f"{loc0.lon:.6f}", "" ]); csv_file.flush()

    threading.Thread(target=telemetry_loop, args=(conn, vehicle, ser), daemon=True).start()
    threading.Thread(target=command_loop, args=(conn, vehicle, writer, csv_file), daemon=True).start()

    try:
        while True: time.sleep(1)
    except KeyboardInterrupt:
        print("Shutting down...")
    finally:
        csv_file.close()
        ser.close(); conn.close(); srv.close(); vehicle.close()

if __name__ == '__main__':
    main()
