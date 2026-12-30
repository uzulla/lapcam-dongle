"""Send made-up car data in the dongle's "obd" format (UDP 5006), to try lapcam's OSD without a car.

    python3 tools/fake-obd.py <lapcam's address> <seconds>
"""
import socket, sys, time, json, math
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
host, secs = sys.argv[1], float(sys.argv[2])
t0 = time.time(); seq = 0; fuel_l = trip_km = 0.0
while time.time() - t0 < secs:
    t = time.time() - t0
    w = 0.5 + 0.5 * math.sin(t / 2)
    pedal = max(0.0, math.cos(t / 1.5)) * 100
    maf = 5 + 60 * w
    lph = maf / 14.7 * 3600 / 745
    fuel_l += lph * 0.04 / 3600
    trip_km += (40 + 90 * w) * 0.04 / 3600
    j = {"type": "obd", "seq": seq, "proto": "can11/500", "car": "mazda-nc", "rpm": round(900 + 5600 * w),
         "speed_kmh": round(40 + 90 * w, 1), "pedal_pct": round(pedal, 1), "load_pct": 50.2, "coolant_c": 90, "intake_c": 25,
         "inj_ms": round(2 + 6 * w, 2), "maf_gps": round(maf, 2), "lambda": 0.998, "fuel_lph_raw": round(lph, 2), "fuel_lph": round(lph, 2),
         "fuel_l": round(fuel_l, 3), "trip_km": round(trip_km, 2), "batt_v": 14.1}
    if fuel_l > 0.001:
        j["km_per_l"] = j["km_per_l_1m"] = j["km_per_l_1h"] = round(trip_km / fuel_l, 1)
    s.sendto(json.dumps(j, separators=(",", ":")).encode(), (host, 5006)); seq += 1
    time.sleep(0.04)
