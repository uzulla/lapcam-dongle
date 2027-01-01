"""Send made-up car data in the dongle's "obd" format (UDP 5006), to try lapcam's OSD without a car.

    python3 tools/fake-obd.py <lapcam's address> <seconds>
"""
import socket, sys, time, math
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
    # The NC's fifth gear turns 2975 rpm at 100 km/h; the made-up rpm fits no gear most of the time.
    kmh, rpm = 40 + 90 * w, round(900 + 5600 * w)
    ratios = [12858, 7741, 5453, 4100, 3337]
    gear = next((str(i + 1) for i, r in enumerate(ratios) if abs(rpm * 1870 * 60 / (kmh * 1000) - r) < r * 0.07), 'N')
    # Written out by hand: the dongle sends a fixed number of decimals ("1.500", not "1.5").
    text = (f'{{"type":"obd","seq":{seq},"proto":"can11/500","car":"mazda-nc","rpm":{round(900 + 5600 * w)},'
            f'"speed_kmh":{40 + 90 * w:.1f},"pedal_pct":{pedal:.1f},"load_pct":50.2,"coolant_c":90,"intake_c":25,'
            f'"inj_ms":{2 + 6 * w:.2f},"maf_gps":{maf:.2f},"lambda":0.998,"gear":"{gear}","fuel_lph_raw":{lph:.2f},"fuel_lph":{lph:.2f},'
            f'"fuel_l":{fuel_l:.3f},"fuel_l_1m":{min(fuel_l, lph / 60):.3f},"fuel_l_1h":{min(fuel_l, lph):.3f},'
            f'"trip_km":{trip_km:.2f}')
    if fuel_l > 0.001:
        text += f',"km_per_l":{trip_km / fuel_l:.1f}'
    text += ',"batt_v":14.1}'
    s.sendto(text.encode(), (host, 5006)); seq += 1
    time.sleep(0.04)
