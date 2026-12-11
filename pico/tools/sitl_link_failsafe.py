#!/usr/bin/env python3
"""End-to-end check of the light controller's link failsafe idea in SITL.

A stand-in for the light controller sends GCS heartbeats (sysid 255, compid
240) at 1 Hz, as light_bridge does while Wi-Fi is good, then stops. Expect
"GCS Failsafe" and RTL when home is set, LAND when it isn't.

  sitl_link_failsafe.py home      # GPS on: GUIDED takeoff, then stop heartbeats -> RTL
  sitl_link_failsafe.py nohome    # GPS off: STABILIZE with RC on udp 5501 -> LAND

Start ArduCopter SITL first, from a scratch directory, and keep it running:
  arducopter --model quad --home -35.363261,149.165230,584,353 -I0 \
      --defaults <ardupilot>/Tools/autotest/default_params/copter.parm
For nohome, add SIM_GPS1_ENABLE 0 in a second --defaults file. The script
sets FS_GCS_ENABLE 1, FS_GCS_TIMEOUT 3, FS_OPTIONS 0 and ARMING_CHECK 0
(SITL only).
"""
import socket, struct, sys, threading, time
from pymavlink import mavutil

case = sys.argv[1]
m = mavutil.mavlink_connection('tcp:127.0.0.1:5760', source_system=200, source_component=1)
m.wait_heartbeat(timeout=60)
print('SITL up, sysid', m.target_system)

beat = True
t0 = time.time()
log = []


def bridge():
    hb = mavutil.mavlink.MAVLink(None, srcSystem=255, srcComponent=240)
    while True:
        if beat:
            m.write(hb.heartbeat_encode(6, 8, 0, 0, 4).pack(hb))
        time.sleep(1)


rc = [1500, 1500, 1000, 1500] + [1000] * 12
rcsock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)


def rc_feed():
    while True:
        rcsock.sendto(struct.pack('<16H', *rc), ('127.0.0.1', 5501))
        time.sleep(0.05)


threading.Thread(target=bridge, daemon=True).start()
threading.Thread(target=rc_feed, daemon=True).start()


def pump(secs, until=None):
    end = time.time() + secs
    while time.time() < end:
        x = m.recv_match(blocking=True, timeout=0.5)
        if not x:
            continue
        if x.get_type() == 'STATUSTEXT':
            line = '%6.1f %s' % (time.time() - t0, x.text)
            print('  >', line); log.append(line)
        if until and until(x):
            return x
    return None


def setp(name, val):
    m.mav.param_set_send(m.target_system, 1, name.encode(), float(val), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    pump(0.5)


def mode(name):
    m.set_mode(m.mode_mapping()[name])
    pump(1)


def alt():
    x = pump(2, lambda x: x.get_type() == 'GLOBAL_POSITION_INT')
    return x.relative_alt / 1000 if x else float('nan')


for k, v in [('FS_GCS_ENABLE', 1), ('FS_GCS_TIMEOUT', 3), ('FS_OPTIONS', 0), ('ARMING_CHECK', 0)]:
    setp(k, v)
m.mav.request_data_stream_send(m.target_system, 1, 0, 4, 1)

if case == 'home':
    pump(60, lambda x: x.get_type() == 'STATUSTEXT' and 'is using GPS' in x.text)
    pump(5)
    mode('GUIDED')
    for _ in range(10):
        m.arducopter_arm()
        if pump(3, lambda x: x.get_type() == 'HEARTBEAT' and x.get_srcSystem() == m.target_system and x.base_mode & 128): break
    x = pump(5, lambda x: x.get_type() == 'HOME_POSITION')
    m.mav.command_long_send(m.target_system, 1, mavutil.mavlink.MAV_CMD_GET_HOME_POSITION, 0, 0, 0, 0, 0, 0, 0, 0)
    print('home:', 'set' if pump(3, lambda x: x.get_type() == 'HOME_POSITION') else 'not reported')
    m.mav.command_long_send(m.target_system, 1, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, 10)
    pump(12)
else:
    pump(15)
    mode('STABILIZE')
    m.arducopter_arm(); pump(2)
    rc[2] = 1700; pump(4)
    rc[2] = 1500; pump(3)

hb = pump(2, lambda x: x.get_type() == 'HEARTBEAT' and x.get_srcSystem() == m.target_system)
print('before: mode %s armed %s alt %.1f m' % (mavutil.mode_string_v10(hb), bool(hb.base_mode & 128), alt()))
print('--- stopping bridge heartbeats at %.1f s' % (time.time() - t0))
beat = False
stop_t = time.time()
got = pump(10, lambda x: x.get_type() == 'HEARTBEAT' and x.get_srcSystem() == m.target_system
           and mavutil.mode_string_v10(x) in ('RTL', 'LAND'))
if got:
    print('RESULT: mode %s %.1f s after the heartbeats stopped' % (mavutil.mode_string_v10(got), time.time() - stop_t))
else:
    print('RESULT: no failsafe mode change within 10 s')
pump(4)
print('alt now %.1f m' % alt())
