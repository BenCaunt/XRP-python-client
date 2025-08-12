#!/usr/bin/env python3
import argparse, socket, struct, time, sys
from math import sin

PORT = 3540

# Tags
TAG_MOTOR  = 0x12
TAG_SERVO  = 0x13
TAG_DIO    = 0x14
TAG_ANALOG = 0x15
TAG_GYRO   = 0x16
TAG_ACCEL  = 0x17
TAG_ENCODER= 0x18

def be_u16(n): return struct.pack('>H', n & 0xFFFF)
def be_f32(x): return struct.pack('>f', float(x))

def clamp(x, lo, hi): return lo if x < lo else hi if x > hi else x

def build_packet(seq, enabled, motors=None, servos=None, dio=None):
    """
    Build a PC->XRP control packet.
    motors: dict {channel:int -> value in [-1,1]}
    servos: dict {channel:int -> pos in [0,1]}
    dio:    dict {id:int -> bool}
    """
    tags = bytearray()

    if motors:
        for ch, val in sorted(motors.items()):
            val = clamp(val, -1.0, 1.0)
            payload = bytes([TAG_MOTOR, ch & 0xFF]) + be_f32(val)
            tags += bytes([len(payload)]) + payload

    if servos:
        for ch, pos in sorted(servos.items()):
            pos = clamp(pos, 0.0, 1.0)
            payload = bytes([TAG_SERVO, ch & 0xFF]) + be_f32(pos)
            tags += bytes([len(payload)]) + payload

    if dio:
        for did, v in sorted(dio.items()):
            payload = bytes([TAG_DIO, did & 0xFF, 1 if v else 0])
            tags += bytes([len(payload)]) + payload

    header = be_u16(seq) + bytes([1 if enabled else 0])
    return header + tags

def parse_xrp_packet(data):
    """Parse an XRP->PC packet into a dict."""
    if len(data) < 3:
        return None
    seq = struct.unpack('>H', data[:2])[0]
    # ctrl byte from XRP is 0; not meaningful to us
    i = 3
    out = {
        'seq': seq,
        'encoders': {},   # id -> {'count': int, 'period': float or None}
        'dio': {},        # id -> bool
        'gyro': None,     # {'rate':(x,y,z), 'angle':(x,y,z)}
        'accel': None,    # (x,y,z)
        'analog': {}      # id -> voltage
    }
    while i < len(data):
        if i+1 > len(data): break
        size = data[i]
        j = i + 1
        end = j + size
        if end > len(data): break
        tag = data[j]
        payload = data[j+1:end]

        if tag == TAG_GYRO and len(payload) == 24:
            vals = struct.unpack('>6f', payload)
            out['gyro'] = {'rate': vals[0:3], 'angle': vals[3:6]}
        elif tag == TAG_ACCEL and len(payload) == 12:
            out['accel'] = struct.unpack('>3f', payload)
        elif tag == TAG_DIO and len(payload) >= 2:
            did = payload[0]
            out['dio'][did] = (payload[1] == 1)
        elif tag == TAG_ENCODER and len(payload) >= 5:
            eid = payload[0]
            count = struct.unpack('>i', payload[1:5])[0]
            period = None
            if len(payload) >= 13:
                pn, pd = struct.unpack('>II', payload[5:13])
                forward = (pn & 1) == 1
                period = ((pn >> 1) / pd) if pd != 0 else None
                if period is not None and not forward:
                    period = -period
            out['encoders'][eid] = {'count': count, 'period': period}
        elif tag == TAG_ANALOG and len(payload) == 5:
            aid = payload[0]
            (voltage,) = struct.unpack('>f', payload[1:5])
            out['analog'][aid] = voltage

        i = end

    return out

def main():
    ap = argparse.ArgumentParser(description="Minimal XRP UDP client")
    ap.add_argument('--host', default='192.168.42.1', help='XRP IP (default: 192.168.42.1)')
    ap.add_argument('--hz', type=float, default=50.0, help='control rate (default: 50 Hz)')
    ap.add_argument('--seconds', type=float, default=0, help='stop after N seconds (0 = run forever)')
    args = ap.parse_args()

    period = 1.0 / args.hz
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    # connect gives us a fixed local port and allows recv() without specifying src
    sock.connect((args.host, PORT))
    sock.settimeout(0.0)

    seq = 0
    t0 = time.perf_counter()
    next_send = t0

    print("Connected (UDP) to {}:{}".format(args.host, PORT))
    print("Ctrl-C to stop")

    try:
        while True:
            now = time.perf_counter()
            if args.seconds and (now - t0) > args.seconds:
                break

            # --- Compose simple demo command: gentle forward arc ---
            # Tip: invert right motor if you want + to mean "forward" on both sides.
            phase = now - t0
            left  = 0.3 + 0.2*sin(phase*0.7)
            right = -(0.3 + 0.2*sin(phase*0.7))  # invert right side mechanically
            pkt = build_packet(seq, enabled=True, motors={0: left, 1: right})
            sock.send(pkt)
            seq = (seq + 1) & 0xFFFF

            # --- Drain telemetry (nonblocking) ---
            # XRP replies to our source port; multiple packets may be queued.
            while True:
                try:
                    data = sock.recv(4096)
                except BlockingIOError:
                    break
                except Exception as e:
                    print("recv error:", e, file=sys.stderr)
                    break
                telem = parse_xrp_packet(data)
                if telem:
                    # Print a compact one-line summary
                    enc0 = telem['encoders'].get(0, {})
                    enc1 = telem['encoders'].get(1, {})
                    yaw  = telem['gyro']['angle'][2] if telem['gyro'] else None
                    lf   = telem['analog'].get(0)
                    rf   = telem['analog'].get(1)
                    rng  = telem['analog'].get(2)
                    lf_str  = f"{lf:.2f}" if lf is not None else "NA"
                    rf_str  = f"{rf:.2f}" if rf is not None else "NA"
                    rng_str = f"{rng:.2f}" if rng is not None else "NA"
                    print(f"seq={telem['seq']:5}  enc0={enc0}  enc1={enc1}  yaw={yaw!s:>8}  refl=({lf_str},{rf_str})  rng={rng_str}")

            # --- pace loop / watchdog ---
            next_send += period
            sleep_for = next_send - time.perf_counter()
            if sleep_for > 0:
                time.sleep(sleep_for)
            else:
                # if we fell behind, realign
                next_send = time.perf_counter()

    except KeyboardInterrupt:
        pass
    finally:
        # Send a disable packet once on exit
        try:
            sock.send(build_packet(seq, enabled=False))
        except Exception:
            pass
        sock.close()

if __name__ == '__main__':
    main()
