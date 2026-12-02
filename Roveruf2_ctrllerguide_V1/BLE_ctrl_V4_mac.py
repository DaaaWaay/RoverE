#!/usr/bin/env python3
"""macOS keyboard controller; install bleak before running."""
import asyncio
import struct
import time
import argparse
import sys
import os
import termios
import tty
import select
from bleak import BleakScanner, BleakClient


# Keyboard increments and command send interval.
THROTTLE_STEP = 100

STEER_STEP = 200

SEND_INTERVAL = 0.05


SERVICE_UUID = "12345678-1234-1234-1234-1234567890ab"
CMD_UUID     = "12345678-1234-1234-1234-1234567890ac"
ACK_UUID     = "12345678-1234-1234-1234-1234567890ad"

MAGIC_CMD   = b'RV'
MAGIC_ACK   = b'RA'
VER         = 1

FLAG_ENABLE = 0x01
FLAG_BRAKE  = 0x02

CMD_FMT  = '<2sBBIhhH'
ACK_FMT  = '<2sBBIhhI'
CMD_SIZE = struct.calcsize(CMD_FMT)
ACK_SIZE = struct.calcsize(ACK_FMT)

def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if (crc & 0x8000) else (crc << 1)
        crc &= 0xFFFF
    return crc

# Encode the original 14-byte command with CRC.
def build_cmd(seq, left, right, enable=True, brake=False):
    flags = (FLAG_ENABLE if enable else 0) | (FLAG_BRAKE if brake else 0)
    body = struct.pack('<2sBBIhh',
                       MAGIC_CMD, VER, flags, seq,
                       max(-1000, min(1000, left)),
                       max(-1000, min(1000, right)))
    return body + struct.pack('<H', crc16_ccitt(body))

def parse_ack(data):
    if len(data) < ACK_SIZE:
        return None
    magic, ver, status, seq_echo, app_l, app_r, t_us = struct.unpack(ACK_FMT, data[:ACK_SIZE])
    if magic != MAGIC_ACK or ver != VER:
        return None
    return dict(status=status, seq_echo=seq_echo,
                app_left=app_l, app_right=app_r, t_us=t_us)

_old_terminal_settings = None

def setup_keyboard():
    global _old_terminal_settings
    if sys.stdin.isatty():
        _old_terminal_settings = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())

def restore_keyboard():
    global _old_terminal_settings
    if _old_terminal_settings is not None and sys.stdin.isatty():
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, _old_terminal_settings)
        _old_terminal_settings = None

def get_key():
    if not sys.stdin.isatty() or not select.select([sys.stdin], [], [], 0)[0]:
        return ''
    ch = os.read(sys.stdin.fileno(), 1)
    if ch == b'\x1b':
        seq = b''
        for _ in range(2):
            if select.select([sys.stdin], [], [], 0.01)[0]:
                seq += os.read(sys.stdin.fileno(), 1)
        return {b'[A':'UP', b'[B':'DOWN', b'[D':'LEFT', b'[C':'RIGHT'}.get(seq, '')
    return ch.decode('ascii', errors='ignore')

last_ack  = None
ack_times = {}
ack_count = 0

# Track ACK round-trip time.
def ack_handler(_, data):
    global last_ack, ack_count
    ack = parse_ack(bytes(data))
    if ack:
        send_t = ack_times.pop(ack['seq_echo'], None)
        ack['rtt_ms'] = (time.monotonic() - send_t) * 1000 if send_t else -1.0
        last_ack = ack
        ack_count += 1

def mix(throttle, steer):
    # Negative throttle means forward; positive steer means left.
    if throttle == 0:
        left  = max(-1000, min(1000,  steer))
        right = max(-1000, min(1000, -steer))
    else:
        t = abs(throttle)
        s = abs(steer)
        inner = int(t * (1.0 - s / 1000.0))
        outer = t

        if throttle < 0:
            if steer > 0:
                left, right = -inner, -outer
            elif steer < 0:
                left, right = -outer, -inner
            else:
                left = right = -t
        else:
            if steer > 0:
                left, right = inner, outer
            elif steer < 0:
                left, right = outer, inner
            else:
                left = right = t

        left  = max(-1000, min(1000, left))
        right = max(-1000, min(1000, right))
    return left, right

async def run(device_name, interval):
    global last_ack, ack_count
    last_ack, ack_count = None, 0
    ack_times.clear()
    print(f"Scanning for {device_name}...")
    device = await BleakScanner.find_device_by_name(device_name, timeout=10.0)
    if not device:
        print("Device not found. Check Pico power and Bluetooth permissions.")
        return
    async with BleakClient(device) as client:
        seq, throttle, steer = 0, 0, 0
        brake = True
        last_display = 0.0
        subscribed = False
        try:
            await client.start_notify(ACK_UUID, ack_handler)
            subscribed = True
            # Send neutral first; require a fresh neutral command after reconnect.
            # 连接后先发送零油门指令。
            await client.write_gatt_char(CMD_UUID, build_cmd(seq,0,0,False,True), response=False)
            seq += 1
            await asyncio.sleep(interval)
            print("W/S/arrows: throttle | A/D/arrows: steer | 1-9: gear | T: launch | SPACE: stop | Q: quit")
            while client.is_connected:
                k = get_key()
                if k in ('q','Q','\x03'): break
                if k in ('w','W','UP'):
                    throttle = max(-1000, throttle-THROTTLE_STEP); brake=False
                elif k in ('s','S','DOWN'):
                    throttle = min(1000, throttle+THROTTLE_STEP); brake=False
                elif k in ('a','A','LEFT'):
                    steer = min(1000, steer+STEER_STEP); brake=False
                elif k in ('d','D','RIGHT'):
                    steer = max(-1000, steer-STEER_STEP); brake=False
                elif k == ' ':
                    throttle=steer=0; brake=True
                elif k and k in '123456789':
                    throttle = int(k)*100*(1 if throttle>0 else -1); brake=False
                elif k in ('t','T'):
                    throttle=-1000; steer=0; brake=False
                # If firmware requires rearming, reset the local command as well.
                if last_ack and last_ack['status']==2:
                    throttle=steer=0; brake=True
                left,right = mix(throttle,steer)
                now=time.monotonic()
                # Bound outstanding ACK tracking even when notifications are lost.
                for expired in [n for n,t in ack_times.items() if now-t>2.0]:
                    ack_times.pop(expired,None)
                ack_times[seq]=now
                await client.write_gatt_char(CMD_UUID,build_cmd(seq,left,right,not brake,brake),response=False)
                seq=(seq+1)&0xffffffff
                if now-last_display>=0.1:
                    last_display=now
                    if last_ack:
                        status={0:'OK',1:'LINK_LOST',2:'NEUTRAL_REQUIRED',3:'WIRING_LOCK'}.get(last_ack['status'],'UNKNOWN')
                        print(f"\rL={last_ack['app_left']:+5d} R={last_ack['app_right']:+5d} RTT={last_ack['rtt_ms']:5.1f}ms {status:16s} ACK={ack_count}   ",end='',flush=True)
                    else: print("\rWaiting for ACK...",end='',flush=True)
                await asyncio.sleep(interval)
        finally:
            # Best-effort stop on normal exit, Ctrl+C or exception. Firmware timeout remains essential.
            # 退出时尽力发送停止指令；不能替代 Pico 端失联保护。
            if client.is_connected:
                try:
                    await asyncio.wait_for(client.write_gatt_char(CMD_UUID,build_cmd(seq,0,0,False,True),response=False),0.2)
                except Exception as exc:
                    print(f"\nStop write failed: {exc}")
                if subscribed:
                    try: await client.stop_notify(ACK_UUID)
                    except Exception: pass
            print(f"\nDisconnected. ACK count: {ack_count}")

def main():
    parser=argparse.ArgumentParser(description='Four-wheel Rover BLE controller')
    parser.add_argument('--name',default='ROVER_BLE')
    parser.add_argument('--interval',type=float,default=SEND_INTERVAL)
    args=parser.parse_args()
    if not 0.01 <= args.interval <= 0.1:
        parser.error('interval must be 0.01..0.1 seconds')
    setup_keyboard()
    try:
        asyncio.run(run(args.name,args.interval))
    except KeyboardInterrupt:
        print("\nInterrupted")
    finally:
        restore_keyboard()

if __name__=='__main__':
    main()
