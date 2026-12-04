#!/usr/bin/env bash
# Disable torque for SO101_1.14x joint 4 only (wrist_flex / servo ID 4).
set -euo pipefail

PORT="${PORT:-/dev/ttyACM0}"
BAUD="${BAUD:-1000000}"
PY="${SO101_VENV_PYTHON:-/home/HwHiAiUser/.conda/envs/gosim/bin/python}"

if [ ! -x "$PY" ]; then
  PY="${PYTHON:-python3}"
fi

"$PY" - "$PORT" "$BAUD" <<'PY'
import sys
import time

import serial

port = sys.argv[1]
baud = int(sys.argv[2])
servo_id = 4

INST_READ = 0x02
INST_WRITE = 0x03
ADDR_TORQUE_ENABLE = 40


def checksum(sid, length, inst, params):
    return (~((sid + length + inst + sum(params)) & 0xFF)) & 0xFF


def packet(sid, inst, params):
    length = len(params) + 2
    return bytes([0xFF, 0xFF, sid, length, inst, *params, checksum(sid, length, inst, params)])


def write_byte(ser, sid, addr, value):
    ser.reset_input_buffer()
    ser.write(packet(sid, INST_WRITE, [addr, value & 0xFF]))
    ser.flush()
    reply = ser.read(6)
    if len(reply) >= 5 and reply[4] != 0:
        raise RuntimeError(f"servo {sid} write error: {reply.hex()}")


def read_byte(ser, sid, addr):
    ser.reset_input_buffer()
    ser.write(packet(sid, INST_READ, [addr, 1]))
    ser.flush()
    reply = ser.read(7)
    if len(reply) != 7 or reply[0] != 0xFF or reply[1] != 0xFF or reply[2] != sid:
        raise RuntimeError(f"servo {sid} bad read reply: {reply.hex()}")
    if reply[4] != 0:
        raise RuntimeError(f"servo {sid} read error: {reply.hex()}")
    return reply[5]


with serial.Serial(port, baud, timeout=0.12) as ser:
    time.sleep(0.1)
    before = read_byte(ser, servo_id, ADDR_TORQUE_ENABLE)
    write_byte(ser, servo_id, ADDR_TORQUE_ENABLE, 0)
    time.sleep(0.05)
    after = read_byte(ser, servo_id, ADDR_TORQUE_ENABLE)

print(f"SO101_1.14x joint4 torque_enable: {before} -> {after}")
if after != 0:
    raise SystemExit("failed to disable joint4 torque")
PY
