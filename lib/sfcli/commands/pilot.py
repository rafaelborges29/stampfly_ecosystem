"""
sf pilot - Fly the vehicle with an RC radio connected to the PC as a USB joystick
sf pilot - USB ジョイスティックとして PC に繋いだ RC 送信機で機体を操縦する

Reads an EdgeTX radio (e.g. RadioMaster Pocket in "USB Joystick (HID)" mode) from
/dev/input/jsN (Linux) and sends the vehicle's ESP-NOW ControlPacket (14 bytes,
protocol/spec/messages.yaml) over UDP to the vehicle's SoftAP at 50 Hz. The vehicle
treats this PC exactly like an ESP-NOW transmitter: the first packet while the vehicle
is Pairing binds it, and if the packets stop the normal link-loss failsafe acts.
EdgeTX 送信機（例: "USB Joystick (HID)" モードの RadioMaster Pocket）を /dev/input/jsN
（Linux）から読み、機体の ESP-NOW ControlPacket（14 バイト、protocol/spec/messages.yaml）を
UDP で機体の SoftAP へ 50 Hz で送る。機体はこの PC を ESP-NOW 送信機と全く同じに扱う:
Pairing 中の最初の電文でバインドし、電文が途切れれば通常のリンク断フェイルセーフが働く。

Vehicle setup (once): `wifi.mode` = 1 (SoftAP), then join the "StampFly-XXYY" WiFi
(password "stampfly"). 機体の準備（一度だけ）: `wifi.mode` = 1（SoftAP）にし、
"StampFly-XXYY" の WiFi（パスワード "stampfly"）に参加する。

Radio setup: channels 1-4 = AETR, channel 5 = ARM switch (2-pos), channel 6 = mode
switch (3-pos: STABILIZE / ALT_HOLD / POS_HOLD). Check with `sf pilot --show` first.
送信機の設定: ch1-4 = AETR、ch5 = ARM スイッチ（2 段）、ch6 = モードスイッチ（3 段:
STABILIZE / ALT_HOLD / POS_HOLD）。まず `sf pilot --show` で確認する。

ARM: the vehicle toggles arm on each ARM-bit press. This command turns the switch
LEVEL into presses, using the flight state from the 50 Hz telemetry broadcast
(UDP 5005): it presses only when the switch and the vehicle disagree, never without
fresh telemetry, and arms only with the throttle stick at the bottom.
ARM: 機体は ARM ビットが押されるたびに arm をトグルする。本コマンドはスイッチの「位置」を
押下に変換し、50 Hz テレメトリ（UDP 5005）の飛行状態を使う: スイッチと機体が食い違う
ときだけ押し、テレメトリが新しくなければ押さず、スロットルが最下段のときだけ arm する。
"""

import argparse
import glob
import os
import socket
import struct
import sys
import time

from ..utils import console, flight_recorder
from .telemetry import TELEM_PORT, _decode

COMMAND_NAME = "pilot"
COMMAND_HELP = "Fly with an RC radio connected to the PC as a USB joystick (UDP, SoftAP)"

VEHICLE_HOST = "192.168.10.1"    # SoftAP address (comm.cpp startSoftAp)
CONTROL_PORT = 8891              # Comm::kUdpControlPort
SEND_HZ = 50                     # CommTask polls the socket at 50 Hz
TELEM_STALE_S = 0.5              # matches the vehicle's link timeout
ARM_PRESS_S = 0.3                # ARM bit held this long per press
ARM_RETRY_S = 2.0                # wait between presses
THROTTLE_ARM_MAX = 0.05          # throttle stick must be below this to arm
RECORDER_WAIT_S = 2.0            # max wait for the flight recorder before arming

# ControlPacket flags (firmware/common/protocol/include/espnow_protocol.hpp)
FLAG_ARM = 0x01
FLAG_ALT_MODE = 0x08
FLAG_POS_MODE = 0x10
MODE_FLAGS = (0, FLAG_ALT_MODE, FLAG_POS_MODE)
MODE_NAMES = ("STABILIZE", "ALT_HOLD", "POS_HOLD")

# FlightState (sf_state/flight_state.hpp): ARMED_GROUND..FLIP are armed
ARMED_STATES = flight_recorder.ARMED_STATES
STATE_NAMES = ("INIT", "IDLE_GROUND", "IDLE_HELD", "ARMED_GROUND", "TAKEOFF",
               "FLYING", "LANDING", "FLIP", "THROW_READY", "THROW_CATCH")

# Linux joystick API event: u32 time [ms], s16 value, u8 type, u8 number
JS_EVENT = struct.Struct("<IhBB")
JS_EVENT_BUTTON = 0x01
JS_EVENT_AXIS = 0x02
JS_EVENT_INIT = 0x80


def register(subparsers: argparse._SubParsersAction) -> None:
    """Register pilot command with CLI / pilot コマンドを CLI に登録する"""
    parser = subparsers.add_parser(COMMAND_NAME, help=COMMAND_HELP, description=__doc__,
                                   formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--show", action="store_true",
                        help="Only show the joystick axes as the vehicle would get them")
    parser.add_argument("--js", default=None,
                        help="Joystick device (default: first /dev/input/js* found)")
    parser.add_argument("--host", default=VEHICLE_HOST,
                        help=f"Vehicle address (default: {VEHICLE_HOST})")
    parser.add_argument("--drone-mac", default=None,
                        help="Vehicle STA MAC (needed only for pairing; default: "
                             "derived from the SoftAP MAC in the ARP table)")
    parser.add_argument("--axes", default="0,1,2,3,4,5",
                        help="Joystick axis numbers for ail,ele,thr,rud,arm,mode "
                             "(default: 0,1,2,3,4,5)")
    parser.add_argument("--invert", default="",
                        help="Comma list of sticks to invert: ail,ele,thr,rud")
    parser.add_argument("--no-log", action="store_true",
                        help="do not record flights (default: each arm starts a background "
                             "`sf log wifi --flight` that saves to logs/ after disarm)")
    parser.set_defaults(func=run)


def find_joystick(path):
    """Return (path, name) of the joystick to use. / 使うジョイスティックを返す。"""
    paths = [path] if path else sorted(glob.glob("/dev/input/js*"))
    for js in paths:
        name_file = f"/sys/class/input/{os.path.basename(js)}/device/name"
        name = open(name_file).read().strip() if os.path.exists(name_file) else "?"
        return js, name
    return None, None


class Joystick:
    """Non-blocking reader of the Linux joystick API, axes scaled to [-1, 1].
    Linux ジョイスティック API のノンブロッキング読み取り。軸は [-1, 1]。"""

    def __init__(self, path):
        self.fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
        self.axes = {}
        self.last_event = time.monotonic()

    def poll(self):
        while True:
            try:
                data = os.read(self.fd, JS_EVENT.size * 64)
            except BlockingIOError:
                return
            for i in range(0, len(data) - JS_EVENT.size + 1, JS_EVENT.size):
                _t, value, kind, number = JS_EVENT.unpack_from(data, i)
                if kind & ~JS_EVENT_INIT == JS_EVENT_AXIS:
                    self.axes[number] = value / 32767.0
            self.last_event = time.monotonic()

    def axis(self, number):
        return max(-1.0, min(1.0, self.axes.get(number, 0.0)))


def drone_mac_tail(args, host):
    """Lower 3 bytes of the vehicle STA MAC, the ControlPacket address field.
    ESP32 gives the SoftAP the STA MAC + 1, so the gateway's ARP entry minus 1 works.
    機体 STA MAC の下位 3 バイト（ControlPacket の宛先欄）。ESP32 の SoftAP の MAC は
    STA MAC + 1 なので、ゲートウェイの ARP エントリから 1 引けばよい。"""
    if args.drone_mac:
        digits = args.drone_mac.replace(":", "").replace("-", "")
        return bytes.fromhex(digits[-6:])
    for line in open("/proc/net/arp").read().splitlines()[1:]:
        fields = line.split()
        if fields[0] == host and fields[3] != "00:00:00:00:00:00":
            ap_mac = int(fields[3].replace(":", ""), 16)
            return ((ap_mac - 1) & 0xFFFFFF).to_bytes(3, "big")
    return None


def stick_raw(value):
    """[-1, 1] → 12-bit wire value, 2048 = centre / [-1, 1] → 12 ビット値、2048 = 中央"""
    return max(0, min(4095, int(round(2048 + value * 2047))))


def control_packet(mac_tail, throttle, roll, pitch, yaw, flags):
    body = struct.pack("<3sHHHHBB", mac_tail, throttle, roll, pitch, yaw, flags, 0)
    return body + bytes([sum(body) & 0xFF])


def read_sticks(js, axes, invert):
    names = ("ail", "ele", "thr", "rud", "arm", "mode")
    value = {}
    for name, number in zip(names, axes):
        sign = -1.0 if name in invert else 1.0
        value[name] = sign * js.axis(number)
    return value


def show(js):
    console.info("Move every stick and switch. Expected: right stick right = roll +, "
                 "right stick forward = fwd +, throttle up = thr +, left stick right = "
                 "yaw +. Ctrl+C to stop.")
    while True:
        js.poll()
        line = "  ".join(f"a{n}:{js.axis(n):+.2f}" for n in sorted(js.axes))
        sys.stdout.write("\r" + line + " " * 8)
        sys.stdout.flush()
        time.sleep(0.05)


def run(args: argparse.Namespace) -> int:
    path, name = find_joystick(args.js)
    if path is None:
        console.error("No joystick found. Plug the radio in over USB and choose "
                      "'USB Joystick (HID)' on its screen.")
        return 1
    console.info(f"Joystick {path}: {name}")
    js = Joystick(path)
    if args.show:
        try:
            show(js)
        except KeyboardInterrupt:
            print()
        return 0

    axes = [int(a) for a in args.axes.split(",")]
    invert = {s for s in args.invert.split(",") if s}
    out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    telem = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    telem.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    if hasattr(socket, "SO_REUSEPORT"):
        telem.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
    telem.bind(("", TELEM_PORT))
    telem.setblocking(False)

    mac_tail = None
    state = None
    state_time = 0.0
    press_until = 0.0
    last_press = 0.0
    record_gate = None
    period = 1.0 / SEND_HZ
    next_send = time.monotonic()
    console.info(f"Sending to {args.host}:{CONTROL_PORT} at {SEND_HZ} Hz. "
                 "Flip ARM off and Ctrl+C to stop (the vehicle failsafes on silence).")
    try:
        while True:
            now = time.monotonic()
            js.poll()
            while True:
                try:
                    pkt = _decode(telem.recv(2048))
                except BlockingIOError:
                    break
                if pkt is not None:
                    state, state_time = pkt["mode"], now
            if mac_tail is None:
                mac_tail = drone_mac_tail(args, args.host)

            v = read_sticks(js, axes, invert)
            mode = 0 if v["mode"] < -0.33 else (1 if v["mode"] < 0.33 else 2)
            hold = mode > 0
            # Throttle: hold modes use the full stick (centre = hold height);
            # STABILIZE maps the bottom of a non-centring stick to zero thrust.
            # スロットル: ホールド系は全域（中央 = 高度保持）、STABILIZE は非センタリング
            # スティックの最下段をゼロ推力にする。
            thr01 = 0.5 * (v["thr"] + 1.0)
            throttle = stick_raw(v["thr"] if hold else thr01)

            # ARM switch level → press, only when it disagrees with fresh telemetry
            # ARM スイッチの位置 → 押下。新しいテレメトリと食い違うときだけ
            want_armed = v["arm"] > 0.0
            fresh = state is not None and now - state_time < TELEM_STALE_S
            armed = fresh and state in ARMED_STATES

            # Flight recorder: started when the switch asks to arm; the arm press
            # waits for its first data (at most RECORDER_WAIT_S) so the log has
            # the whole flight. utils/flight_recorder.py
            # フライトレコーダ: スイッチが ARM を求めたら起動し、ARM の押下は最初の
            # データを（最大 RECORDER_WAIT_S）待つので、ログに全飛行が入る。
            if not want_armed:
                record_gate = None
            elif not armed and record_gate is None and not args.no_log:
                print()
                flight_recorder.start(args.host, 0.0)
                record_gate = now + RECORDER_WAIT_S
            recording = (record_gate is None or now >= record_gate
                         or flight_recorder.is_ready())

            if (fresh and want_armed != armed and now >= press_until
                    and now - last_press > ARM_RETRY_S
                    and (armed or (thr01 < THROTTLE_ARM_MAX and recording))):
                press_until = now + ARM_PRESS_S
                last_press = now
            flags = MODE_FLAGS[mode] | (FLAG_ARM if now < press_until else 0)

            if now >= next_send and mac_tail is not None:
                packet = control_packet(mac_tail, throttle, stick_raw(v["ail"]),
                                        stick_raw(-v["ele"]), stick_raw(v["rud"]), flags)
                out.sendto(packet, (args.host, CONTROL_PORT))
                next_send += period
                if next_send < now:
                    next_send = now + period
            elif mac_tail is None and now >= next_send:
                # Any datagram makes the PC ARP the vehicle, revealing its MAC
                # 何か送れば PC が機体を ARP し、MAC が分かる
                out.sendto(b"\0", (args.host, CONTROL_PORT))
                next_send = now + 0.2

            state_name = (STATE_NAMES[state] if fresh and state < len(STATE_NAMES)
                          else "NO TELEMETRY")
            hint = ""
            if want_armed and not armed and thr01 >= THROTTLE_ARM_MAX:
                hint = "  (lower throttle to arm)"
            if js.axes == {}:
                hint = "  (no joystick input yet)"
            sys.stdout.write(f"\r{state_name:<13} {MODE_NAMES[mode]:<9} "
                             f"thr {thr01:4.2f} ail {v['ail']:+.2f} ele {v['ele']:+.2f} "
                             f"rud {v['rud']:+.2f} arm {'ON ' if want_armed else 'OFF'}"
                             f"{hint}" + " " * 10)
            sys.stdout.flush()
            time.sleep(0.005)
    except KeyboardInterrupt:
        print()
        console.info("Stopped sending; the vehicle's link-loss failsafe takes over.")
    return 0
