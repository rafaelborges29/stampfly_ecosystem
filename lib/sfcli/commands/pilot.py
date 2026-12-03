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
MOVEMENTS into presses (ArmSwitch): OFF -> ON asks to arm, ON -> OFF asks to disarm,
and a press is sent only while the fresh flight state still disagrees with that
request. The flight state comes from the 50 Hz telemetry (UDP 5005), or, while the
flight recorder captures the Data Stream (the vehicle stops UDP 5005 then), from the
recorder's state file. It never presses without a fresh state, never while LANDING
(a press there is a DISARM, i.e. a motor cut in the air), retries only after
ARM_RETRY_S when the state shows the press did not take effect, and arms only with
the throttle stick at the bottom. A craft that disarmed by itself (emergency, landing)
is armed again only after the switch has gone OFF and back ON.
If the joystick is unplugged, the sticks are centred and NO packet is sent until it
is back, so the vehicle's link-loss failsafe acts; the ARM switch must then move again.
ARM: 機体は ARM ビットが押されるたびに arm をトグルする。本コマンドはスイッチの「動き」を
押下に変換する（ArmSwitch）: OFF -> ON は ARM、ON -> OFF は DISARM の要求で、新しい飛行状態が
まだ要求と食い違う間だけ押す。飛行状態は 50 Hz テレメトリ（UDP 5005）から、フライトレコーダが
Data Stream をキャプチャしている間（そのとき機体は UDP 5005 を止める）はレコーダの状態ファイル
から得る。新しい状態が無ければ押さず、LANDING の間は押さず（そこでの押下は DISARM、つまり空中の
モータ停止）、押下が効かなかったと状態が示すときだけ ARM_RETRY_S 後に押し直し、スロットルが最下段の
ときだけ arm する。機体が自ら DISARM した（非常停止・着陸）後は、スイッチを OFF から ON へ戻したとき
だけ再び arm する。
ジョイスティックが抜けたらスティックを中央にし、戻るまで電文を送らないので、機体のリンク断
フェイルセーフが働く。その後は ARM スイッチを動かし直す必要がある。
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
JS_REOPEN_S = 1.0                # retry opening a lost joystick this often
LANDING = 6                      # FlightState::LANDING: a press there would cut the motors
ARM, DISARM = "arm", "disarm"    # ArmSwitch requests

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
    An empty read (EOF) or a read error means the device is gone: it is closed,
    the axes are centred (`axes` empty) and `lost` is set; reopen() tries again.
    Linux ジョイスティック API のノンブロッキング読み取り。軸は [-1, 1]。空の読み（EOF）
    や読み取りエラーはデバイスが無くなったことを意味する: 閉じて軸を中央に（`axes` を空に）し、
    `lost` を立てる。reopen() で開き直す。"""

    def __init__(self, path):
        self.path = path
        self.fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
        self.axes = {}
        self.last_event = time.monotonic()
        self.lost = False
        self.reopen_at = 0.0

    def poll(self):
        while self.fd is not None:
            try:
                data = os.read(self.fd, JS_EVENT.size * 64)
            except BlockingIOError:
                return
            except OSError:
                data = b""   # unplugged (ENODEV) / 抜けた
            if not data:
                self._lose()
                return
            self.lost = False   # a (re)opened device is back once it delivers events / 再オープンしたデバイスはイベントが来て復帰
            for i in range(0, len(data) - JS_EVENT.size + 1, JS_EVENT.size):
                _t, value, kind, number = JS_EVENT.unpack_from(data, i)
                if kind & ~JS_EVENT_INIT == JS_EVENT_AXIS:
                    self.axes[number] = value / 32767.0
            self.last_event = time.monotonic()

    def _lose(self):
        """The device is gone: close it and centre the sticks. / デバイスが無い: 閉じて中央へ"""
        try:
            os.close(self.fd)
        except OSError:
            pass
        self.fd = None
        self.axes = {}
        self.lost = True

    def reopen(self, now):
        """Try to open the lost device again, every JS_REOPEN_S. It stays `lost` until
        poll() reads its first events (the driver sends the current positions on open).
        失ったデバイスを JS_REOPEN_S ごとに開き直す。poll() が最初のイベントを読むまで
        `lost` のまま（ドライバは開いたときに現在の位置を送る）。"""
        if not self.lost or self.fd is not None or now < self.reopen_at:
            return
        self.reopen_at = now + JS_REOPEN_S
        try:
            self.fd = os.open(self.path, os.O_RDONLY | os.O_NONBLOCK)
        except OSError:
            self.fd = None

    def axis(self, number):
        return max(-1.0, min(1.0, self.axes.get(number, 0.0)))


class ArmSwitch:
    """Turns the ARM switch's MOVEMENTS into presses of the vehicle's toggle ARM bit.
    OFF -> ON requests arming, ON -> OFF requests disarming; a request ends once the
    flight state shows it done. update() returns True when a press must start now.
    ARM スイッチの「動き」を、機体のトグル式 ARM ビットの押下に変換する。OFF -> ON は ARM、
    ON -> OFF は DISARM の要求で、飛行状態が実現を示せば要求は終わる。update() は今押下を
    始めるべきとき True を返す。"""

    def __init__(self):
        self.previous = None              # last known switch position / 最後に分かったスイッチ位置
        self.request = None               # ARM / DISARM / None
        self.last_press = -ARM_RETRY_S    # monotonic time of the last press / 最後の押下の時刻

    def forget(self):
        """Joystick lost: the switch position is unknown, no request stands.
        ジョイスティック喪失: スイッチ位置は不明、要求も無い。"""
        self.previous = None
        self.request = None

    def update(self, now, switch_on, state, throttle_low, recording):
        """`switch_on` None = position unknown; `state` None = no fresh flight state.
        `switch_on` None = 位置不明、`state` None = 新しい飛行状態なし。"""
        if switch_on is not None:
            if self.previous is not None and switch_on != self.previous:
                self.request = ARM if switch_on else DISARM
            self.previous = switch_on
        if state is None or self.request is None:
            return False
        armed = state in ARMED_STATES
        if armed == (self.request == ARM):
            self.request = None   # done / 実現した
            return False
        if now - self.last_press < ARM_RETRY_S:
            return False   # the last press may still be taking effect / 前の押下がまだ効く途中かもしれない
        if self.request == DISARM and state == LANDING:
            return False   # a press while LANDING cuts the motors; the landing disarms itself / 着陸が自ら DISARM する
        if self.request == ARM and not (throttle_low and recording):
            return False
        self.last_press = now
        return True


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
        if js.lost:
            print()
            console.error("Joystick lost (unplugged?)")
            return
        line = "  ".join(f"a{n}:{js.axis(n):+.2f}" for n in sorted(js.axes))
        sys.stdout.write("\r" + line + " " * 8)
        sys.stdout.flush()
        time.sleep(0.05)


def flight_state(telem_state, telem_age_s):
    """The vehicle's flight state, or None when no fresh source has it: the 50 Hz
    telemetry (UDP 5005), else the flight recorder's state file (the vehicle stops
    UDP 5005 while the recorder captures the Data Stream).
    機体の飛行状態。新しい情報源が無ければ None: 50 Hz テレメトリ（UDP 5005）、無ければ
    フライトレコーダの状態ファイル（レコーダが Data Stream をキャプチャする間、機体は
    UDP 5005 を止める）。"""
    if telem_state is not None and telem_age_s < TELEM_STALE_S:
        return telem_state
    return flight_recorder.latest_state(TELEM_STALE_S)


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
    telem_state = None
    telem_time = 0.0
    press_until = 0.0
    arm_switch = ArmSwitch()
    record_gate = None
    period = 1.0 / SEND_HZ
    next_send = time.monotonic()
    console.info(f"Sending to {args.host}:{CONTROL_PORT} at {SEND_HZ} Hz. "
                 "Flip ARM off and Ctrl+C to stop (the vehicle failsafes on silence).")
    try:
        while True:
            now = time.monotonic()
            js.poll()
            js.reopen(now)
            while True:
                try:
                    pkt = _decode(telem.recv(2048))
                except BlockingIOError:
                    break
                if pkt is not None:
                    telem_state, telem_time = pkt["mode"], now
            state = flight_state(telem_state, now - telem_time)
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

            # ARM switch movement → press (ArmSwitch). The position is unknown until the
            # joystick reports the ARM axis, and forgotten while the joystick is lost.
            # ARM スイッチの動き → 押下（ArmSwitch）。位置はジョイスティックが ARM 軸を報告する
            # まで不明で、ジョイスティックを失っている間は忘れる。
            if js.lost:
                arm_switch.forget()
            switch_on = v["arm"] > 0.0 if axes[4] in js.axes else None
            armed = state is not None and state in ARMED_STATES

            # Flight recorder: started when the switch asks to arm; the arm press
            # waits for its first data (at most RECORDER_WAIT_S) so the log has
            # the whole flight. utils/flight_recorder.py
            # フライトレコーダ: スイッチが ARM を求めたら起動し、ARM の押下は最初の
            # データを（最大 RECORDER_WAIT_S）待つので、ログに全飛行が入る。
            if not switch_on:
                record_gate = None
            elif arm_switch.request == ARM and not armed and record_gate is None and not args.no_log:
                print()
                flight_recorder.start(args.host, 0.0)
                record_gate = now + RECORDER_WAIT_S
            recording = (record_gate is None or now >= record_gate
                         or flight_recorder.is_ready())

            if arm_switch.update(now, switch_on, state, thr01 < THROTTLE_ARM_MAX, recording):
                press_until = now + ARM_PRESS_S
            flags = MODE_FLAGS[mode] | (FLAG_ARM if now < press_until else 0)

            # A lost joystick sends nothing: the vehicle's link-loss failsafe acts.
            # ジョイスティックを失ったら何も送らない: 機体のリンク断フェイルセーフが働く。
            if js.lost:
                pass
            elif now >= next_send and mac_tail is not None:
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

            state_name = (STATE_NAMES[state] if state is not None and state < len(STATE_NAMES)
                          else "NO TELEMETRY")
            hint = ""
            if switch_on and not armed and arm_switch.request is None:
                hint = "  (flip ARM off and on to arm)"
            elif arm_switch.request == ARM and thr01 >= THROTTLE_ARM_MAX:
                hint = "  (lower throttle to arm)"
            if js.axes == {}:
                hint = "  (no joystick input yet)"
            if js.lost:
                hint = "  JOYSTICK LOST - not sending, vehicle failsafe"
            sys.stdout.write(f"\r{state_name:<13} {MODE_NAMES[mode]:<9} "
                             f"thr {thr01:4.2f} ail {v['ail']:+.2f} ele {v['ele']:+.2f} "
                             f"rud {v['rud']:+.2f} arm {'ON ' if switch_on else 'OFF'}"
                             f"{hint}" + " " * 10)
            sys.stdout.flush()
            time.sleep(0.005)
    except KeyboardInterrupt:
        print()
        console.info("Stopped sending; the vehicle's link-loss failsafe takes over.")
    return 0
