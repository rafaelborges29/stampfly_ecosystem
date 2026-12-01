"""
Flight recorder - record every flight automatically over the WiFi Data Stream
フライトレコーダ - WiFi Data Stream で全フライトを自動記録する

`sf takeoff` and `sf pilot` start `sf log wifi --flight` as a background
process before the vehicle arms. That recorder captures the full 400 Hz Data
Stream (UDP 8890), waits for the vehicle to arm, keeps recording until it has
been disarmed for a short tail, then saves one bundle per flight in logs/.
A lock file keeps it to one recorder at a time; a ready file tells the
starter that data is flowing, so the takeoff is not sent before the
recording has begun.
`sf takeoff` と `sf pilot` は機体の ARM 前に `sf log wifi --flight` をバックグラウンド
プロセスとして起動する。このレコーダは 400 Hz の Data Stream（UDP 8890）を受信し、
ARM を待ち、DISARM 後の短い余白まで記録を続け、1 フライト 1 一式として logs/ に
保存する。ロックファイルでレコーダは同時に 1 つに限る。レディファイルでデータの
受信開始を起動側に伝え、記録開始前に離陸を送らないようにする。
"""

import os
import subprocess
import sys
import time
from pathlib import Path
from typing import Optional

from . import console, paths

# FlightState values that mean "armed" (flight_state.hpp): ARMED_GROUND,
# TAKEOFF, FLYING, LANDING, FLIP, THROW_READY, THROW_CATCH.
# 「ARM 中」を表す FlightState の値（flight_state.hpp）: ARMED_GROUND・TAKEOFF・
# FLYING・LANDING・FLIP・THROW_READY・THROW_CATCH。
ARMED_STATES = (3, 4, 5, 6, 7, 8, 9)

LOCK_NAME = ".flight_recorder.pid"       # pid of the running recorder / 実行中レコーダの pid
READY_NAME = ".flight_recorder.ready"    # exists once data flows / データ受信開始で作られる
OUTPUT_NAME = "flight_recorder.out"      # the recorder's console output / レコーダのコンソール出力

ARM_TIMEOUT_S = 60.0    # give up if the vehicle never arms / ARM されなければ諦める
DISARM_TAIL_S = 2.0     # keep recording this long after disarm / DISARM 後この時間は記録を続ける
MAX_FLIGHT_S = 900.0    # hard cap on one recording / 1 記録の上限


def log_dir() -> Path:
    """logs/ of the repository (created if missing).

    リポジトリの logs/（無ければ作る）
    """
    directory = paths.root() / "logs"
    directory.mkdir(parents=True, exist_ok=True)
    return directory


def _alive(pid: int) -> bool:
    """True if a process with this pid exists.

    この pid のプロセスが存在すれば True
    """
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


def running_pid() -> Optional[int]:
    """pid of the running recorder, or None (a stale lock is removed).

    実行中レコーダの pid。無ければ None（古いロックは消す）
    """
    lock = log_dir() / LOCK_NAME
    try:
        pid = int(lock.read_text().strip())
    except (FileNotFoundError, ValueError):
        return None
    if _alive(pid):
        return pid
    lock.unlink(missing_ok=True)
    (log_dir() / READY_NAME).unlink(missing_ok=True)
    return None


def is_ready() -> bool:
    """True once the running recorder receives data.

    実行中レコーダがデータを受信していれば True
    """
    return (log_dir() / READY_NAME).exists()


def claim() -> bool:
    """Called by the recorder itself: take the lock, False if another holds it.

    レコーダ自身が呼ぶ: ロックを取る。他が持っていれば False
    """
    if running_pid() not in (None, os.getpid()):
        return False
    (log_dir() / READY_NAME).unlink(missing_ok=True)
    (log_dir() / LOCK_NAME).write_text(str(os.getpid()))
    return True


def release() -> None:
    """Called by the recorder itself on exit: drop the lock and ready files.

    レコーダ自身が終了時に呼ぶ: ロックとレディファイルを消す
    """
    if running_pid() == os.getpid():
        (log_dir() / LOCK_NAME).unlink(missing_ok=True)
    (log_dir() / READY_NAME).unlink(missing_ok=True)


def start(ip: str, wait_s: float) -> bool:
    """Start the background recorder unless one is running; wait up to
    `wait_s` for its data. Returns True if a recorder is (now) receiving.

    レコーダが動いていなければバックグラウンドで起動し、データ受信を最大 `wait_s`
    待つ。レコーダが受信中（になった）なら True を返す
    """
    pid = running_pid()
    if pid is not None:
        console.info(f"Flight recorder already running (pid {pid})", prefix="LOG")
        return is_ready()

    output = open(log_dir() / OUTPUT_NAME, "w")
    process = subprocess.Popen(
        [sys.executable, "-m", "sfcli", "log", "wifi", "--flight", "--ip", ip],
        stdin=subprocess.DEVNULL, stdout=output, stderr=subprocess.STDOUT,
        start_new_session=True,  # survives the starter and its Ctrl-C / 起動側と Ctrl-C から独立
    )
    output.close()
    console.info(f"Flight recorder started (pid {process.pid}); the log is saved in "
                 "logs/ after landing", prefix="LOG")

    deadline = time.monotonic() + wait_s
    while time.monotonic() < deadline:
        if is_ready():
            return True
        if process.poll() is not None:
            console.warning(f"Flight recorder exited early; see logs/{OUTPUT_NAME}", prefix="LOG")
            return False
        time.sleep(0.05)
    if wait_s > 0:
        console.warning("Flight recorder has no data yet; continuing anyway", prefix="LOG")
    return False


class FlightEndDetector:
    """stop_check for UDPTelemetryCapture.capture(): ends the capture once the
    vehicle has armed and then stayed disarmed for DISARM_TAIL_S, or when it
    never armed within ARM_TIMEOUT_S. Also creates the ready file on the first
    data.
    UDPTelemetryCapture.capture() 用の stop_check: 機体が ARM し、その後
    DISARM_TAIL_S のあいだ DISARM が続いたら、または ARM_TIMEOUT_S 以内に ARM
    しなかったらキャプチャを終える。最初のデータでレディファイルも作る。
    """

    def __init__(self, phase_packet_id: int):
        self.phase_packet_id = phase_packet_id
        self.started = time.monotonic()
        self.flew = False            # the vehicle armed at least once / 一度でも ARM した
        self.disarmed_at = None      # monotonic time of the last disarm / 最後の DISARM の時刻
        self.ready = False
        self.state = None

    def __call__(self, capture) -> bool:
        now = time.monotonic()
        phases = capture.samples.get(self.phase_packet_id)
        if not phases:
            return now - self.started > ARM_TIMEOUT_S
        if not self.ready:
            (log_dir() / READY_NAME).touch()
            self.ready = True

        state = phases[-1]["flight_state"]
        if state != self.state:
            self.state = state
            console.print(f"  flight_state -> {state}")
        if state in ARMED_STATES:
            self.flew = True
            self.disarmed_at = None
            return False
        if not self.flew:
            return now - self.started > ARM_TIMEOUT_S
        if self.disarmed_at is None:
            self.disarmed_at = now
        return now - self.disarmed_at > DISARM_TAIL_S
