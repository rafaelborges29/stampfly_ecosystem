"""
hangar_log.py - Read a Hangar flight log (.hangarlog) and turn it into a
StampFly flight-log v1 bundle (`sf log import`).
Hangar のフライトログ（.hangarlog）を読み、StampFly フライトログ v1 一式に
変換する（`sf log import` のバックエンド）。

Hangar (a desktop ground-control app) records every datagram it received
from the vehicle, exactly as it arrived, with its arrival time. Its Data
Stream datagrams (UDP 8890) are the same packets `sf log wifi` receives, so
they go through UDPTelemetryCapture._process_datagram() -- the entry point
of capture()'s own receive loop -- and save_bundle() writes the bundle. The
result is the bundle `sf log wifi` would have written for that flight.
Hangar（デスクトップの地上局アプリ）は機体から受けたデータグラムを、届いた
とおりに到着時刻つきで全て記録する。その Data Stream のデータグラム
（UDP 8890）は `sf log wifi` が受けるものと同じパケットなので、
UDPTelemetryCapture._process_datagram()（capture() 自身の受信ループの入口）
に通し、save_bundle() が一式を書く。結果は、そのフライトを `sf log wifi`
が記録した場合と同じ一式になる。

File layout (little endian) / ファイルの並び（リトルエンディアン）:
    b"HANGARLOG 1\\n"
    records: [time_ms u32][kind u8][length u16][length bytes]
    kind 0 = 50 Hz telemetry (UDP 5005), 1 = Data Stream (UDP 8890),
         2 = a command line Hangar sent to the API (UDP 8889)
A cut-off last record (a crash while recording) is ignored.
最後のレコードが途中で切れていれば（記録中のクラッシュ）無視する。
"""

import struct
from pathlib import Path
from typing import Iterator, List, NamedTuple

import udp_capture

MAGIC = b"HANGARLOG 1\n"
RECORD_HEADER = struct.Struct("<IBH")

KIND_TELEMETRY = 0
KIND_STREAM = 1
KIND_COMMAND = 2

# Commands worth a line in the bundle's notes (not the polling and the sticks)
# 一式の notes に残す指令（ポーリングとスティックは除く）
NOTED_COMMANDS = (b"takeoff", b"land", b"throw", b"emergency")


class Record(NamedTuple):
    time_ms: int
    kind: int
    data: bytes


def read_records(path) -> List[Record]:
    """Every record of a .hangarlog file, in file order.

    .hangarlog の全レコードをファイル順で返す。
    """
    blob = Path(path).read_bytes()
    if not blob.startswith(MAGIC):
        raise ValueError(f"{path}: not a Hangar flight log")
    return list(_iter_records(blob))


def _iter_records(blob: bytes) -> Iterator[Record]:
    """Walk the records after the magic; stop at a cut-off one.

    マジックの後のレコードをたどる。途中で切れたレコードで止まる。
    """
    offset = len(MAGIC)
    while offset + RECORD_HEADER.size <= len(blob):
        time_ms, kind, length = RECORD_HEADER.unpack_from(blob, offset)
        start = offset + RECORD_HEADER.size
        if start + length > len(blob):
            return
        yield Record(time_ms, kind, blob[start:start + length])
        offset = start + length


def to_capture(records: List[Record], ip: str = "192.168.10.1") -> udp_capture.UDPTelemetryCapture:
    """Feed the Data Stream records into a socketless capture.

    Data Stream のレコードをソケット無しのキャプチャに投入する。
    """
    capture = udp_capture.UDPTelemetryCapture(ip, udp_capture.UDP_LOG_PORT)
    for record in records:
        if record.kind == KIND_STREAM:
            capture._process_datagram(record.data)
    # The capture's duration is the log's, not the time this import took.
    # キャプチャの長さは取り込みにかかった時間ではなくログの長さ。
    capture.start_time = 0.0
    capture.end_time = records[-1].time_ms / 1000.0 if records else 0.0
    return capture


def command_notes(records: List[Record]) -> str:
    """The flight commands Hangar sent, with their log time, one per line.

    Hangar が送った飛行指令を、ログ上の時刻つきで 1 行ずつ。
    """
    lines = [f"{record.time_ms / 1000.0:.2f} s {record.data.decode(errors='replace')}"
             for record in records
             if record.kind == KIND_COMMAND and record.data in NOTED_COMMANDS]
    return "Hangar commands: " + "; ".join(lines) if lines else ""
