"""
test_hangar_log.py - A synthetic Hangar flight log becomes a valid v1 bundle.
合成した Hangar のフライトログが正しい v1 一式になることを確かめる。

Usage:
    python3 test_hangar_log.py
    pytest test_hangar_log.py
"""

import struct
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "lib"))
import hangar_log  # noqa: E402
import sflog  # noqa: E402
from test_udp_capture_duty400 import build_unified  # noqa: E402


def _record(time_ms: int, kind: int, data: bytes) -> bytes:
    return hangar_log.RECORD_HEADER.pack(time_ms, kind, len(data)) + data


def _write_log(path: Path) -> None:
    """Three unified packets 20 ms apart, the commands around them, and a
    cut-off last record.
    20 ms 間隔の統合パケット 3 個、その前後の指令、途中で切れた最後のレコード。
    """
    body = hangar_log.MAGIC
    body += _record(0, hangar_log.KIND_COMMAND, b"takeoff")
    body += _record(5, hangar_log.KIND_TELEMETRY, b"\xfe\xca" + bytes(102))
    for i in range(3):
        body += _record(10 + 20 * i, hangar_log.KIND_STREAM, build_unified(seq=i, base_ts_us=1_000_000 + 20_000 * i)[0])
    body += _record(70, hangar_log.KIND_COMMAND, b"rc 0 50 0 0")
    body += _record(80, hangar_log.KIND_COMMAND, b"land")
    body += _record(90, hangar_log.KIND_STREAM, build_unified(seq=3, base_ts_us=1_060_000)[0])[:20]
    path.write_bytes(body)


def test_reads_records_and_drops_a_cut_off_one():
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "flight.hangarlog"
        _write_log(path)
        records = hangar_log.read_records(path)
        assert [r.kind for r in records] == [2, 0, 1, 1, 1, 2, 2]
        assert records[-1] == hangar_log.Record(80, 2, b"land")


def test_rejects_other_files():
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "other.bin"
        path.write_bytes(b"not a log")
        try:
            hangar_log.read_records(path)
        except ValueError:
            return
        raise AssertionError("a file without the magic was accepted")


def test_imports_into_a_valid_bundle():
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "flight.hangarlog"
        _write_log(path)
        records = hangar_log.read_records(path)
        capture = hangar_log.to_capture(records)
        assert capture.end_time == 0.08
        notes = hangar_log.command_notes(records)
        assert notes == "Hangar commands: 0.00 s takeoff; 0.08 s land"

        output = Path(directory) / "flight.sflog.zip"
        capture.save_bundle(str(output), tool_name="sf log import", notes=notes)
        log = sflog.FlightLog.load(output)
        assert len(log.streams["imu"]) == 3 * 8
        assert list(log.streams["imu"]["seq"]) == list(range(24))
        assert sflog.is_ok(sflog.check_bundle(output))


def test_a_single_record_at_time_zero_has_zero_duration():
    # A log of one Data Stream record at 0 ms: start = end = 0.0 s. The end 0.0 is a real end,
    # not "still capturing" (that read as now - 0, about 1.8e9 s).
    # 0 ms のデータストリームのレコード 1 個のログ: 開始 = 終わり = 0.0 s。終わり 0.0 は本当の終わりで、
    # 「キャプチャ中」ではない（それは now - 0 で約 1.8e9 s と読めた）。
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "one.hangarlog"
        path.write_bytes(hangar_log.MAGIC + _record(0, hangar_log.KIND_STREAM,
                                                    build_unified(seq=0, base_ts_us=1_000_000)[0]))
        capture = hangar_log.to_capture(hangar_log.read_records(path))
        assert capture.elapsed_s() == 0.0
        output = Path(directory) / "one.sflog.zip"
        capture.save_bundle(str(output), tool_name="sf log import")
        assert sflog.FlightLog.load(output).meta["capture"]["actual_duration_s"] == 0.0


if __name__ == "__main__":
    test_reads_records_and_drops_a_cut_off_one()
    test_rejects_other_files()
    test_imports_into_a_valid_bundle()
    test_a_single_record_at_time_zero_has_zero_duration()
    print("OK")
