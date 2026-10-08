#!/usr/bin/env python3
"""sfagg.bagio の自己テスト。合成 .db3 を作って回す (ROS も実 bag も不要)。

実 bag では確認できない経路をここで押さえる:
    - 複数チャンク (`_0.db3` / `_1.db3`) の連結と metadata.yaml の順序
    - 必須トピック欠落 -> 例外ではなく missing_required() (V8③ の前提)
    - トピック型の取り違え -> 読まずに警告
    - big-endian CDR の拒否
    - Channel.window / gap_max_s / n_reordered

    python3 test_sfagg_bagio.py
"""

from __future__ import annotations

import shutil
import sqlite3
import struct
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import bagio  # noqa: E402

_SCHEMA = """
create table topics(id integer primary key, name text not null, type text not null,
                    serialization_format text not null, offered_qos_profiles text not null);
create table messages(id integer primary key, topic_id integer not null,
                      timestamp integer not null, data blob not null);
"""
_ENC_LE = b"\x00\x01\x00\x00"
_ENC_BE = b"\x00\x00\x00\x00"


def _hdr(t_ns: int, frame_id: str, align: int, enc: bytes = _ENC_LE) -> bytes:
    """encapsulation + std_msgs/Header + 本体アラインメントのパディング。"""
    raw = frame_id.encode() + b"\0"
    b = enc + struct.pack("<iI", t_ns // 10**9, t_ns % 10**9)
    b += struct.pack("<I", len(raw)) + raw
    while (len(b) - 4) % align:
        b += b"\0"
    return b


def enc_pose(t_ns, x, y, z=0.0, q=(0.0, 0.0, 0.0, 1.0), enc=_ENC_LE) -> bytes:
    return _hdr(t_ns, "map", 8, enc) + struct.pack("<7d", x, y, z, *q)


def enc_velocity(t_ns, lon, lat=0.0, hr=0.0) -> bytes:
    return _hdr(t_ns, "base_link", 4) + struct.pack("<3f", lon, lat, hr)


def enc_imu(t_ns, wz) -> bytes:
    v = [0.0] * 37
    v[3] = 1.0      # orientation.w
    v[15] = wz      # angular_velocity.z
    return _hdr(t_ns, "base_link", 8) + struct.pack("<37d", *v)


def enc_int32(t_ns, value) -> bytes:
    return _ENC_LE + struct.pack("<iIi", t_ns // 10**9, t_ns % 10**9, value)


def enc_string(t_ns, text) -> bytes:
    raw = text.encode() + b"\0"
    return (_ENC_LE + struct.pack("<iI", t_ns // 10**9, t_ns % 10**9)
            + struct.pack("<I", len(raw)) + raw)


def write_db3(path: Path, topics: dict[str, tuple[str, list[tuple[int, bytes]]]]) -> None:
    con = sqlite3.connect(path)
    con.executescript(_SCHEMA)
    for tid, (name, (msg_type, msgs)) in enumerate(topics.items(), start=1):
        con.execute("insert into topics values (?,?,?,?,?)", (tid, name, msg_type, "cdr", ""))
        con.executemany(
            "insert into messages(topic_id, timestamp, data) values (?,?,?)",
            [(tid, t, blob) for t, blob in msgs],
        )
    con.commit()
    con.close()


T = bagio.DEFAULT_TOPICS
_FAILED: list[str] = []


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


def full_bag(dirpath: Path, n: int = 50, t0: int = 1_000_000_000_000_000_000,
             with_ndt: bool = True) -> Path:
    """必須 4 本 + 任意 2 本がそろった 1 チャンク bag。"""
    dirpath.mkdir(parents=True, exist_ok=True)
    dt = 10**8  # 10 Hz
    topics = {
        T["pose"]: ("geometry_msgs/msg/PoseStamped",
                    [(t0 + i * dt, enc_pose(t0 + i * dt, float(i), 2.0 * i)) for i in range(n)]),
        T["velocity"]: ("autoware_vehicle_msgs/msg/VelocityReport",
                        [(t0 + i * dt, enc_velocity(t0 + i * dt, 10.0 + i * 0.01))
                         for i in range(n)]),
        T["imu"]: ("sensor_msgs/msg/Imu",
                   [(t0 + i * dt, enc_imu(t0 + i * dt, 0.001 * i)) for i in range(n)]),
        T["environment_id"]: ("autoware_internal_debug_msgs/msg/Int32Stamped",
                              [(t0 + i * dt, enc_int32(t0 + i * dt, 0)) for i in range(n)]),
        T["debug_info"]: ("autoware_internal_debug_msgs/msg/StringStamped",
                          [(t0 + i * dt, enc_string(t0 + i * dt, f"tick {i}")) for i in range(n)]),
    }
    if with_ndt:
        topics[T["ndt"]] = ("geometry_msgs/msg/PoseStamped",
                            [(t0 + i * dt, enc_pose(t0 + i * dt, 0.01 * i, -0.02 * i))
                             for i in range(n)])
    write_db3(dirpath / f"{dirpath.name}_0.db3", topics)
    (dirpath / "metadata.yaml").write_text(
        "rosbag2_bagfile_information:\n"
        "  version: 5\n"
        "  storage_identifier: sqlite3\n"
        "  relative_file_paths:\n"
        f"    - {dirpath.name}_0.db3\n"
    )
    return dirpath


def main() -> int:
    tmp = Path(tempfile.mkdtemp(prefix="sfagg_bagio_test_"))
    try:
        print("1. 正常な bag を読む")
        d = full_bag(tmp / "run_ok")
        bag = bagio.open_run(str(d))
        run = bag.load()
        check("reader=cdr", bag.reader == "cdr")
        check("run_id は bag ディレクトリ名", run.run_id == "run_ok", run.run_id)
        check("必須欠落なし", run.missing_required() == [])
        check("pose 件数", len(run.pose) == 50)
        check("pose 値", run.pose["x"][7] == 7.0 and run.pose["y"][7] == 14.0)
        check("velocity 値 (float32)",
              np.isclose(run.velocity["longitudinal_velocity"][3], 10.03, atol=1e-6))
        check("imu wz", np.isclose(run.imu["wz"][9], 0.009))
        check("ndt x/y", np.isclose(run.ndt["x"][4], 0.04) and np.isclose(run.ndt["y"][4], -0.08))
        check("environment_id", int(run["environment_id"]["data"][0]) == 0)
        check("debug_info 文字列", run["debug_info"]["data"][2] == "tick 2")
        check("frame_id", run.pose.frame_id == "map" and run.velocity.frame_id == "base_link")
        check("警告なし", run.warnings == [], str(run.warnings))
        check("gap_max_s", np.isclose(run.pose.gap_max_s, 0.1))
        check("hz", np.isclose(run.pose.hz, 10.0))
        check("n_reordered=0", run.pose.n_reordered == 0)

        print("2. Channel.window")
        t0 = run.pose.t_ns[0]
        w = run.pose.window(t0 + 10 * 10**8, t0 + 14 * 10**8)
        check("両端を含む窓", len(w) == 5, f"n={len(w)}")
        check("窓の値", w["x"][0] == 10.0 and w["x"][-1] == 14.0)
        check("空窓", len(run.pose.window(t0 - 10**9, t0 - 10**8)) == 0)

        print("3. 複数チャンクの連結")
        d2 = tmp / "run_chunks"
        d2.mkdir()
        base = 2_000_000_000_000_000_000
        for k in range(2):
            write_db3(d2 / f"run_chunks_{k}.db3", {
                T["pose"]: ("geometry_msgs/msg/PoseStamped",
                            [(base + (k * 10 + i) * 10**8,
                              enc_pose(base + (k * 10 + i) * 10**8, float(k * 10 + i), 0.0))
                             for i in range(10)]),
            })
        (d2 / "metadata.yaml").write_text(
            "rosbag2_bagfile_information:\n  relative_file_paths:\n"
            "    - run_chunks_0.db3\n    - run_chunks_1.db3\n")
        ch = bagio.open_run(str(d2)).read(T["pose"])
        check("2 チャンクが連結される", len(ch) == 20, f"n={len(ch)}")
        check("時刻が昇順", bool(np.all(np.diff(ch.t_ns) > 0)))
        check("値の順序", ch["x"][0] == 0.0 and ch["x"][-1] == 19.0)
        check("チャンク順が metadata.yaml 由来",
              [p.name for p in bagio.resolve_bag_paths(str(d2))]
              == ["run_chunks_0.db3", "run_chunks_1.db3"])

        print("4. stamp 逆転は並べ直して件数を残す")
        d3 = tmp / "run_reorder"
        d3.mkdir()
        order = [0, 2, 1, 3]  # 記録順に対し stamp が入れ替わっている
        write_db3(d3 / "run_reorder_0.db3", {
            T["pose"]: ("geometry_msgs/msg/PoseStamped",
                        [(base + i * 10**8, enc_pose(base + o * 10**8, float(o), 0.0))
                         for i, o in enumerate(order)]),
        })
        ch = bagio.open_run(str(d3 / "run_reorder_0.db3")).read(T["pose"])
        check("逆転を検出", ch.n_reordered == 1, f"n_reordered={ch.n_reordered}")
        check("並べ直し後は昇順", bool(np.all(np.diff(ch.t_ns) > 0)))
        check("値も一緒に並ぶ", list(ch["x"]) == [0.0, 1.0, 2.0, 3.0], str(list(ch["x"])))
        check("run_id はチャンク接尾辞を落とす",
              bagio.default_run_id([d3 / "run_reorder_0.db3"]) == "run_reorder")

        print("5. 必須トピック欠落 (V8③: 例外ではなく棄却材料)")
        d4 = full_bag(tmp / "run_no_ndt", n=20, with_ndt=False)
        run4 = bagio.open_run(str(d4)).load()
        check("missing_required に ndt", run4.missing_required() == ["ndt"],
              str(run4.missing_required()))
        check("欠落しても例外にならない", len(run4.pose) == 20)
        check("警告が出る", any("必須" in w for w in run4.warnings), str(run4.warnings))
        check("topic_presence", run4.topic_presence()["ndt"] is False)
        check("ndt は空 Channel", not run4.ndt and len(run4.ndt) == 0)

        print("6. 型の取り違えは読まずに警告")
        d5 = tmp / "run_wrongtype"
        d5.mkdir()
        write_db3(d5 / "run_wrongtype_0.db3", {
            T["pose"]: ("nav_msgs/msg/Odometry",
                        [(base, enc_pose(base, 1.0, 2.0))]),
        })
        run5 = bagio.open_run(str(d5)).load(keys=["pose"])
        check("型違いは読まない", not run5.present("pose"))
        check("型違いの警告", any("型" in w for w in run5.warnings), str(run5.warnings))

        print("7. big-endian CDR は拒否する")
        d6 = tmp / "run_be"
        d6.mkdir()
        write_db3(d6 / "run_be_0.db3", {
            T["pose"]: ("geometry_msgs/msg/PoseStamped",
                        [(base, enc_pose(base, 1.0, 2.0, enc=_ENC_BE))]),
        })
        try:
            bagio.open_run(str(d6)).read(T["pose"])
            check("BE を拒否", False, "例外が出なかった")
        except bagio.BagError as exc:
            check("BE を拒否", "little-endian" in str(exc))

        print("8. 入力エラー")
        for label, arg in (("存在しない bag", str(tmp / "nope")),
                           ("空ディレクトリ", str((tmp / "empty").resolve()))):
            (tmp / "empty").mkdir(exist_ok=True)
            try:
                bagio.open_run(arg)
                check(label, False, "例外が出なかった")
            except bagio.BagError:
                check(label, True)

        print("9. describe() が meta.json の材料をそろえる")
        meta = bagio.open_run(str(tmp / "run_ok")).describe()
        check("bags[0] のキー",
              {"path", "bytes", "sha256", "start_ns", "end_ns", "duration_s"}
              <= set(meta["bags"][0]))
        check("sha256 が 64 桁", len(meta["bags"][0]["sha256"]) == 64)
        check("topic_counts", meta["topic_counts"][T["pose"]] == 50)
        check("duration_s", np.isclose(meta["duration_s"], 4.9))

        print("10. カンマ区切りで 2 走行分を 1 RunBag に")
        multi = bagio.open_run(f"{tmp / 'run_ok'},{tmp / 'run_chunks'}")
        check("3 ファイルに展開", len(multi.paths) == 3, str(len(multi.paths)))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)

    print()
    if _FAILED:
        print(f"FAILED: {len(_FAILED)} 件 -> {_FAILED}")
        return 1
    print("all OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
