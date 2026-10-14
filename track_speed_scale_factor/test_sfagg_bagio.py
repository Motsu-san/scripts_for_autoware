#!/usr/bin/env python3
"""sfagg.bagio の自己テスト。合成 .db3 を作って回す (ROS も実 bag も不要)。

実 bag では確認できない経路をここで押さえる:
    - 複数チャンク (`_0.db3` / `_1.db3`) の連結と metadata.yaml の順序
    - 必須トピック欠落 -> 例外ではなく missing_required() (V8③ の前提)
    - トピック型の取り違え -> 読まずに警告
    - big-endian CDR の拒否
    - Channel.window / gap_max_s / n_reordered
    - ndt の再構成 (生 bag には initial_to_result_relative_pose が無い)
    - mcap バックエンド (ROS 不要。`mcap` ライブラリがあるときだけ)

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


def enc_pose_cov(t_ns, x, y, z=0.0, q=(0.0, 0.0, 0.0, 1.0)) -> bytes:
    """PoseWithCovarianceStamped = header + pose(7d) + covariance(36d)。"""
    return (_hdr(t_ns, "map", 8) + struct.pack("<7d", x, y, z, *q)
            + struct.pack("<36d", *([0.0] * 36)))


def enc_int32(t_ns, value) -> bytes:
    return _ENC_LE + struct.pack("<iIi", t_ns // 10**9, t_ns % 10**9, value)


def enc_string(t_ns, text) -> bytes:
    raw = text.encode() + b"\0"
    return (_ENC_LE + struct.pack("<iI", t_ns // 10**9, t_ns % 10**9)
            + struct.pack("<I", len(raw)) + raw)


def enc_t2status(t_ns, total_distance_km, debug=False) -> bytes:
    """j6_interface_msgs/msg/T2Status。**std_msgs/Header ではない**（Time だけで
    frame_id が無い）。本体は boolean + padding(3) + float32 x 3。"""
    return (_ENC_LE + struct.pack("<iI", t_ns // 10**9, t_ns % 10**9)
            + struct.pack("<B3x3f", 1 if debug else 0, total_distance_km, -0.6, 0.6))


def enc_twist_cov(t_ns, vx, wz=0.0) -> bytes:
    """TwistWithCovarianceStamped = header + twist(6d) + covariance(36d)。"""
    return (_hdr(t_ns, "base_link", 8)
            + struct.pack("<6d", vx, 0.0, 0.0, 0.0, 0.0, wz)
            + struct.pack("<36d", *([0.0] * 36)))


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

        print("7b. ndt の再構成 (生 bag)")
        # 車両の生 bag には initial_to_result_relative_pose が無い。同じ NDT が出す
        # 結果と初期値から `inverse_transform_pose(result, initial)` で作り直す。
        t0, dt, n = 1_000_000_000_000_000_000, 10**8, 20
        # yaw=90deg を向いた車両。world の +y が車体の前方 (+x) になる。
        q90 = (0.0, 0.0, 2 ** -0.5, 2 ** -0.5)
        d_raw = tmp / "run_raw"
        d_raw.mkdir(parents=True, exist_ok=True)
        base = full_bag(tmp / "_src", n=n, t0=t0, with_ndt=False)
        src = sqlite3.connect(base / f"_src_0.db3")
        topics = {}
        for name, mtype in src.execute("select name, type from topics"):
            tid = src.execute("select id from topics where name=?", (name,)).fetchone()[0]
            topics[name] = (mtype, [(t, b) for t, b in src.execute(
                "select timestamp, data from messages where topic_id=? order by timestamp",
                (tid,))])
        src.close()
        R = bagio.NDT_RECON_TOPICS
        # 結果は初期値から world の +y に 0.03*i、+x に 0.01*i ずらす。
        topics[R["ndt_initial"]] = ("geometry_msgs/msg/PoseWithCovarianceStamped",
            [(t0 + i * dt, enc_pose_cov(t0 + i * dt, 100.0, 200.0, q=q90))
             for i in range(n)])
        topics[R["ndt_result"]] = ("geometry_msgs/msg/PoseWithCovarianceStamped",
            [(t0 + i * dt, enc_pose_cov(t0 + i * dt, 100.0 + 0.01 * i,
                                        200.0 + 0.03 * i, q=q90))
             for i in range(n)])
        write_db3(d_raw / "run_raw_0.db3", topics)
        run = bagio.open_run(str(d_raw / "run_raw_0.db3")).load()
        check("ndt が無くても必須欠落にならない (再構成した)", not run.missing_required(),
              str(run.missing_required()))
        check("meta に ndt_source=reconstructed", run.meta.get("ndt_source") == "reconstructed")
        check("再構成の件数が残る",
              run.meta["ndt_reconstruction"]["n_matched"] == n)
        check("再構成した旨が warnings に出る",
              any("再構成した" in w for w in run.warnings), str(run.warnings))
        # yaw=90deg なので world の +y (0.03*i) が車体前方 (ndt x)、
        # world の +x (0.01*i) が車体右 = ndt y の **負**。
        check("進行方向の補正量 = 車体座標の x",
              np.allclose(run.ndt["x"], [0.03 * i for i in range(n)]),
              str(run.ndt["x"][:3]))
        check("横方向の補正量 = 車体座標の y (符号も)",
              np.allclose(run.ndt["y"], [-0.01 * i for i in range(n)]),
              str(run.ndt["y"][:3]))
        check("再構成した Channel の型は PoseStamped (記録版と同じ扱い)",
              run.ndt.msg_type == "geometry_msgs/msg/PoseStamped")

        # 回転そのものが変わる場合。初期値 yaw=0 / 結果 yaw=90deg なら相対 yaw は 90deg。
        d_rot = tmp / "run_rot"
        d_rot.mkdir(parents=True, exist_ok=True)
        t_rot = dict(topics)
        t_rot[R["ndt_initial"]] = ("geometry_msgs/msg/PoseWithCovarianceStamped",
            [(t0 + i * dt, enc_pose_cov(t0 + i * dt, 0.0, 0.0)) for i in range(n)])
        t_rot[R["ndt_result"]] = ("geometry_msgs/msg/PoseWithCovarianceStamped",
            [(t0 + i * dt, enc_pose_cov(t0 + i * dt, 0.0, 0.0, q=q90)) for i in range(n)])
        write_db3(d_rot / "run_rot_0.db3", t_rot)
        nd = bagio.open_run(str(d_rot / "run_rot_0.db3")).load().ndt
        check("相対姿勢の回転も作る (qz=sin45, qw=cos45)",
              np.allclose(nd["qz"], 2 ** -0.5) and np.allclose(nd["qw"], 2 ** -0.5),
              f"qz={nd['qz'][0]:.4f} qw={nd['qw'][0]:.4f}")

        # stamp がずれた組は捨てる (補間するとノードが出していない値が入る)。
        d_mis = tmp / "run_mismatch"
        d_mis.mkdir(parents=True, exist_ok=True)
        t_mis = dict(topics)
        t_mis[R["ndt_initial"]] = ("geometry_msgs/msg/PoseWithCovarianceStamped",
            [(t0 + i * dt + (7 if i % 2 else 0),
              enc_pose_cov(t0 + i * dt + (7 if i % 2 else 0), 100.0, 200.0, q=q90))
             for i in range(n)])
        write_db3(d_mis / "run_mismatch_0.db3", t_mis)
        run_mis = bagio.open_run(str(d_mis / "run_mismatch_0.db3")).load()
        check("stamp が一致した組だけ使う (補間しない)",
              run_mis.meta["ndt_reconstruction"]["n_matched"] == n // 2
              and len(run_mis.ndt) == n // 2,
              f"{run_mis.meta['ndt_reconstruction']['n_matched']} / {n}")

        print("7c. pose の出どころ (fatal 材料の素。Phase D 実施記録 §10.3)")
        check("再構成した走行は vehicle_raw",
              run.pose_source()[0] == bagio.POSE_SOURCE_VEHICLE_RAW)
        rec = bagio.open_run(str(tmp / "run_ok")).load()
        check("ndt が記録されていれば replay", rec.pose_source()[0] == bagio.POSE_SOURCE_REPLAY)
        check("記録されていれば再構成しない", rec.meta.get("ndt_source") == "recorded")
        check("どちらにも根拠の文字列がつく",
              all(len(r.pose_source()[1]) > 10 for r in (run, rec)))
        # ndt も再構成の材料も無い bag は「欠落」。勝手に replay 扱いしない材料として残す。
        bare = bagio.open_run(str(full_bag(tmp / "run_bare", n=5, with_ndt=False)
                                  / "run_bare_0.db3")).load()
        check("材料も無ければ ndt_source=absent かつ必須欠落",
              bare.meta.get("ndt_source") == "absent"
              and bare.missing_required() == ["ndt"], str(bare.missing_required()))

        print("7d. mcap バックエンド (ROS 不要)")
        try:
            from mcap.writer import Writer as _McapWriter
        except ImportError:
            check("mcap ライブラリが無いので省略 (ros バックエンドに落ちる)", True)
        else:
            mp = tmp / "run_mcap.mcap"
            with mp.open("wb") as fh:
                w = _McapWriter(fh)
                w.start()
                for name, (mtype, msgs) in topics.items():
                    sid = w.register_schema(name=mtype, encoding="ros2msg", data=b"")
                    cid = w.register_channel(topic=name, message_encoding="cdr",
                                             schema_id=sid)
                    for t, blob in msgs:
                        w.add_message(channel_id=cid, log_time=t, data=blob,
                                      publish_time=t)
                w.finish()
            bag_m = bagio.open_run(str(mp))
            check("mcap は既定で mcap バックエンド", bag_m.reader == "mcap")
            run_m = bag_m.load()
            check("db3 と同じチャンネルが読める",
                  {k: len(v) for k, v in run_m.channels.items()}
                  == {k: len(v) for k, v in run.channels.items()},
                  str({k: len(v) for k, v in run_m.channels.items()}))
            for key in ("pose", "velocity", "imu", "ndt"):
                check(f"  {key} の値が db3 と一致",
                      all(np.array_equal(run_m[key][f], run[key][f], equal_nan=True)
                          for f in run[key].fields)
                      and np.array_equal(run_m[key].t_ns, run[key].t_ns))
            check("mcap でも ndt を再構成する",
                  run_m.meta.get("ndt_source") == "reconstructed")
            meta_m = bag_m.describe()
            check("describe() が時刻の幅を出す",
                  {"start_ns", "end_ns", "duration_s"} <= set(meta_m["bags"][0]),
                  str(sorted(meta_m["bags"][0])))
            try:
                bagio.open_run(str(mp), reader="cdr")
                check("mcap に cdr バックエンドは使えない", False, "例外が出なかった")
            except bagio.BagError as exc:
                check("mcap に cdr バックエンドは使えない", "sqlite3 専用" in str(exc))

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

    # ★ 記録用トピック（オドメーターと適用中 SF）。設計書 §3.10 宿題 #1 / #4。
    #   **観測量ではない。** `DEFAULT_TOPICS` にも `FATAL_KEYS` にも入れないので、
    #   既存の `config_fingerprint` は 1 つも動かない（実測 1,547 本で確認済み）。
    print("\n[記録用トピック] オドメーターと適用中 SF")
    with tempfile.TemporaryDirectory() as td:
        d = Path(td)
        sf = 1.00038
        # **実機の順序に合わせる。** `velocity_status` は float32 なので、
        # ノードはまず float32 に丸まった値を受け取り、それを double 倍して
        # twist に載せる。先に double で掛けてから float32 に丸めると比がばらつき、
        # 「sd = 0」という実測の性質を再現できない。
        f32 = lambda v: struct.unpack("<f", struct.pack("<f", v))[0]  # noqa: E731
        ts = list(range(10**9, 10**9 + 10 * 10**8, 10**8))
        vel = [(t, enc_velocity(t, 10.0 + 0.1 * i)) for i, t in enumerate(ts)]
        tw = [(t, enc_twist_cov(t, f32(10.0 + 0.1 * i) * sf))
              for i, t in enumerate(ts)]
        odo = [(10**9 + i * 10**9, enc_t2status(10**9 + i * 10**9, 1000.0 + 0.1 * i))
               for i in range(4)]
        write_db3(d / "rec.db3", {
            T["velocity"]: ("autoware_vehicle_msgs/msg/VelocityReport", vel),
            bagio.RECORD_TOPICS["vehicle_twist"]:
                ("geometry_msgs/msg/TwistWithCovarianceStamped", tw),
            bagio.RECORD_TOPICS["odometer"]: ("j6_interface_msgs/msg/T2Status", odo),
        })
        rec = bagio.open_run([str(d / "rec.db3")]).read_record()
        check("オドメーターの始点", abs(rec["odometer_km_start"] - 1000.0) < 1e-4,
              str(rec.get("odometer_km_start")))
        check("オドメーターの終点", abs(rec["odometer_km_end"] - 1000.3) < 1e-4,
              str(rec.get("odometer_km_end")))
        check("走行距離は単調増で非負", rec["odometer_km_delta"] > 0,
              str(rec.get("odometer_km_delta")))
        check("適用中 SF が復元できる", abs(rec["applied_global_sf"] - sf) < 1e-9,
              str(rec.get("applied_global_sf")))
        check("定数倍なので sd = 0", rec["applied_global_sf_sd"] < 1e-12,
              str(rec.get("applied_global_sf_sd")))
        check("stamp が一致した組だけ使う",
              rec["applied_global_sf_n"] == len(vel), str(rec.get("applied_global_sf_n")))
    with tempfile.TemporaryDirectory() as td:
        d = Path(td)
        # 記録用トピックが無くても、必須 4 本の読み出しは壊れない。
        full_bag(d, n=30)
        bag = bagio.open_run([str(d)])
        rec2 = bag.read_record()
        check("記録用トピックが無ければ空の dict", rec2 == {}, str(rec2))
        check("必須トピックの読み出しは影響を受けない",
              len(bag.load().channels["pose"]) == 30)
        check("DEFAULT_TOPICS に記録用キーが入っていない",
              "odometer" not in bagio.DEFAULT_TOPICS
              and "vehicle_twist" not in bagio.DEFAULT_TOPICS)

    print()
    if _FAILED:
        print(f"FAILED: {len(_FAILED)} 件 -> {_FAILED}")
        return 1
    print("all OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
