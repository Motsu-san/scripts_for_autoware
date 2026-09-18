#!/usr/bin/env python3
"""sfagg.report の自己テスト（Phase D #11）。

    python3 test_sfagg_report.py

設計: docs/localization/phase_D/phase_d_execution_plan.md §3 Step 3

見るもの:

    R1  `write()` が Markdown / HTML / 4 図を出すこと
    R2  HTML は**単体で開ける**こと（外部参照ゼロ。図は data URI で埋め込む）
    R3  HTML に LaTeX が漏れないこと（Markdown は LaTeX、HTML は Unicode に戻す）
    R4  レポート先頭に「判定の鋭さは上がっていない」が出ること（申し送り 3）
    R5  群が 1 つでも、合流が blocked（Δ が NaN）でも落ちないこと
    R6  偏りの注記と棄却理由が本文に載ること
"""

from __future__ import annotations

import math
import shutil
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import report as sfrep  # noqa: E402

_FAILED: list[str] = []


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


def detail(label: str, delta: float, n: int = 22) -> dict:
    return {"n": n, "n_days": 4, "n_base": 7, "x_hat_base": 0.9976614, "x_bar": 0.9976614 + delta,
            "sigma_run": 4.4e-4, "sigma_run_source": "pooled", "sigma_run_df": 27,
            "sigma_run_ci": [3.6e-4, 5.7e-4], "c_n": 4.61e-4, "c_inf": 5.29e-4,
            "sigma_eff": 1.91e-4, "dead_band": 4.77e-4, "delta": delta, "action": "none",
            "runs": [{"run_id": f"{label}{i:02d}", "x_hat_run": 0.9976 + 1e-5 * i,
                      "date": "2026-07-2%d" % (1 + i % 3),
                      "regress_gap_pct": -0.045 + 0.001 * i,
                      "inside": (i % 7 != 0)} for i in range(n)],
            "rejected": [("0728_150842", "路面 雨中 (計画 §2.4)")],
            "x_hat_by_section": {"sf_044": 0.99773, "sf_102": 0.99614},
            "config_fingerprint": "2" * 64, "estimator": "regress_arc", "delta_ms": 45.9}


def merged_of(delta, sigma_eff=1.33e-4, action="none", pairs=(), blocked=()):
    return {"delta": delta, "sigma_eff": sigma_eff, "dead_band": 2.5 * sigma_eff,
            "action": action, "reason": "テスト", "pairs": list(pairs),
            "blocked_groups": list(blocked), "sign_mismatch": False,
            "significant": bool(math.isfinite(delta) and abs(delta) > 2.5 * sigma_eff)}


def main() -> int:
    tmp = Path(tempfile.mkdtemp(prefix="sfrep_"))
    try:
        details = {"sw": detail("sw", -4.59e-4), "ne": detail("ne", -2.2e-6, n=24)}
        merged = merged_of(-2.25e-4, pairs=[{"a": "sw", "b": "ne", "diff": -4.57e-4,
                                             "limit": 6.67e-4, "ok": True}])
        r = sfrep.write(tmp, title="テスト判定レポート", ts="2026-09-17T13:00:00+09:00",
                        details=details, merged=merged, policy=Path("policy.yaml"),
                        policy_sha="a" * 64, old_value=1.00038,
                        bias_lines=["Δ = -0.0225%", "  うち偏り: -0.030 〜 -0.020%"],
                        bias_pct=[-0.03, -0.02])
        print("\n[R1] 出力")
        check("R1 Markdown が出る", r["markdown"].exists())
        check("R1 HTML が出る", r["html"].exists())
        check("R1 図が 4 枚", len(r["figures"]) == 4 and all(p.exists() for p in r["figures"]),
              f"{[p.name for p in r['figures']]}")

        html = r["html"].read_text(encoding="utf-8")
        md = r["markdown"].read_text(encoding="utf-8")
        print("\n[R2] HTML は単体で開ける")
        check("R2 図は data URI で埋め込む", html.count("data:image/png;base64,") == 4)
        import re
        srcs = re.findall(r'src="([^"]*)"', html)
        check("R2 src はすべて data URI（外部参照ゼロ）",
              srcs and all(u.startswith("data:") for u in srcs),
              f"{[u[:24] for u in srcs if not u.startswith('data:')]}")
        check("R2 http(s) の参照が無い", "http://" not in html and "https://" not in html)
        print("\n[R3] LaTeX の扱い")
        check("R3 Markdown には LaTeX で書く", "$\\hat\\sigma$" in md)
        check("R3 HTML に LaTeX が漏れない", "\\hat" not in html and "\\sigma" not in html)
        check("R3 HTML では σ̂ / Δ が文字として出る", "σ̂" in html and "Δ" in html)
        print("\n[R4/R6] 本文")
        check("R4 鋭さの注記が先頭付近に出る",
              "判定の鋭さは上がっていない" in md[:1200] and "判定の鋭さは上がっていない" in html)
        check("R6 偏りの注記が載る", "偏り" in md and "-0.0225%" in md)
        check("R6 棄却理由が載る", "路面 雨中" in md and "路面 雨中" in html)
        check("R6 門番の結果が載る", "門番" in md and "0.0667%" in md)

        print("\n[R5] 端のケース")
        one = {"sw": detail("sw", -4.59e-4)}
        r2 = sfrep.write(tmp / "one", title="1 群", ts="t", details=one,
                         merged=merged_of(-4.59e-4, 1.91e-4, "proposed"),
                         policy=Path("p.yaml"), policy_sha="b" * 64, old_value=1.0,
                         bias_lines=[], bias_pct=None)
        check("R5 群が 1 つでも落ちない", r2["markdown"].exists() and len(r2["figures"]) == 4)
        check("R5 群が 1 つなら門番は自明", "門番は自明" in r2["markdown"].read_text(encoding="utf-8"))
        r3 = sfrep.write(tmp / "blk", title="blocked", ts="t", details=details,
                         merged=merged_of(float("nan"), float("nan"), "blocked",
                                          blocked=["sw"]),
                         policy=Path("p.yaml"), policy_sha="c" * 64, old_value=None,
                         bias_lines=[], bias_pct=None)
        md3 = r3["markdown"].read_text(encoding="utf-8")
        check("R5 合流が blocked（Δ が NaN）でも落ちない", r3["html"].exists())
        check("R5 blocked なら Δ 欄は空", "| `blocked` |" in md3 and "nan" not in md3.lower())
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print()
    if _FAILED:
        print(f"NG {len(_FAILED)} 件: " + ", ".join(_FAILED))
        return 1
    print("全項目 OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
