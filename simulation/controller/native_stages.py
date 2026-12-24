"""核算单轮 108 组原生仿真。例：python -X utf8 native_stages.py firmware/shopb --csv stages.csv"""
import argparse
from collections import Counter
import csv
from itertools import product
import json
from pathlib import Path
from statistics import median

from referee import passed


CASES = {f"Native{g}_{x}_{a}_{mu}": (g, x, a, mu / 100)
         for g, x, a, mu in product(range(4), (-60, 0, 60), (-10, 0, 10), (36, 40, 44))}
STAGES = ("APPROACH", "SEAT", "PROBE", "FIND_ZONE", "ESCORT", "RELEASE", "VERIFY", "DONE")
AUX = ("PICK", "NEAR", "ALIGNED")
# drv_k230.h. SCATTER.dy encodes signed 2 mm steps. PICK.dx/dy are already mm.
TARGET, SCATTER, PICK, PICK_NEAR = 1, 1 << 21, 1 << 22, 1 << 23


def manifest(path):
    index = {}
    with path.open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            key = row["case"]
            if key in index:
                raise ValueError(f"{key} 重复")
            params = (int(row["grid"]), int(row["offset_mm"]), int(row["yaw_deg"]), float(row["friction"]))
            if CASES.get(key) != params:
                raise ValueError(f"{key} 不属于固定矩阵或与参数不符")
            index[key] = row
    missing = CASES.keys() - index.keys()
    if missing:
        raise ValueError(f"缺少 {len(missing)} 组，含 {min(missing)}")
    return index


def analyse(rows):
    """Per-case first timestamps and post-cut relocation distances, independent of verdict."""
    first = {}
    previous = None
    distances = []
    cuts = cut_frames = 0
    switches = resumed = 0
    switching = False
    for i, row in enumerate(rows):
        t, step, flags = float(row["秒"]), row["状态"], int(row["flags"])
        if t != i / 10 or not step:
            raise ValueError(f"第 {i+1} 帧时间不连续或状态为空")
        prior = previous["状态"] if previous else None
        if step in STAGES or step == "BREAK_CLUSTER":
            first.setdefault(step, t)
        if flags & PICK:
            first.setdefault("PICK", t)
        # run.py records the observation and the state *after* that observation.
        # A final 32-degree PICK can therefore belong to the first SEAT row.
        capture = step == "APPROACH" or (step == "SEAT" and prior == "APPROACH")
        if (capture and previous and flags == (TARGET | PICK | PICK_NEAR)
                and previous["俯仰us"] == row["俯仰us"] == "2200" and float(row["俯角"]) == 32
                and 0 < int(row["dy"]) <= 120 and abs(int(row["dx"])) <= 25):
            first.setdefault("NEAR", t)
            if int(row["v"]) == int(row["w"]) == 0:
                first.setdefault("ALIGNED", t)
        if step == "APPROACH" and flags & PICK and int(row["v"]) > 0:
            first.setdefault("DRIVE", t)
        # Count only an actual 12 -> 32 pitch motion inside one approach.
        # An observation on the last frame of the servo move still uses FAN.
        if (step == prior == "APPROACH" and previous["俯仰us"] == "1700"
                and 1700 < int(row["俯仰us"]) < 2200 and int(previous["flags"]) == (TARGET | PICK)):
            switches += 1
            switching = True
        if switching and step != "APPROACH":
            switching = False
        if (switching and previous["俯仰us"] == row["俯仰us"] == "2200"
                and float(row["俯角"]) == 32 and flags == (TARGET | PICK | PICK_NEAR)):
            resumed += 1
            switching = False
        if step == "BREAK_CLUSTER":
            cut_frames += 1
            if prior != step:
                cuts += 1
                distances.clear()
        elif (cuts and step == "RELOCATE" and prior == "SEARCH"
              and int(previous["flags"]) & SCATTER):
            distances.append(2 * abs(int(previous["dy"])))
        previous = row
    if not previous:
        raise ValueError("控制记录为空")
    return dict(first, switches=switches, resumed=resumed, cuts=cuts, cut_s=cut_frames / 10, scatter_moves=len(distances),
                scatter_repeats=max(0, len(distances) - 1),
                scatter_first_mm=distances[0] if distances else None,
                scatter_last_mm=distances[-1] if distances else None)


def trial(folder, key, marker):
    data = json.loads((folder / f"{key}.json").read_text(encoding="utf-8-sig"))
    params = (data["grid"], data["off"], data["yaw0"], data["fr"])
    if (data["key"] != key or params != CASES[key] or data["count"] != 20
            or data["visual"] is not None):
        raise ValueError("JSON 场景参数不符或启用了回放")
    with (folder / f"闭环{key}.csv").open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    details = analyse(rows)
    if (float(rows[-1]["秒"]) != data["t"] or rows[-1]["状态"] != data["last_step"]
            or int(rows[-1]["送达"]) != data["reported"]
            or float(marker["time_s"]) != data["t"] or marker["final"] != data["final"]
            or marker["reason"] != data["reason"]):
        raise ValueError("控制记录、裁判和汇总的终态或时间不符")
    observed = [(r["状态"], float(r["框角"])) for r in rows if r["状态"] in STAGES[1:]]
    if observed != [(s, a) for s, _, a in data["audit"]]:
        raise ValueError("闭框审计与控制记录不同步")
    ok = passed(data)
    if marker["pass"] != str(ok):
        raise ValueError(f"通过标记与 referee.passed 不符，复算为 {ok}")
    # Independent metrics must never make a later firmware stage or a pass disappear.
    reached = [step for step in STAGES if step in details]
    times = [details[s] for s in reached]
    if reached != list(STAGES[:len(reached)]) or times != sorted(times):
        raise ValueError("状态缺失或首次到达顺序异常")
    if (data["final"] == "DONE") != ("DONE" in details):
        raise ValueError("DONE 与终态不符")
    failure = "" if ok else (STAGES + ("PASS",))[len(reached)]
    return dict(key=key, **details, passed=ok, last_step=data["last_step"], final=data["final"],
                time_s=data["t"], missed=failure, reason=data["reason"])


def load(folder):
    folder = Path(folder)
    index = manifest(folder / "native.csv")
    results = []
    for key in CASES:
        try:
            results.append(trial(folder, key, index[key]))
        except (ValueError, KeyError, TypeError, IndexError) as exc:
            raise ValueError(f"{key} {exc}") from exc
    return results


def report(results):
    total = len(results)
    lines = ["原生首趟统计（每组每阶段只计一次）", "正式阶段     累计到达      占上一阶段"]
    previous = total
    for stage in (*STAGES, "PASS"):
        count = sum(row["passed"] if stage == "PASS" else stage in row for row in results)
        ratio = f"{count}/{previous} ({count/previous:.1%})" if previous else "无样本"
        lines.append(f"{stage:<10} {count:>3}/{total}       {ratio}")
        previous = count
    missed = Counter(row["missed"] for row in results if not row["passed"])
    lines.append(f"失败 {sum(missed.values())} 组，按首个未通过阶段分组")
    lines.append("  ".join(f"{s} {missed[s]}" for s in (*STAGES, "PASS") if missed[s]) or "无")
    reasons = Counter(row["reason"] or "未通过裁判" for row in results if not row["passed"])
    lines.append("  ".join(f"{s} ×{n}" for s, n in reasons.most_common()) or "无失败原因")
    pick, near, aligned = (sum(s in row for row in results) for s in AUX)
    approach = sum("APPROACH" in row for row in results)
    drive = sum("DRIVE" in row for row in results)
    switches = sum(row["switches"] for row in results)
    resumed = sum(row["resumed"] for row in results)
    near_rate = f"{near}/{approach}" if approach else "无样本"
    aligned_rate = f"{aligned}/{near}" if near else "无样本"
    lines += ["辅助观察（不作为正式阶段或判分条件）",
              f"任意帧出现 PICK {pick}/{total}，接近中有带目标前进指令 {drive}/{total}",
              f"12° 转 32° 后收到近距目标并保持接近 {resumed}/{switches} 次（含重试，不能证明目标身份）",
              f"32° 近距窗口 NEAR {near}/{total}，接近组中 {near_rate}",
              f"其中停车对正 ALIGNED {aligned}/{total}，窗口内 {aligned_rate}",
              "近边 1–120 mm，横偏绝对值 ≤25 mm，含进入 SEAT 的确认帧。停车指 v=w=0。",
              "末次破阵后，按 SEARCH 的 SCATTER 下一帧进入 RELOCATE 计一次换位。"]
    for label, group in (("全部", results), ("未接近", [r for r in results if "APPROACH" not in r])):
        repeated = [r for r in group if r["scatter_moves"] >= 2]
        if repeated:
            a = [r["scatter_first_mm"] for r in repeated]
            b = [r["scatter_last_mm"] for r in repeated]
            lines.append(f"{label}组重复换位 {len(a)}/{len(group)}，末次估距增大 "
                         f"{sum(y > x for x, y in zip(a, b))}/{len(a)}，"
                         f"首末中位数 {median(a):g} → {median(b):g} mm")
        else:
            lines.append(f"{label}组无重复换位")
    lines.append("估距取换位前一帧 2×|dy|，两次切入点可能不同。")
    return "\n".join(lines)


def save(results, path):
    fields = ["key", "cuts", "cut_s", "BREAK_CLUSTER", "PICK", "APPROACH", "DRIVE", "switches", "resumed", "NEAR", "ALIGNED",
              *STAGES[1:], "passed", "last_step", "final", "time_s", "missed", "reason",
              "scatter_moves", "scatter_repeats", "scatter_first_mm", "scatter_last_mm"]
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fields)
        writer.writeheader()
        writer.writerows(results)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="含 native.csv、108 组闭环 CSV 及 JSON 的目录")
    parser.add_argument("--csv", type=Path, help="导出首次到达时间（秒）、失败分组和换位估距")
    args = parser.parse_args()
    try:
        results = load(args.folder)
        if args.csv:
            folder = args.folder.resolve()
            inputs = {folder / "native.csv", *(folder / f"闭环{k}.csv" for k in CASES),
                      *(folder / f"{k}.json" for k in CASES)}
            if args.csv.resolve() in inputs:
                raise ValueError("--csv 不能覆盖原始日志或裁判文件")
            save(results, args.csv)
        print(report(results))
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
