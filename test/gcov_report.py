#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Coverage summary from gcov JSON output (a lightweight gcovr replacement).

Usage::

    python3 test/gcov_report.py --build-dir build --source-dir . [--out coverage.txt]
                                [--filter robospace] [--fail-under 80]

How it works:
  1. recursively locate the .gcda counter files under the build directory;
  2. run ``gcov --json-format --branch-counts`` for each .gcda to obtain JSON reports;
  3. the same header is counted once per translation unit, which is inherent to
     template headers. This script therefore takes the *union*: a line counts as
     covered as soon as it executed in any translation unit, and likewise for
     branches;
  4. only files under the directory given by --filter are reported (robospace/ by
     default).
"""

import argparse
import gzip
import json
import os
import shutil
import subprocess
import sys
import tempfile


def parse_args():
    p = argparse.ArgumentParser(description="gcov 覆盖率汇总")
    p.add_argument("--build-dir", required=True, help="包含 .gcda 的构建目录")
    p.add_argument("--source-dir", required=True, help="源码根目录")
    p.add_argument("--out", default=None, help="报告输出文件")
    p.add_argument("--filter", default="robospace", help="只统计该相对路径下的文件")
    p.add_argument("--fail-under", type=float, default=0.0, help="行覆盖率低于该值时返回非 0")
    p.add_argument("--uncovered", action="store_true", help="列出未覆盖的行号与函数")
    return p.parse_args()


def find_gcda(build_dir):
    found = []
    for root, _dirs, files in os.walk(build_dir):
        for f in files:
            if f.endswith(".gcda"):
                found.append(os.path.join(root, f))
    return sorted(found)


def run_gcov(gcda, workdir):
    """Run gcov in the directory of the gcda and return the generated JSON files."""
    cmd = ["gcov", "--json-format", "--branch-counts", "--branch-probabilities", "-b", "-c", gcda]
    try:
        subprocess.run(cmd, cwd=workdir, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
    except OSError as exc:  # pragma: no cover - gcov is unavailable
        print("无法执行 gcov: %s" % exc, file=sys.stderr)
        sys.exit(2)

    produced = []
    for f in os.listdir(workdir):
        if f.endswith(".gcov.json.gz"):
            produced.append(os.path.join(workdir, f))
    return produced


def merge_json(path, stats):
    """Merge one gcov JSON report into the aggregated stats."""
    try:
        with gzip.open(path, "rt", encoding="utf-8") as fh:
            report = json.load(fh)
    except (OSError, ValueError):
        return

    for entry in report.get("files", []):
        fname = entry.get("file", "")
        rec = stats.setdefault(fname, {"lines": {}, "branches": set(), "fns": {}})

        for item in entry.get("lines", []):
            no = int(item.get("line_number", 0))
            cnt = int(item.get("count", 0))
            # union semantics: covered once executed in any translation unit
            rec["lines"][no] = rec["lines"].get(no, 0) or cnt
            for br in item.get("branches", []) or []:
                key = (no, json.dumps(br, sort_keys=True))
                rec["branches"].add(key)

        for fn in entry.get("functions", []) or []:
            # a template function is instantiated per translation unit; merge by
            # (start line, name) using the union
            key = (int(fn.get("start_line", 0)), fn.get("name", ""), fn.get("demangled_name", ""))
            rec["fns"][key] = rec["fns"].get(key, 0) or int(fn.get("execution_count", 0))


def pct(hit, total):
    return 100.0 * hit / total if total else 100.0


def main():
    args = parse_args()
    build_dir = os.path.abspath(args.build_dir)
    source_dir = os.path.abspath(args.source_dir)
    filter_dir = os.path.join(source_dir, args.filter) if args.filter else source_dir

    gcda_files = find_gcda(build_dir)
    if not gcda_files:
        print("未找到任何 .gcda 文件，请先以 -DROBOSPACE_ENABLE_COVERAGE=ON 构建并运行测试", file=sys.stderr)
        return 2

    tmpdir = tempfile.mkdtemp(prefix="robospace-gcov-")
    stats = {}
    try:
        for gcda in gcda_files:
            work = os.path.join(tmpdir, str(abs(hash(gcda))))
            os.makedirs(work, exist_ok=True)
            for js in run_gcov(gcda, work):
                merge_json(js, stats)
    finally:
        shutil.rmtree(tmpdir, ignore_errors=True)

    rows = []
    uncovered = []
    for fname, rec in stats.items():
        if not fname.startswith(filter_dir):
            continue
        total = len(rec["lines"])
        hit = sum(1 for v in rec["lines"].values() if v > 0)
        rows.append({
            "file": os.path.relpath(fname, source_dir),
            "l_total": total,
            "l_hit": hit,
            "l_pct": pct(hit, total),
            "f_total": len(rec["fns"]),
            "f_hit": sum(1 for v in rec["fns"].values() if v > 0),
        })
        miss_lines = sorted(n for n, v in rec["lines"].items() if v == 0)
        miss_fns = sorted(
            "%s (line %d)" % (fn[2] or fn[1], fn[0]) for fn, v in rec["fns"].items() if v == 0)
        if miss_lines or miss_fns:
            uncovered.append((os.path.relpath(fname, source_dir), miss_lines, miss_fns))

    if not rows:
        print("未匹配到 %s 下的覆盖率数据" % filter_dir, file=sys.stderr)
        return 2

    rows.sort(key=lambda r: r["file"])
    l_total = sum(r["l_total"] for r in rows)
    l_hit = sum(r["l_hit"] for r in rows)
    f_total = sum(r["f_total"] for r in rows)
    f_hit = sum(r["f_hit"] for r in rows)

    lines = []
    lines.append("robospace 覆盖率报告（gcov，按执行行并集统计）")
    lines.append("=" * 74)
    lines.append("%-34s %10s %10s %9s" % ("文件", "已执行行", "可执行行", "行覆盖率"))
    lines.append("-" * 74)
    for r in rows:
        lines.append("%-34s %10d %10d %8.1f%%" % (r["file"], r["l_hit"], r["l_total"], r["l_pct"]))
    lines.append("-" * 74)
    lines.append("%-34s %10d %10d %8.1f%%" % ("合计", l_hit, l_total, pct(l_hit, l_total)))
    if f_total:
        lines.append("函数覆盖率: %d/%d = %.1f%% （同一模板实例化取并集）" % (f_hit, f_total, pct(f_hit, f_total)))

    if args.uncovered and uncovered:
        lines.append("")
        lines.append("-" * 74)
        lines.append("未覆盖明细")
        for f, miss_lines, miss_fns in uncovered:
            lines.append("  %s" % f)
            if miss_lines:
                lines.append("    未覆盖行: %s" % ", ".join(str(n) for n in miss_lines))
            for fn in miss_fns:
                lines.append("    未覆盖函数: %s" % fn)
    lines.append("")

    text = "\n".join(lines)
    print(text)
    if args.out:
        with open(args.out, "w", encoding="utf-8") as fh:
            fh.write(text + "\n")
        print("报告已写入: %s" % args.out)

    line_pct = pct(l_hit, l_total)
    if line_pct + 1e-9 < args.fail_under:
        print("行覆盖率 %.1f%% 低于阈值 %.1f%%" % (line_pct, args.fail_under), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
