#!/usr/bin/env python3
"""
run_demo.py - robospace 的 MuJoCo 可视化 demo 的一键入口（跨平台，纯 Python）。

用法（推荐 uv 管理 Python 环境）:

    uv run demo/run_demo.py              # 全部机型；检测到显示则循环播放，否则离屏渲染
    uv run demo/run_demo.py --no-gui     # 强制离屏渲染，生成 GIF / 海报
    uv run demo/run_demo.py --demo ur5   # 先跑 C++ 示例程序 demo_ur5，再渲染它覆盖的机型
    uv run demo/run_demo.py --list       # 列出机型与所属 demo
    python3 demo/run_demo.py             # 系统 Python 也可：缺少依赖时会自动交给 uv 执行

它做五件事:

  1. 解析 / 复用 build/ 这一个构建目录（不会新建别的构建目录）；
  2. 构建并运行 mj_export，把库里真实机型的改进 DH 模型、初始位姿、工具路径（直线 + 圆弧回转段）
     与逐路点 ik() 跟踪轨迹导出为 build/mj_export.json；
  3. 保证 demo/robot/<id>.xml（每个机型一个 MuJoCo MJCF 描述文件）存在且与库的模型一致；
  4. 给了 --demo NAME 时先构建并运行对应的 C++ 示例程序，把它的文本输出原样透传；
  5. 调用 demo/mujoco/render_demo.py：把描述文件拼进场景，渲染动画 +
     用 MuJoCo 正运动学与库的 fk() 做逐点交叉验证，并打印中文汇总。

内存: 本脚本默认用 `-j4` 构建（而不是全部核心）。Eigen 的重模板实例化会让单个编译进程的峰值
      内存达到 1GB 量级，20 核全并行在 16GB 机器上会把内存打满；渲染也按机型串行进行。

跨平台: 显示检测在 Linux（DISPLAY / WAYLAND_DISPLAY）、macOS 与 Windows 上分别处理；
        渲染后端由 MUJOCO_GL 决定（默认 glfw，三个平台都可用）。
"""

import argparse
import importlib.util
import os
import shutil
import subprocess
import sys
from pathlib import Path

DEMO_DIR = Path(__file__).resolve().parent
ROOT_DIR = DEMO_DIR.parent
BUILD_DIR = ROOT_DIR / "build"
ROBOT_DIR = DEMO_DIR / "robot"
RENDERER_DIR = DEMO_DIR / "mujoco"
DEFAULT_JSON = BUILD_DIR / "mj_export.json"
DEFAULT_OUT_DIR = BUILD_DIR / "mujoco"

#: demo 程序名 -> 它演示的机型（与 mj_export 导出的 demos 字段一致）
DEMOS = {
    "demo_ur5": ["ur5"],
    "demo_iiwa7": ["iiwa7", "iiwa3"],
    "demo_puma560": ["puma560", "puma560_tool"],
    "demo_scara": ["scara4"],
    "demo_cartesian": ["cartesian3"],
}
#: --demo 也接受去掉前缀的简写
DEMO_ALIASES = {name[5:]: name for name in DEMOS}

DEFAULT_JOBS = 4  # 见模块文档：限制并行度以避免编译期 OOM

_BOLD = "\033[1m" if sys.stdout.isatty() else ""
_RESET = "\033[0m" if sys.stdout.isatty() else ""


def step(title):
    print(f"\n{_BOLD}==> {title}{_RESET}")


def info(msg):
    print(f"    {msg}")


def die(msg, code=1):
    sys.stderr.write(f"\n错误: {msg}\n")
    raise SystemExit(code)


# --------------------------------------------------------------------------- uv 环境


def missing_deps():
    """Report the demo dependencies that the CURRENT interpreter cannot import."""
    return [m for m in ("mujoco", "numpy", "PIL") if importlib.util.find_spec(m) is None]


def reexec_under_uv(argv):
    """Run this script inside the uv managed environment (demo/pyproject.toml).

    Returns the child exit code, or None when the current interpreter already has everything.
    """
    missing = missing_deps()
    if not missing:
        return None
    if os.environ.get("ROBOSPACE_DEMO_UV") == "1":  # already re-exec'ed once: do not loop
        return None

    uv = shutil.which("uv")
    if uv is None:
        die(
            "本机的 Python 解释器缺少 demo 依赖: %s\n"
            "  这个 demo 的环境由 uv 管理（见 demo/pyproject.toml）。请任选其一:\n"
            "    1) 安装 uv 后重试（推荐，uv 会自动准备 Python 与依赖）:\n"
            "         curl -LsSf https://astral.sh/uv/install.sh | sh\n"
            "         uv run demo/run_demo.py\n"
            "    2) 在当前解释器里手动安装: %s -m pip install mujoco numpy pillow\n"
            % (", ".join(missing), sys.executable),
            3,
        )

    info("当前解释器缺少 %s，改用 uv 环境: uv run --project %s" % (", ".join(missing), DEMO_DIR))
    env = dict(os.environ, ROBOSPACE_DEMO_UV="1")
    cmd = [uv, "run", "--project", str(DEMO_DIR), "python", str(Path(__file__).resolve())] + argv
    return subprocess.call(cmd, env=env)


# --------------------------------------------------------------------------- 构建


def exe(name):
    """Path of a built executable (adds .exe on Windows)."""
    suffix = ".exe" if os.name == "nt" else ""
    return BUILD_DIR / (name + suffix)


def run(cmd, cwd=None):
    info("$ " + " ".join(str(c) for c in cmd))
    return subprocess.call([str(c) for c in cmd], cwd=str(cwd) if cwd else None)


def cpu_count():
    return os.cpu_count() or DEFAULT_JOBS


def build(jobs, demo_name=None):
    """Configure build/ if needed, then build mj_export (+ the demo program when asked)."""
    cmake = shutil.which("cmake")
    if cmake is None:
        die("找不到 cmake，请先安装 CMake（>= 3.16）并确保它在 PATH 中")

    step("1/5 检查构建目录（统一使用 %s）" % BUILD_DIR)
    if (BUILD_DIR / "CMakeCache.txt").is_file():
        info("已配置，跳过 cmake 配置")
    else:
        cmd = [cmake, "-S", str(ROOT_DIR), "-B", str(BUILD_DIR),
               "-DCMAKE_BUILD_TYPE=Release", "-DROBOSPACE_ENABLE_COVERAGE=OFF"]
        if shutil.which("ninja"):
            cmd += ["-G", "Ninja"]
        info("未配置，执行 cmake 配置（Release，覆盖率关闭）")
        if run(cmd, cwd=ROOT_DIR) != 0:
            die("CMake 配置失败，请检查编译器与 CMake 是否可用")

    if jobs < 1:
        jobs = 1
    step("2/5 构建 C++ 目标（%s，-j%d）" % ("mj_export + " + demo_name if demo_name else "mj_export", jobs))
    info("并行度限制为 -j%d（本机 %d 核）：Eigen 重模板实例化时单个编译进程峰值内存可达 1GB "
         "量级，全核并行会把内存打满" % (jobs, cpu_count()))
    targets = ["mj_export"] + ([demo_name] if demo_name else [])
    cmd = [cmake, "--build", str(BUILD_DIR)]
    for t in targets:
        cmd += ["--target", t]
    cmd += ["-j", str(jobs)]
    if run(cmd, cwd=ROOT_DIR) != 0:
        die("构建失败，请查看上面的编译错误")


def export_json(json_path):
    """Run mj_export to write the model / motion JSON."""
    step("3/5 导出模型与运动（mj_export）")
    exe_path = exe("mj_export")
    if not exe_path.is_file():
        die("找不到 %s，请先构建目标 mj_export" % exe_path)
    if run([exe_path, "--out", json_path], cwd=ROOT_DIR) != 0:
        die("mj_export 导出失败（见上面的中文错误信息）")
    if not Path(json_path).is_file():
        die("未生成 %s" % json_path)
    info("已生成: %s" % json_path)


def ensure_robot_xml(json_path, robot_dir, render_demo, check_only=False):
    """Make sure demo/robot/<id>.xml exists for every robot (and optionally verify no drift)."""
    import json as _json

    step("4/5 机器人描述文件（%s/<id>.xml，MuJoCo MJCF）" % robot_dir)
    doc = _json.loads(Path(json_path).read_text(encoding="utf-8"))
    robots = doc.get("robots", [])
    if check_only:
        bad = render_demo.check_robots(robots, robot_dir)
        if bad:
            die("以下机型与库的模型不一致: %s\n  请运行: uv run demo/run_demo.py --write-robots"
                % ", ".join(bad))
        info("全部 %d 个机型与库的模型一致" % len(robots))
        return
    missing = [r["name"] for r in robots if not (Path(robot_dir) / (r["name"] + ".xml")).is_file()]
    if missing:
        info("缺少 %d 个描述文件，按库的模型生成: %s" % (len(missing), ", ".join(missing)))
        render_demo.write_robots([r for r in robots if r["name"] in missing], robot_dir)
    else:
        info("已存在 %d 个机型描述文件" % len(robots))


# --------------------------------------------------------------------------- 显示检测


def display_available():
    """Is there a windowing system for the interactive MuJoCo viewer?"""
    override = os.environ.get("ROBOSPACE_DEMO_GUI")
    if override is not None:
        return override.strip().lower() not in ("0", "false", "no", "")
    if sys.platform.startswith("linux"):
        # WSL2 with WSLg exports DISPLAY, so this covers the WSL case too
        return bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
    # macOS uses Cocoa, Windows uses Win32: no environment variable is involved
    return sys.platform == "darwin" or os.name == "nt"


def use_gui(args):
    """Decide between the interactive window and offscreen rendering."""
    if args.no_gui:
        return False
    if args.gui:
        return True
    return display_available() and sys.stdout.isatty()


# --------------------------------------------------------------------------- 参数


def build_parser():
    ap = argparse.ArgumentParser(
        prog="run_demo.py",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        description="robospace 的 MuJoCo 可视化 demo 一键入口（跨平台 Python）",
        epilog=(
            "机型与 demo 对照:\n"
            + "\n".join("  %-16s -> %s" % (d, " ".join(r)) for d, r in DEMOS.items())
            + "\n\n环境变量:\n"
            "  ROBOSPACE_DEMO_GUI=0/1   强制关闭/打开交互窗口（等价于 --no-gui / --gui）\n"
            "  MUJOCO_GL                渲染后端，默认 glfw（可换 egl / osmesa）\n"
            "  DISPLAY / WAYLAND_DISPLAY\n"
            "                           决定是否自动打开交互窗口（与标准输出是否为终端一起判断）\n"
            "\n产物（build/mujoco/，离屏模式）:\n"
            "  <robot id>.gif / .mp4        动画（mp4 仅在系统有 ffmpeg 时生成）\n"
            "  <robot id>_poster.png        多机位拼图\n"
            "  <robot id>.xml               该机型渲染用的完整场景（便于排查）\n"
            "  动画中: 绿球 = 初始位姿，红球 = 路径终点，黄点 = TCP，淡色小球 = TCP 轨迹\n"
        ),
    )
    ap.add_argument("--demo", default=None,
                    help="先运行该 C++ 示例程序并透传其输出，再只渲染它覆盖的机型"
                         "（接受 demo_ur5 或 ur5）")
    ap.add_argument("--robot", action="append", default=None,
                    help="只渲染指定机型 id，可重复；默认全部")
    ap.add_argument("--list", action="store_true", help="列出机型与所属 demo 后退出")
    ap.add_argument("--gui", action="store_true", help="强制打开交互窗口（轨迹循环播放）")
    ap.add_argument("--no-gui", action="store_true", help="强制离屏渲染，生成 GIF / 海报")
    ap.add_argument("--frames", type=int, default=None, help="动画帧数")
    ap.add_argument("--fps", type=int, default=None, help="动画帧率（默认 20）")
    ap.add_argument("--width", type=int, default=640, help="渲染宽度（默认 640）")
    ap.add_argument("--height", type=int, default=480, help="渲染高度（默认 480）")
    ap.add_argument("--model-json", default=str(DEFAULT_JSON), help="模型/运动 JSON 路径")
    ap.add_argument("--out-dir", default=str(DEFAULT_OUT_DIR), help="产物目录")
    ap.add_argument("--robot-dir", default=str(ROBOT_DIR), help="机器人描述文件目录")
    ap.add_argument("--jobs", "-j", type=int, default=DEFAULT_JOBS,
                    help="构建并行度（默认 %d，见 --help 里的内存说明）" % DEFAULT_JOBS)
    ap.add_argument("--no-build", action="store_true",
                    help="跳过 cmake 构建与 mj_export（复用已有的 JSON，必须已存在）")
    ap.add_argument("--write-robots", action="store_true",
                    help="按库的模型重新生成 demo/robot/<id>.xml 后退出")
    ap.add_argument("--check-robots", action="store_true",
                    help="只校验 demo/robot/<id>.xml 与库的模型是否一致（漂移检查）后退出")
    return ap


def normalize_demo(value):
    """Accept both 'demo_ur5' and 'ur5'."""
    if value is None:
        return None
    if value in DEMOS:
        return value
    if value in DEMO_ALIASES:
        return DEMO_ALIASES[value]
    die("未知的 demo '%s'。可选: %s（或简写 %s）"
        % (value, " ".join(DEMOS), " ".join(DEMO_ALIASES)), 2)


def resolve(path):
    """Resolve a path argument against the repository root (not the caller's cwd)."""
    p = Path(path)
    return p if p.is_absolute() else (ROOT_DIR / p)


# --------------------------------------------------------------------------- main


def main(argv):
    code = reexec_under_uv(argv)
    if code is not None:
        return code

    args = build_parser().parse_args(argv)
    if args.robot and args.demo:
        die("--robot 与 --demo 不能同时使用（--demo 已经是一组机型），请二选一", 2)

    demo_name = normalize_demo(args.demo)
    json_path = resolve(args.model_json)
    out_dir = resolve(args.out_dir)
    robot_dir = resolve(args.robot_dir)

    print(f"{_BOLD}================ robospace -> MuJoCo 可视化 demo ================{_RESET}")
    info("仓库根目录: %s" % ROOT_DIR)
    if demo_name:
        info("demo 模式 : %s（先运行其 C++ 示例程序，再渲染它覆盖的机型）" % demo_name)

    # ---- 1/2: build + export (skipped with --no-build)
    if args.no_build:
        step("1/5..3/5 跳过构建与导出（--no-build）")
        if not json_path.is_file():
            die("--no-build 需要已存在的 %s\n  请先运行一次不带 --no-build 的命令" % json_path)
        info("复用已有 JSON: %s" % json_path)
    else:
        build(args.jobs, demo_name)
        export_json(json_path)

    # ---- the renderer is importable now: it is pure Python + numpy (+ mujoco, imported lazily)
    sys.path.insert(0, str(RENDERER_DIR))
    try:
        import render_demo
    except Exception as exc:
        die("无法导入渲染器 %s: %s" % (RENDERER_DIR / "render_demo.py", exc))

    if args.write_robots:
        step("4/5 按库的模型重新生成机器人描述文件")
        render_demo.write_robots(
            _load_robots(json_path), robot_dir)
        info("完成。提交前建议再运行一次 --check-robots 复核")
        return 0

    ensure_robot_xml(json_path, robot_dir, render_demo, check_only=args.check_robots)
    if args.check_robots:
        return 0

    # ---- the C++ demo program (its text trace is passed through verbatim)
    if demo_name:
        step("5/5 运行 C++ 示例程序 %s" % demo_name)
        program = exe(demo_name)
        if not program.is_file():
            die("找不到 %s，构建目标 %s 失败？" % (program, demo_name))
        if run([program], cwd=ROOT_DIR) != 0:
            die("示例程序 %s 返回失败" % demo_name)

    # ---- render
    gui = use_gui(args)
    rargv = []
    for r in (args.robot or []):
        rargv += ["--robot", r]
    if demo_name:
        rargv += ["--demo", demo_name]
    if args.list:
        rargv.append("--list")
    rargv += ["--model-json", str(json_path), "--out-dir", str(out_dir), "--robot-dir", str(robot_dir)]
    for flag, value in (("--frames", args.frames), ("--fps", args.fps),
                        ("--width", args.width), ("--height", args.height)):
        if value is not None:
            rargv += [flag, str(value)]
    if gui:
        rargv.append("--gui")
    if not args.list:
        step("渲染（%s）" % ("交互窗口" if gui else "离屏"))
        if not gui and not display_available():
            info("未检测到可用显示（DISPLAY / WAYLAND_DISPLAY），使用离屏渲染")

    print()
    rc = render_demo.main(rargv)

    if rc == 0 and not args.list:
        print(f"\n{_BOLD}下一步:{_RESET}")
        if gui:
            info("窗口已按机型逐个播放；想生成 GIF/海报请加 --no-gui")
        else:
            info("产物目录: %s   （GIF / 海报 / 每个机型的场景 XML）" % out_dir)
        info("单个机型: uv run demo/run_demo.py --demo ur5 --no-gui")
    return rc


def _load_robots(json_path):
    import json as _json

    return _json.loads(Path(json_path).read_text(encoding="utf-8")).get("robots", [])


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
