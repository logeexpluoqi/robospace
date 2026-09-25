#!/usr/bin/env bash
#
# demo/run_mujoco.sh - 一键运行「基于 MuJoCo 的可视化 demo」
#
#   1. 检查 / 配置 build/（不新建其它构建目录）
#   2. 构建并运行 mj_export，把库里 9 个机型的改进 DH 模型与轨迹导出为 build/mj_export.json
#   3. 解析可用的 Python 解释器（MUJOCO_PYTHON -> 系统 python3 -> build/mujoco-venv）
#   4. 若给了 --demo NAME：先构建并运行对应的 C++ 示例程序（./build/demo_arm3 等），
#      把它的文本输出原样透传给用户
#   5. 调用 demo/mujoco/render_demo.py：从 JSON 的 MDH 参数生成 MJCF、渲染 GIF/PNG、
#      并用 MuJoCo 正运动学与库的 fk_pose 做交叉验证（--demo 时只渲染该 demo 的机型）
#   6. 中文汇总产物路径、IK 残差与交叉验证结果
#
# 用法: bash demo/run_mujoco.sh [选项]      详细说明见 --help
#   所有未被本脚本消费的选项都会原样传给 render_demo.py，例如
#     --demo NAME           先跑对应的 C++ demo，再只渲染该 demo 覆盖的机型
#                           （接受 demo_arm3 或 arm3 两种写法）
#     --list                列出所有机型及其所属 demo 后退出
#     --robot NAME          只渲染指定机型 id，可重复（默认全部 9 个）
#     --gui                 打开交互窗口播放（无显示/沙箱环境会失败，默认离屏渲染）
#     --frames N --fps N    动画帧数 / 帧率
#     --width N --height N  渲染分辨率
#
# 注意: Python/MuJoCo 相关的问题只会让本脚本失败，不会影响 C++ 侧的构建。

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
cd "${ROOT_DIR}"

BUILD_DIR="build"
JSON_PATH="${BUILD_DIR}/mj_export.json"
OUT_DIR="${BUILD_DIR}/mujoco"
VENV_DIR="${BUILD_DIR}/mujoco-venv"

C_RESET=""; C_BOLD=""; C_DIM=""
if [[ -t 1 ]]; then
    C_RESET=$'\033[0m'; C_BOLD=$'\033[1m'; C_DIM=$'\033[2m'
fi

step() { printf '\n%s==> %s%s\n' "${C_BOLD}" "$*" "${C_RESET}"; }
info() { printf '    %s\n' "$*"; }
die() {
    printf '\n%s错误: %s%s\n' "${C_BOLD}" "$1" "${C_RESET}" >&2
    exit "${2:-1}"
}

usage() {
    cat <<'EOF'
用法: bash demo/run_mujoco.sh [选项]

用途:
  把 demo/ 下 5 个示例程序演示到的 9 种机器人模型（robospace 自身的改进 DH / MDH 模型
  与轨迹）在 MuJoCo 中渲染出来，并用 MuJoCo 的正运动学对库做交叉验证。

本脚本自身的选项:
  --demo NAME           先运行对应的 C++ 示例程序（原样透传其文本输出），
                        再只用 MuJoCo 渲染该 demo 覆盖的机型。
                        接受 demo_arm3 或简写 arm3 两种写法。
  --list                列出所有机型及其所属 demo 后退出（不渲染）
  -h, --help            显示本帮助

透传给 demo/mujoco/render_demo.py 的常用选项:
  --robot NAME          只渲染指定机型 id（见下方清单），可重复；默认全部 9 个
  --demo NAME           同上（脚本会额外先跑该 demo 的 C++ 程序）
  --list                同上
  --gui                 打开交互窗口实时播放（沙箱 / 无显示环境会失败，默认离屏渲染）
  --frames N            动画帧数（默认约 4.8 秒对应的帧数）
  --fps N               动画帧率（默认 20）
  --width N --height N  渲染分辨率（默认 640x480）
  --model-json PATH     指定输入 JSON（默认 build/mj_export.json）
  --out-dir PATH        指定产物目录（默认 build/mujoco）

环境变量:
  MUJOCO_PYTHON         指定可用的 Python 解释器（需已安装 mujoco / numpy / pillow）
  MUJOCO_GL             离屏渲染后端，默认 glfw（本机可用）；可覆盖为 egl / osmesa 等

===== 每个 demo 对应哪些机型（robot id）=====
  demo_arm6        -> arm6
  demo_arm3        -> arm3_3r  arm3_rrp  arm3_tool
  demo_prismatic   -> gantry3  gantry6
  demo_arm7        -> arm7
  demo_stdh        -> puma560  puma560_tool

  说明: arm3_3r 的位置雅可比秩为 2（末端点被约束在球面上），无法跟踪任意 3 维笛卡尔
        路径，因此它是「关节空间演示，无 IK 目标」；其余 8 个机型都由 ik() 跟踪笛卡尔
        路径。arm3_tool / puma560_tool 含 qlim={0,0} 的锁死工具连杆。

产物:
  build/mujoco/<robot id>.gif          动画（无 ffmpeg 时为主产物）
  build/mujoco/<robot id>.mp4          仅在系统存在 ffmpeg 时额外生成
  build/mujoco/<robot id>_poster.png   多机位拼图（2x2）
  build/mujoco/<robot id>.xml          由 MDH 参数生成的 MJCF 场景（便于排查）

示例:
  bash demo/run_mujoco.sh                          # 全部 9 个机型
  bash demo/run_mujoco.sh --demo demo_arm3         # 先跑 ./build/demo_arm3，再渲染 3 个机型
  bash demo/run_mujoco.sh --demo arm3              # 同上（简写）
  bash demo/run_mujoco.sh --list                   # 列出机型与所属 demo
  bash demo/run_mujoco.sh --robot arm6 --robot gantry3
  MUJOCO_PYTHON=/tmp/mjvenv/bin/python bash demo/run_mujoco.sh
  bash demo/run_mujoco.sh --gui
EOF
}

# 解析本脚本自己消费的参数（其余原样透传给 render_demo.py）
DEMO_ARG=""
LIST_ONLY=0
ROBOT_REQUESTED=0
idx=1
while [[ ${idx} -le $# ]]; do
    a="${!idx}"
    case "${a}" in
        -h|--help) usage; exit 0 ;;
        --demo)
            if [[ ${idx} -eq $# ]]; then
                die "--demo 需要一个 demo 名称参数（可选: demo_arm3 demo_arm6 demo_arm7 demo_prismatic demo_stdh）" 2
            fi
            idx=$((idx + 1))
            DEMO_ARG="${!idx}"
            ;;
        --list) LIST_ONLY=1 ;;
        --robot) ROBOT_REQUESTED=1 ;;
    esac
    idx=$((idx + 1))
done

# demo 名称归一化：接受 demo_arm3 与 arm3 两种写法
DEMO_NAME=""
if [[ -n "${DEMO_ARG}" ]]; then
    case "${DEMO_ARG}" in
        demo_*) DEMO_NAME="${DEMO_ARG}" ;;
        arm3|arm6|arm7|prismatic|stdh) DEMO_NAME="demo_${DEMO_ARG}" ;;
        *) die "未知的 demo '${DEMO_ARG}'。
  可选: demo_arm3 demo_arm6 demo_arm7 demo_prismatic demo_stdh（简写 arm3 arm6 arm7 prismatic stdh）" 2 ;;
    esac
    case "${DEMO_NAME}" in
        demo_arm3|demo_arm6|demo_arm7|demo_prismatic|demo_stdh) ;;
        *) die "demo '${DEMO_NAME}' 不是 demo/ 下已有的示例程序。
  可用: demo_arm3 demo_arm6 demo_arm7 demo_prismatic demo_stdh" 2 ;;
    esac
fi

if [[ "${ROBOT_REQUESTED}" -eq 1 && -n "${DEMO_NAME}" ]]; then
    die "--robot 与 --demo 不能同时使用（--demo 已经是一组机型）。请二选一。" 2
fi

printf '%s================ robospace -> MuJoCo 一键可视化 ================%s\n' "${C_BOLD}" "${C_RESET}"
info "仓库根目录: ${ROOT_DIR}"
if [[ -n "${DEMO_NAME}" ]]; then
    info "demo 模式  : ${DEMO_NAME}（先运行其 C++ 示例程序，再渲染它覆盖的机型）"
fi
if [[ "${LIST_ONLY}" -eq 1 ]]; then
    info "list 模式  : 仅列出机型 / demo 对照后退出"
fi

# ---------------------------------------------------------------- 1. 构建目录
step "1/6 检查构建目录"
if [[ -f "${BUILD_DIR}/CMakeCache.txt" ]]; then
    info "已配置: ${BUILD_DIR}/ (跳过 cmake 配置)"
else
    info "未配置，执行: cmake -S . -B ${BUILD_DIR} -G Ninja -DCMAKE_BUILD_TYPE=Release"
    cmake -S . -B "${BUILD_DIR}" -G Ninja -DCMAKE_BUILD_TYPE=Release \
        || die "CMake 配置失败，请检查编译器 / Ninja 是否可用" 1
fi

# ---------------------------------------------------------------- 2. mj_export
step "2/6 构建并运行 mj_export（导出 MDH 模型 + 轨迹 JSON）"
JOBS="$( (command -v nproc >/dev/null && nproc) || echo 4 )"
cmake --build "${BUILD_DIR}" --target mj_export -j "${JOBS}" \
    || die "构建目标 mj_export 失败" 1
./"${BUILD_DIR}/mj_export" --out "${JSON_PATH}" \
    || die "mj_export 导出失败（见上面的中文错误信息）" 1
[[ -f "${JSON_PATH}" ]] || die "未生成 ${JSON_PATH}" 1
info "已生成: ${JSON_PATH}"

# ---------------------------------------------------------------- 3. Python
step "3/6 解析 Python 解释器（需 mujoco / numpy / pillow）"

has_deps() { "$1" -c 'import mujoco, numpy, PIL' >/dev/null 2>&1; }

PYTHON=""
if [[ -n "${MUJOCO_PYTHON:-}" ]]; then
    if [[ ! -x "${MUJOCO_PYTHON}" ]]; then
        die "MUJOCO_PYTHON=${MUJOCO_PYTHON} 不是可执行文件，请检查该环境变量" 3
    fi
    if ! has_deps "${MUJOCO_PYTHON}"; then
        die "MUJOCO_PYTHON=${MUJOCO_PYTHON} 中缺少 mujoco/pillow/numpy。
  请在指定解释器里安装: ${MUJOCO_PYTHON} -m pip install mujoco pillow numpy" 3
    fi
    PYTHON="${MUJOCO_PYTHON}"
    info "使用 MUJOCO_PYTHON 指定的解释器: ${PYTHON}"
elif command -v python3 >/dev/null 2>&1 && has_deps "$(command -v python3)"; then
    PYTHON="$(command -v python3)"
    info "使用系统 python3: ${PYTHON}"
elif [[ -x "${VENV_DIR}/bin/python" ]] && has_deps "${VENV_DIR}/bin/python"; then
    PYTHON="${VENV_DIR}/bin/python"
    info "复用已有虚拟环境: ${PYTHON}"
else
    info "未找到现成的 MuJoCo 环境，尝试在 ${VENV_DIR} 创建虚拟环境并安装依赖"
    if ! command -v python3 >/dev/null 2>&1; then
        die "系统没有 python3。
  请安装 Python 3 后重试，或用 MUJOCO_PYTHON 指定已有环境:
    MUJOCO_PYTHON=/path/to/venv/bin/python bash demo/run_mujoco.sh" 3
    fi
    # 很多发行版的 python3 缺少 ensurepip（Debian/Ubuntu 需要 python3-venv 包），直接
    # `python3 -m venv` 会失败，所以优先用 --without-pip 建环境，再用 get-pip.py 引导 pip
    if ! python3 -m venv --without-pip "${VENV_DIR}" >/dev/null 2>&1; then
        python3 -m venv "${VENV_DIR}" >/dev/null 2>&1 \
            || die "创建虚拟环境 ${VENV_DIR} 失败（本机 python3 -m venv 不可用）。
  Debian/Ubuntu 可执行: sudo apt install python3-venv
  或改用已有环境: MUJOCO_PYTHON=/path/to/venv/bin/python bash demo/run_mujoco.sh" 3
    fi
    VPY="${VENV_DIR}/bin/python"
    if ! "${VPY}" -m pip --version >/dev/null 2>&1; then
        info "该 venv 没有 pip，用 get-pip.py 引导（需要联网）"
        if command -v curl >/dev/null 2>&1; then
            curl -fsSL https://bootstrap.pypa.io/get-pip.py -o "${BUILD_DIR}/get-pip.py" \
                && "${VPY}" "${BUILD_DIR}/get-pip.py" \
                || true
        elif command -v wget >/dev/null 2>&1; then
            wget -q https://bootstrap.pypa.io/get-pip.py -O "${BUILD_DIR}/get-pip.py" \
                && "${VPY}" "${BUILD_DIR}/get-pip.py" \
                || true
        fi
    fi
    if ! "${VPY}" -m pip --version >/dev/null 2>&1; then
        die "虚拟环境里没有可用的 pip（可能没有网络），无法安装依赖。
  请手动安装依赖后重试:
    python3 -m pip install mujoco pillow numpy
    MUJOCO_PYTHON=\$(command -v python3) bash demo/run_mujoco.sh" 3
    fi
    info "安装依赖: mujoco pillow numpy（需要联网）"
    if ! "${VPY}" -m pip install --disable-pip-version-check mujoco pillow numpy; then
        die "pip install mujoco pillow numpy 失败（可能没有网络）。
  离线/无网络时的替代方案:
    1) 在任意可联网机器上 \`pip download mujoco pillow numpy\` 下载 wheel，拷贝到本机后
       ${VPY} -m pip install --no-index --find-links=<wheel 目录> mujoco pillow numpy
    2) 直接使用已有环境: MUJOCO_PYTHON=/path/to/python bash demo/run_mujoco.sh" 3
    fi
    PYTHON="${VPY}"
    info "已准备好虚拟环境: ${PYTHON}"
fi

# ---------------------------------------------------------------- --list 直接退出
if [[ "${LIST_ONLY}" -eq 1 ]]; then
    step "3/6 --list：列出所有机型及其所属 demo"
    "${PYTHON}" "${SCRIPT_DIR}/mujoco/render_demo.py" \
        --model-json "${JSON_PATH}" --list \
        || die "render_demo.py --list 失败" 1
    exit 0
fi

# ---------------------------------------------------------------- 4. 运行对应的 C++ demo
if [[ -n "${DEMO_NAME}" ]]; then
    step "4/6 运行对应的 C++ 示例程序（${DEMO_NAME}）"
    info "先把该 demo 的文本输出原样透传给用户，再只用 MuJoCo 渲染它覆盖的机型"
    DEMO_BIN="${BUILD_DIR}/${DEMO_NAME}"
    if [[ ! -x "${DEMO_BIN}" ]]; then
        info "目标 ${DEMO_BIN} 不存在，构建中: cmake --build ${BUILD_DIR} --target ${DEMO_NAME}"
        cmake --build "${BUILD_DIR}" --target "${DEMO_NAME}" -j "${JOBS}" \
            || die "构建目标 ${DEMO_NAME} 失败" 1
    fi
    [[ -x "${DEMO_BIN}" ]] || die "未找到可执行文件 ${DEMO_BIN}" 1
    printf '\n%s---------- ./%s 输出开始 ----------%s\n' "${C_DIM}" "${DEMO_BIN}" "${C_RESET}"
    "./${DEMO_BIN}" || die "运行 ./${DEMO_BIN} 失败" 1
    printf '%s---------- ./%s 输出结束 ----------%s\n\n' "${C_DIM}" "${DEMO_BIN}" "${C_RESET}"
else
    step "4/6 未指定 --demo，跳过 C++ 示例程序运行（直接渲染全部 9 个机型）"
fi

# ---------------------------------------------------------------- 5. 渲染
step "5/6 渲染（从 JSON 的 MDH 参数生成 MJCF，离屏渲染 + 交叉验证）"
: "${MUJOCO_GL:=glfw}"
export MUJOCO_GL
info "离屏渲染后端 MUJOCO_GL=${MUJOCO_GL}（可用该环境变量覆盖）"

# 摘出 --gui（交互模式在无显示环境里可能直接崩溃，Python 抓不到，需要在脚本层回退），
# 同时识别 --out-dir / --model-json，让脚本自己的汇总也用上用户指定的路径
ARGS=("$@")
HEADLESS_ARGS=()
GUI_REQUESTED=0
idx=0
while [[ ${idx} -lt ${#ARGS[@]} ]]; do
    a="${ARGS[${idx}]}"
    case "${a}" in
        --gui)
            GUI_REQUESTED=1
            ;;
        --out-dir|--model-json)
            if [[ $((idx + 1)) -lt ${#ARGS[@]} ]]; then
                if [[ "${a}" == "--out-dir" ]]; then
                    OUT_DIR="${ARGS[$((idx + 1))]}"
                else
                    JSON_PATH="${ARGS[$((idx + 1))]}"
                fi
                HEADLESS_ARGS+=("${a}" "${ARGS[$((idx + 1))]}")
                idx=$((idx + 1))
            fi
            ;;
        *)
            HEADLESS_ARGS+=("${a}")
            ;;
    esac
    idx=$((idx + 1))
done

mkdir -p "${OUT_DIR}"

# gantry 已改名为 gantry3（与 demo_prismatic.cpp 中的 gantry3Links/RoboChain 名称一致）：
# 清掉旧版本遗留的产物，避免与新的 gantry3.* 混淆
for stale in gantry; do
    for suf in .gif .mp4 .xml _poster.png; do
        if [[ -f "${OUT_DIR}/${stale}${suf}" ]]; then
            rm -f "${OUT_DIR}/${stale}${suf}"
            info "已清理改名前的旧产物: ${OUT_DIR}/${stale}${suf}（robot id ${stale} -> gantry3）"
        fi
    done
done

render_rc=0
"${PYTHON}" "${SCRIPT_DIR}/mujoco/render_demo.py" \
    --model-json "${JSON_PATH}" --out-dir "${OUT_DIR}" "${ARGS[@]}" \
    || render_rc=$?

if [[ "${render_rc}" -ne 0 ]]; then
    if [[ "${GUI_REQUESTED}" -eq 1 ]]; then
        printf '\n%s警告: --gui 交互模式失败（退出码 %d）。%s\n' "${C_BOLD}" "${render_rc}" "${C_RESET}"
        printf '      常见原因：沙箱 / 无显示环境不支持打开窗口，或窗口销毁时图形驱动崩溃。\n'
        printf '      正在自动回退到离屏渲染（不生成交互窗口，产物为 GIF/PNG）...\n'
        "${PYTHON}" "${SCRIPT_DIR}/mujoco/render_demo.py" \
            --model-json "${JSON_PATH}" --out-dir "${OUT_DIR}" \
            ${HEADLESS_ARGS[@]+"${HEADLESS_ARGS[@]}"} \
            || die "回退后的离屏渲染同样失败，请检查上面的中文错误信息" 1
    else
        die "渲染失败（退出码 ${render_rc}），请检查上面的中文错误信息。
  若与图形后端有关，可尝试: MUJOCO_GL=glfw bash demo/run_mujoco.sh" 1
    fi
fi

# ---------------------------------------------------------------- 6. 汇总
step "6/6 产物汇总"
info "模型/轨迹 JSON : ${JSON_PATH}"
info "产物目录       : ${OUT_DIR}"
if [[ -n "${DEMO_NAME}" ]]; then
    info "demo 输出      : 已在上方「${DEMO_NAME}」的输出段落中透传"
fi
if command -v "${PYTHON}" >/dev/null 2>&1; then
    "${PYTHON}" - "${JSON_PATH}" "${OUT_DIR}" <<'PY'
import json, sys
from pathlib import Path
doc = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
out = Path(sys.argv[2])
robots = doc.get("robots", [])
demos = doc.get("demos", {})
print(f"    JSON 中机型    : {len(robots)}（demo {len(demos)} 个）")
for r in robots:
    name = r["name"]
    motion = r.get("motion", "ik")
    res = r.get("ik_residual")
    if motion == "joint_space" or res is None:
        ik_txt = "关节空间（无 IK 目标）"
    else:
        ik_txt = f"IK 位置残差(max) {res.get('pos_max_mm', 0):.2e} mm"
        if r.get("task_dim") == 6:
            ik_txt += f" / 姿态 {res.get('ang_max_deg', 0):.2e} deg"
    arts = []
    for suf in (".gif", ".mp4", "_poster.png"):
        p = out / f"{name}{suf}"
        if p.is_file():
            arts.append(f"{p.name} ({p.stat().st_size // 1024} KB)")
    print(f"    {name:<14} [{r.get('demo', '?')}] 采样 {len(r['trajectory']):>3}  {ik_txt}"
          f"  ->  {' , '.join(arts) if arts else '（本次未生成产物文件）'}")
PY
fi

printf '\n%s完成。交叉验证的目标是「数值精度量级」（位置 < 1e-6 mm，姿态 < 1e-6 deg）。%s\n' "${C_BOLD}" "${C_RESET}"
