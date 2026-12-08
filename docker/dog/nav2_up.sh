#!/usr/bin/env bash
# 一隻狗的 Nav2：啟動、等它好、失敗就重開，之後一直監看（2026-12-07，B 模式，docs/dog_nav2_b_mode.md）。
# 原本這些只在 itest（itest.py 的 nav2_bringup）：手動開、或 itest 以外的流程沒有保護；跑到一半節點掛掉也沒人發現
# （launch 是 respawn=False、lifecycle_manager 的 bond_timeout 0）。
#
#   nav2_up.sh <ns> <參數檔> [--wait 45] [--tries 3] [--max-restarts 5]
#
# 啟動：ros2 launch docker/dog/nav2_dog.launch.py；log 出現「Managed nodes are active」= 好了；「Aborting bringup」或 --wait 秒
#       沒好 → 停掉這一套重開，最多 --tries 次（2026-11-29：三套同時啟動時偶爾一套的 lifecycle 放棄）
# 監看：好了之後每 2 s 看一次 launch 和 Nav2 的節點（planner、controller、bt_navigator、behavior、map、lifecycle）還在不在；
#       少了任何一個 → 整套停掉重開（同一套啟動流程），最多 --max-restarts 次。重開時印「=== nav2 重開（…）===」
# 輸出：launch 的輸出照樣印到 stdout（itest 寫進 nav2_<ns>.log），這支腳本自己的訊息前面加 [nav2_up <ns>]。
# 要 source ros2_ws/install、dog_ws/install（和原本的 nav2_start 一樣；這支會自己 source dog_ws）。
set -u
NS="${1:?用法：nav2_up.sh <ns> <參數檔> [--wait 秒] [--tries N] [--max-restarts N]}"
PARAMS="${2:?缺參數檔}"
shift 2
WAIT=45
TRIES=3
MAX_RESTARTS=5
while [ $# -gt 0 ]; do
    case "$1" in
        --wait) WAIT="$2"; shift 2 ;;
        --tries) TRIES="$2"; shift 2 ;;
        --max-restarts) MAX_RESTARTS="$2"; shift 2 ;;
        *) echo "[nav2_up ${NS}] 不認得的參數：$1" >&2; exit 2 ;;
    esac
done
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
# setup.bash 會讀沒定義的變數（COLCON_TRACE…），source 時先關掉 set -u（2026-12-07：開著時 source 直接中止，Nav2 都沒起來）
set +u
[ -f "${REPO}/dog_ws/install/setup.bash" ] && source "${REPO}/dog_ws/install/setup.bash"
set -u
NODES="map_server filter_mask_server costmap_filter_info_server planner_server controller_server behavior_server bt_navigator lifecycle_manager_navigation"
OUT="$(mktemp -t nav2_up_${NS}.XXXXXX)"
PID=""

say() { echo "[nav2_up ${NS}] $*"; }

stop_all() {
    if [ -n "${PID}" ] && kill -0 "${PID}" 2>/dev/null; then
        kill -INT "${PID}" 2>/dev/null
        for _ in $(seq 1 20); do kill -0 "${PID}" 2>/dev/null || break; sleep 0.25; done
        kill -KILL "${PID}" 2>/dev/null
    fi
    # launch 收掉之後還留著的節點（只停這一隻的：__ns:=/<ns>）
    pkill -f "nav2_dog.launch.py ns:=${NS}( |$)" 2>/dev/null
    pkill -f "lib/nav2_.*__ns:=/${NS}( |$)" 2>/dev/null
    sleep 1
    PID=""
}

start_once() {
    : > "${OUT}"
    ros2 launch "${REPO}/docker/dog/nav2_dog.launch.py" ns:="${NS}" params:="${PARAMS}" > >(tee -a "${OUT}") 2>&1 &
    PID=$!
}

# 啟動一套，等到 active；回傳 0 = 好了
bring_up() {
    local attempt state
    for attempt in $(seq 1 "${TRIES}"); do
        [ "${attempt}" -gt 1 ] && echo "=== nav2 重開（第 ${attempt} 次啟動）==="
        start_once
        state=""
        for _ in $(seq 1 "${WAIT}"); do
            if grep -q "Managed nodes are active" "${OUT}"; then state=active; break; fi
            if grep -q "Aborting bringup" "${OUT}"; then state=aborted; break; fi
            kill -0 "${PID}" 2>/dev/null || { state=exited; break; }
            sleep 1
        done
        if [ "${state}" = active ]; then
            say "Nav2 好了（第 ${attempt} 次啟動）"
            return 0
        fi
        say "警告：Nav2 沒起來（${state:-${WAIT} s 逾時}），停掉重開"
        stop_all
    done
    say "錯誤：Nav2 ${TRIES} 次都沒起來，這隻狗導航會失敗"
    return 1
}

missing_node() {
    local n
    kill -0 "${PID}" 2>/dev/null || { echo "launch"; return; }
    for n in ${NODES}; do
        pgrep -f "__node:=${n}.*__ns:=/${NS}( |$)|__ns:=/${NS}.*__node:=${n}( |$)" > /dev/null || { echo "${n}"; return; }
    done
}

trap 'stop_all; rm -f "${OUT}"; exit 0' INT TERM

restarts=0
bring_up || { rm -f "${OUT}"; exit 1; }
while true; do
    sleep 2
    gone="$(missing_node)"
    [ -z "${gone}" ] && continue
    restarts=$((restarts + 1))
    if [ "${restarts}" -gt "${MAX_RESTARTS}" ]; then
        say "錯誤：${gone} 不見了，已經重開 ${MAX_RESTARTS} 次，不再重開"
        stop_all
        rm -f "${OUT}"
        exit 1
    fi
    say "警告：${gone} 不見了（執行中掛掉），整套重開（第 ${restarts} 次）"
    echo "=== nav2 重開（執行中，第 ${restarts} 次）==="
    stop_all
    bring_up || { rm -f "${OUT}"; exit 1; }
done
