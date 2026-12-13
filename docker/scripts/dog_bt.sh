#!/usr/bin/env bash
# ============================================================
#  [uav 容器] 模擬裡跑伯宇的狗 BT（task_manager，2026-10-27），身體用方塊（sim 容器的 fake_nav_body.py）
#
#  2026-12-10 起用伯宇 bt_ws 12/09（d3db09a wip）的 task_manager：樹只送 ExecuteStep（/<ns>/execute_step），由他的 dog_adapter.py
#  叫 Nav2、雲台（start 一起開），套 docker/dog/task_manager_1209.patch（協同四項：task_progress、gate、看最新位置、Nav2 重送）。
#  不套 patch：DOG_PATCH=none dog_bt.sh prepare（20261210_104426_demo 是這樣跑的）。
#  11/20 版＋task_manager_1120.patch 要用時：
#    BOYU_SRC=<repo>/docs/reference/bt_ws_2026-11-20_6273c0a/bt_ws/src DOG_PATCH=<repo>/docker/dog/task_manager_1120.patch dog_bt.sh prepare
#  （11/20 版沒有 dog_adapter.py，start 會自動不開）
#
#  用法：
#    dog_bt.sh prepare                     從快照（BOYU_SRC，預設 docs/reference/bt_ws_src_2026-12-09_d3db09a_wip /bt_ws/src）複製 task_manager、
#                                          task_manager_interfaces 到 <repo>/dog_src，套 DOG_PATCH（預設 task_manager_1209.patch；
#                                          none = 不套；會先刪掉舊的 dog_src）
#    dog_bt.sh build                       編譯伯宇的 task_manager、task_manager_interfaces（handoff；2026-11-11 起介接層 task_id 改 uint64，見 docker/dog/task_manager_uint64.patch）
#                                          到 <repo>/dog_ws（overlay 在 ros2_ws/install 上；不碰共用的 ros2_ws/build、install）
#    dog_bt.sh start <ns> <機號> [任務檔]     啟動一隻狗的 dog_adapter.py（背景，log 在 /tmp/dog_adapter_<ns>.log）和 task_manager（前景；
#                                          itest 用 docker exec -d 開）；return_to_dock 的停靠點用環境變數 DOG_DOCK="x,y[,yaw]"
#                                          （沒給時 adapter 的預設是 (0, 0)：yard 是變壓器，要給）；DOG_INSPECT_MODES="rgb,thermal"；DOG_HW_FAULT="thermal"：故障注入（patch 第 8 項，itest m3_hw_fault），用這些模式 inspect 回 E_HW
#                                          是這隻狗 inspect 能用的模式（patch 第 7 項，預設 rgb）；DOG_TF_TOPIC=/tf_slow 時
#                                          adapter 改聽降頻的 TF（要有一個 tf_throttle 在跑：ros2 run task_manager tf_throttle，
#                                          照伯宇 12/09；itest 會開）；預設 /tf；
#                                          任務檔預設 docker/dog/idle_mission.yaml（不巡邏）；itest 給巡邏檔時照伯宇的巡檢線走（2026-11-05）
#    dog_bt.sh stop                        關掉全部的 task_manager、dog_adapter.py
#
#  一隻狗要三樣（itest.py demo --dog bt 會一起開）：
#    sim 容器   fake_nav_body.py --ns <ns>        方塊＋假 Nav2（/<ns>/navigate_to_pose）＋假雲台（/<ns>/ptz_inspect）＋TF
#    dog 容器   dog_bt.sh start <ns> <機號>       伯宇的 BT＋dog_adapter.py（這個腳本）
#    uav1 容器  swarm_cbba/cbba_node（cbba_v60.yaml）  和假狗時一樣
#
#  和伯宇預設不同的參數（他的程式不改，只給參數）：
#    nav_action  /<ns>/navigate_to_pose   他的預設 /navigate_to_pose 是全域的，3 隻狗會撞（12/09 起給 adapter）
#    ptz_action  /<ns>/ptz_inspect        同上
#    actions_file  registry/actions.yaml  adapter 用 timeout_s 當沒有 deadline 的步驟的期限
#    base_frame  <ns>/base_link           TF 的 frame 每隻分開（fake_nav_body.py 發 map → <ns>/base_link）
#    battery_topic /<ns>/battery          沒人發，用 battery_default 100
#    mission     docker/dog/idle_mission.yaml＋autostart:=true   沒有巡檢點；他的樹要第一次開始任務才建，
#                                         沒建時閒置中收到的外部任務不會開跑（task_manager_node.cpp 第 228 行）
#  他程式裡寫死的全域話題：/emergency_stop（3 隻一起急停）、/start_mission（3 隻一起重新載入任務檔）
#
#  環境變數：HANDOFF（預設 <repo>/dog_src：prepare 準備的副本，不進 repo）、BOYU_SRC、DOG_PATCH、DOG_WS（預設 <repo>/dog_ws）、DOG_DOCK
# ============================================================
set -eo pipefail

REPO="${CBBA_REPO:-/home/ncrl/CBBA_BT}"
HANDOFF="${HANDOFF:-${REPO}/dog_src}"
BOYU_SRC="${BOYU_SRC:-${REPO}/docs/reference/bt_ws_src_2026-12-09_d3db09a_wip /bt_ws/src}"   # 資料夾名稱尾端有空白（照原樣）
DOG_PATCH="${DOG_PATCH:-${REPO}/docker/dog/task_manager_1209.patch}"
DOG_WS="${DOG_WS:-${REPO}/dog_ws}"

source /opt/ros/jazzy/setup.bash
source "${REPO}/ros2_ws/install/setup.bash"

case "${1:-}" in
    prepare)
        if [ ! -d "${BOYU_SRC}/task_manager" ] || [ ! -d "${BOYU_SRC}/task_manager_interfaces" ]; then
            echo "找不到伯宇的快照：${BOYU_SRC}（不在 repo 裡，要另外放）"; exit 1
        fi
        rm -rf "${REPO}/dog_src"
        mkdir -p "${REPO}/dog_src"
        cp -r "${BOYU_SRC}/task_manager" "${BOYU_SRC}/task_manager_interfaces" "${REPO}/dog_src/"
        if [ -n "${DOG_PATCH}" ] && [ "${DOG_PATCH}" != "none" ]; then
            (cd "${REPO}/dog_src" && patch -p1 < "${DOG_PATCH}")
        fi
        echo "來源：${BOYU_SRC}；patch：${DOG_PATCH:-（不套）}"
        echo "完成：${REPO}/dog_src（接著 dog_bt.sh build；換過版本要先刪 ${DOG_WS}）"
        ;;
    build)
        if [ ! -d "${HANDOFF}/task_manager" ] || [ ! -d "${HANDOFF}/task_manager_interfaces" ]; then
            echo "找不到伯宇的 task_manager：${HANDOFF}（handoff 不在 repo 裡，要另外放）"; exit 1
        fi
        mkdir -p "${DOG_WS}"
        cd "${DOG_WS}"
        # --base-paths 直接指到 handoff，不複製；2026-11-11 起他的介接層 task_id 改 uint64（docker/dog/task_manager_uint64.patch），
        # 2026-11-13 起讀 current_task.spec（docker/dog/task_manager_spec.patch，要先套 uint64 的），
        # 他更新時覆蓋 handoff、照 patch 開頭的說明重套，再 build 一次
        python3 -m colcon build --base-paths "${HANDOFF}" \
            --build-base "${DOG_WS}/build" --install-base "${DOG_WS}/install" \
            --packages-select task_manager_interfaces task_manager --cmake-args -DCMAKE_BUILD_TYPE=Release
        echo "完成：${DOG_WS}/install（sim、uav 容器用之前都要 source）"
        ;;
    start)
        NS="${2:?用法：dog_bt.sh start <ns> <機號>}"
        ID="${3:?用法：dog_bt.sh start <ns> <機號>}"
        MISSION="${4:-${REPO}/docker/dog/idle_mission.yaml}"
        if [ ! -f "${DOG_WS}/install/setup.bash" ]; then
            echo "還沒編譯：先 dog_bt.sh build"; exit 1
        fi
        source "${DOG_WS}/install/setup.bash"
        PREFIX="$(ros2 pkg prefix task_manager)"
        SHARE="${PREFIX}/share/task_manager"
        # 12/09 起樹的每一步送給 adapter（/<ns>/execute_step）；adapter 先開，BT 第一步最多等 nav_wait_ms（5 s）
        if [ -x "${PREFIX}/lib/task_manager/dog_adapter.py" ]; then
            DOCK_ARG=()
            if [ -n "${DOG_DOCK:-}" ]; then
                IFS=',' read -r DX DY DYAW <<< "${DOG_DOCK}"
                DOCK_ARG=(-p "dock:=[${DX}, ${DY}, ${DYAW:-0.0}]")
            fi
            ros2 run task_manager dog_adapter.py --ros-args -r __ns:="/${NS}" -r __node:="${NS}_dog_adapter" \
                -p nav_action:="/${NS}/navigate_to_pose" -p ptz_action:="/${NS}/ptz_inspect" \
                -p base_frame:="${NS}/base_link" "${DOCK_ARG[@]}" \
                -p actions_file:="${REPO}/registry/actions.yaml" \
                -p "inspect_modes:=[${DOG_INSPECT_MODES:-rgb}]" \
                -p "hw_fault_modes:=[${DOG_HW_FAULT:-''}]" \
                -r "/tf:=${DOG_TF_TOPIC:-/tf}" \
                -p speak_templates_file:="${SHARE}/config/speak_templates.yaml" \
                > "/tmp/dog_adapter_${NS}.log" 2>&1 &
        fi
        # 直接 ros2 run（不用他的 launch）：節點名稱 <ns>_task_manager，stop 時用名稱比對節點本身
        exec ros2 run task_manager task_manager_node --ros-args -r __ns:="/${NS}" -r __node:="${NS}_task_manager" \
            -p mission_file:="${MISSION}" -p bt_file:="${SHARE}/bt/mission.xml" \
            -p autostart:=true -p agent_id:="${ID}" \
            -p nav_action:="/${NS}/navigate_to_pose" -p ptz_action:="/${NS}/ptz_inspect" \
            -p base_frame:="${NS}/base_link" -p battery_topic:="/${NS}/battery" \
            -p speak_templates_file:="${SHARE}/config/speak_templates.yaml" \
            -p task_update_topic:="/${NS}/task_update" -p task_kind_topic:="/${NS}/task_kind"
        ;;
    stop)
        # 比對執行檔路徑（無人機的 BT 叫 uavN_task_manager、執行檔 uav_task_manager_node，不能被關到）
        pkill -f "lib/task_manager/task_manager_node" || true
        pkill -f "lib/task_manager/dog_adapter.py" || true
        echo "已關掉 task_manager、dog_adapter.py"
        ;;
    *)
        echo "用法：$0 prepare | build | start <ns> <機號> [任務檔] | stop"; exit 1
        ;;
esac
