#!/usr/bin/env bash
# ============================================================
#  [主機] 2026-12-10 這一批改動的測試（使用者跑，跑完把 SUMMARY 給 Claude 分析）
#
#  改動：swarm_interfaces 2.19.0（ExecuteStep 併伯宇的 attachment）、狗 BT 換伯宇 12/09＋task_manager_1209.patch（7 項）、
#        避碰（VO 方向＋大小、解除要離開 miss_clearance、yard 三角形停機位與參數）、zones v3（Z_PADS 縮小）、
#        新範本 gas_check／gauge_read、event_manager 的 locate: asset、itest（禁飛區挑點、Z3、C1、感測告警、fleet_caps）
#
#  用法：
#    bash docker/itest/test.sh            全部（unit → shared → itest）
#    bash docker/itest/test.sh unit       只跑單元測試（隔離目錄編譯，不碰共用的 ros2_ws/build、install、dog_ws）
#    bash docker/itest/test.sh shared     uav 容器重編共用 install（7 個套件）＋狗 BT prepare／build＋節點測試 zone_iface
#    bash docker/itest/test.sh itest      只跑 SITL 情境（要先 shared）
#    SCENARIOS="s4_multi_dog m3_uav_absent" bash docker/itest/test.sh itest   只跑指定的情境
#    ITEST_ARGS="" bash docker/itest/test.sh itest                           itest 的參數（預設 --headless --no-record --no-video：
#                                                                             不開視窗、不錄影、不做影片；空字串 = 全部照舊）
#    bash docker/itest/test.sh load       負載比較（2026-12-10）：LOAD_SCENARIOS 每個情境各跑「開視窗」「不開視窗」一次，
#                                         比較 L1（主機 CPU、load average、Nav2 等不到接單的次數）。只改了 itest.py，不用重編。
#                                         只要測試結果：帶 --no-video（跑完不做 2D 動畫、加標籤等後製；gazebo.mp4 照錄），一輪約 6 分鐘
#
#    bash docker/itest/test.sh nav2exp    Nav2「等不到接單」的實驗 E1／E2（docker/itest/nav2exp.sh：只開一隻狗的 Nav2＋方塊身體，
#                                         現在的 DDS 設定 vs Fast DDS 預設〔共享記憶體〕，各 600 s，約 25 分鐘）
#    bash docker/itest/test.sh layers     分層 A/B（2026-12-11，docker/itest/layer_ab.sh）：不改設定，依序加上 Nav2 → 相機 → 影像辨識 →
#                                         閘道＋event_manager＋CBBA → 錄影，每層 600 s；再逐一停掉各個來源各 300 s。約 95 分鐘。
#                                         LAYER_SEC、ABL_SEC、ABL=0 可以改（例：LAYER_SEC=300 ABL_SEC=120）
#    bash docker/itest/test.sh full       完整系統一輪（錄影開著、--soak 600：量滿 600 s），L1 印各容器的 RcvbufErrors 增量
#    bash docker/itest/test.sh network    弱網、斷網、分區（2026-12-11）：comm --dogs 3（含 C9 斷網、C10 分區）、loss --dogs 3
#                                         （LOSS_LEVELS 預設 30,70、LOSS_TRIALS 20）、demo blackout（新流程，閘道一起斷）
#  輸出：docker/itest/out/test_<時間>/（各步驟的 log）；最後印 SUMMARY（也寫在 summary.txt）
#  一輪 SITL 約 6 分鐘（不做影片；做影片約 15 分鐘）；全部 6 個情境約 40 分鐘
#  2026-12-10 晚：避碰的解除門檻改成 yield_exit（要重編 uav_px4_bt：unit、shared 都要跑）、L1 多記 Gazebo 的 real-time factor
# ============================================================
set -uo pipefail

REPO="$(cd "$(dirname "$0")/../.." && pwd)"
STAGE="${1:-all}"
OUT="${REPO}/docker/itest/out/test_$(date +%Y%m%d_%H%M%S)"
mkdir -p "${OUT}"
SUMMARY="${OUT}/summary.txt"
SNAP="${REPO}/docs/reference/bt_ws_src_2026-12-09_d3db09a_wip /bt_ws/src"   # 資料夾名稱尾端有空白（照原樣）
PATCH="${REPO}/docker/dog/task_manager_1209.patch"
PKGS="swarm_interfaces cbba_core swarm_cbba swarm_events px4_waypoint_node uav_px4_bt apriltag_fire_detector"
SCENARIOS="${SCENARIOS:-s4_multi_dog m3_two_persons m3_dog_spots_intruder m3_uav_absent m3_uav_fails patrol_events}"
LOAD_SCENARIOS="${LOAD_SCENARIOS:-m3_dog_spots_intruder s4_multi_dog}"
# 回歸預設不開 Gazebo 視窗、不錄影、不做影片（2026-12-10：關視窗 CPU 平均 26 → 17 %；影片的後製約 9 分鐘、不影響結果；
# 使用者：先不用錄影——俯瞰攝影機、下視相機的錄影也是模擬期間的負載）。Gazebo 跑的速度看 L1 的 real-time factor（gz_rtf.sh）。
# 要邊跑邊看、要影片：ITEST_ARGS="" bash docker/itest/test.sh itest
ITEST_ARGS="${ITEST_ARGS---headless --no-record --no-video}"

say() { echo "$*" | tee -a "${SUMMARY}"; }
# itest 沒跑出結果（例如一開始就被擋下）：印 log 最後幾行（2026-12-10：容器裡留著上一輪的節點，4 輪都沒跑、summary 只有空白）
no_result() {
    grep -qE '通過 [0-9]+、失敗 [0-9]+' "$1" && return 0
    say "    ⚠ 沒有結果，log 最後幾行（$1）："
    tail -8 "$1" | sed 's/^/      /' | tee -a "${SUMMARY}"
}

# ---------- 1 單元測試（隔離目錄） ----------
unit() {
    say "=== 1 單元測試（隔離目錄 ${OUT}/build）"
    mkdir -p "${OUT}/build" "${OUT}/dog/src"
    # 狗 BT：快照＋patch 複製到隔離目錄
    cp -r "${SNAP}/task_manager" "${SNAP}/task_manager_interfaces" "${OUT}/dog/src/"
    if ! (cd "${OUT}/dog/src" && patch -p1 -s < "${PATCH}"); then
        say "FAIL patch 套不上：${PATCH}"; return 1
    fi
    docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_DOMAIN_ID=93 \
        -v "${REPO}:/home/ncrl/CBBA_BT" -v "${OUT}/build:/out" -v "${OUT}/dog:/dog" cbba-robot:jazzy bash -c "
        source /opt/ros/jazzy/setup.bash && source /home/ncrl/CBBA_BT/ros2_ws/install/setup.bash
        cd /home/ncrl/CBBA_BT/ros2_ws
        python3 -m colcon --log-base /out/log build --build-base /out/build --install-base /out/install \
            --packages-select ${PKGS} --cmake-args -DCMAKE_BUILD_TYPE=Release > /out/colcon.log 2>&1 \
            && echo 'BUILD ok' || { echo 'BUILD FAIL（看 build/colcon.log）'; exit 1; }
        echo \"WARNINGS \$(cat /out/log/latest_build/*/stdout_stderr.log 2>/dev/null | grep -c 'warning:')\"
        source /out/install/setup.bash
        for d in cbba_core swarm_cbba swarm_events uav_px4_bt; do
            cd /out/build/\$d
            for t in test_*; do
                [ -x \"\$t\" ] && [ -f \"\$t\" ] || continue
                if timeout 600 ./\$t > /out/\$d.\$t.log 2>&1; then
                    echo \"PASS \$d/\$t \$(grep -o '\[  PASSED  \] [0-9]* tests' /out/\$d.\$t.log)\"
                else
                    echo \"FAIL \$d/\$t（看 build/\$d.\$t.log）\"
                fi
            done
        done
        cd /dog && python3 -m colcon --log-base /dog/log build --base-paths /dog/src --build-base /dog/build \
            --install-base /dog/install --packages-select task_manager_interfaces task_manager \
            --cmake-args -DCMAKE_BUILD_TYPE=Release > /dog/colcon.log 2>&1 \
            && echo 'DOG BUILD ok' || { echo 'DOG BUILD FAIL（看 dog/colcon.log）'; exit 1; }
        echo \"DOG WARNINGS \$(cat /dog/log/latest_build/*/stdout_stderr.log 2>/dev/null | grep -c 'warning:')\"
        source /dog/install/setup.bash
        timeout 300 /dog/build/task_manager/test_tree > /dog/test_tree.log 2>&1 \
            && echo \"PASS dog/test_tree \$(grep -o '\[  PASSED  \] [0-9]* tests' /dog/test_tree.log)\" \
            || echo 'FAIL dog/test_tree（看 dog/test_tree.log）'
        timeout 120 python3 /dog/src/task_manager/test/test_dog_adapter_retry.py /dog/src/task_manager/adapter > /dog/retry.log 2>&1 \
            && echo 'PASS dog/test_dog_adapter_retry' || echo 'FAIL dog/test_dog_adapter_retry（看 dog/retry.log）'
        python3 /dog/src/task_manager/adapter/step_server.py > /dog/step_server.log 2>&1 \
            && echo 'PASS dog/step_server 自我檢查' || echo 'FAIL dog/step_server（看 dog/step_server.log）'
    " 2>&1 | grep -v '^\[entrypoint' | tee -a "${SUMMARY}"
}

# ---------- 2 共用環境：uav 容器重編、狗 BT、節點測試 ----------
shared() {
    say "=== 2 共用環境（uav1 容器重編 7 個套件；狗 BT 換成 12/09＋patch）"
    docker exec cbba_uav1 bash -lc "source /opt/ros/jazzy/setup.bash && cd /home/ncrl/CBBA_BT/ros2_ws && \
        colcon build --symlink-install --packages-select ${PKGS}" > "${OUT}/shared_colcon.log" 2>&1 \
        && say "PASS 共用 install 重編" || { say "FAIL 共用 install 重編（看 shared_colcon.log）"; return 1; }
    docker exec cbba_dog1 bash -lc 'export PATH=/home/ncrl/CBBA_BT/docker/scripts:$PATH && dog_bt.sh prepare && \
        rm -rf /home/ncrl/CBBA_BT/dog_ws && dog_bt.sh build' > "${OUT}/dog_bt_build.log" 2>&1 \
        && say "PASS 狗 BT prepare／build" || { say "FAIL 狗 BT（看 dog_bt_build.log）"; return 1; }
    docker exec cbba_uav1 bash -lc 'cd /home/ncrl/CBBA_BT && timeout 400 bash ros2_ws/src/swarm_cbba/test/zone_iface.sh' \
        > "${OUT}/zone_iface.log" 2>&1
    say "zone_iface：$(grep -c '^PASS' "${OUT}/zone_iface.log") PASS、$(grep -c '^FAIL' "${OUT}/zone_iface.log") FAIL"
}

# ---------- 3 SITL 情境 ----------
itest() {
    say "=== 3 SITL 情境：${SCENARIOS}"
    for sc in ${SCENARIOS}; do
        python3 "${REPO}/docker/itest/itest.py" demo --world yard --scenario "${sc}" --seed 7 --dog nav2 --kill-existing ${ITEST_ARGS} \
            > "${OUT}/itest_${sc}.log" 2>&1
        no_result "${OUT}/itest_${sc}.log"
        rep=$(grep -o '報告：[^ ]*report.md' "${OUT}/itest_${sc}.log" | tail -1 | sed 's/報告：//')
        say "--- ${sc}：$(grep -E '通過 [0-9]+、失敗 [0-9]+' "${OUT}/itest_${sc}.log" | tail -1 | sed 's/；報告.*//') ${rep}"
        grep -E 'L1 主機負載' "${OUT}/itest_${sc}.log" | sed -E 's/^\s+· //' | cut -c1-900 | tee -a "${SUMMARY}"
        grep -E '^\s+✗' "${OUT}/itest_${sc}.log" | cut -c1-300 | tee -a "${SUMMARY}"
    done
}

# ---------- 4 負載比較：開視窗 vs 不開視窗 ----------
load() {
    say "=== 4 負載比較（開視窗 vs --headless）：${LOAD_SCENARIOS}"
    for sc in ${LOAD_SCENARIOS}; do
        for mode in window headless; do
            extra=""; [ "${mode}" = headless ] && extra="--headless"
            log="${OUT}/load_${sc}_${mode}.log"
            python3 "${REPO}/docker/itest/itest.py" demo --world yard --scenario "${sc}" --seed 7 --dog nav2 --no-video \
                --kill-existing ${extra} > "${log}" 2>&1
            no_result "${log}"
            say "--- ${sc}（${mode}）：$(grep -E '通過 [0-9]+、失敗 [0-9]+' "${log}" | tail -1 | sed 's/；報告.*//')"
            grep -E 'L1 主機負載' "${log}" | sed -E 's/^\s+· //' | cut -c1-900 | tee -a "${SUMMARY}"
            grep -E '^\s+✗' "${log}" | cut -c1-300 | tee -a "${SUMMARY}"
            grep -E '^\s+[✓·] E2 ' "${log}" | cut -c1-900 | tee -a "${SUMMARY}"
        done
    done
}

nav2exp() {
    say "=== 5 Nav2 實驗（nav2exp.sh）"
    bash "${REPO}/docker/itest/nav2exp.sh" 2>&1 | tee -a "${SUMMARY}"
}

layers() {
    say "=== 6 分層 A/B（layer_ab.sh，UDP 丟包從哪一層開始；約 95 分鐘）"
    bash "${REPO}/docker/itest/layer_ab.sh" > "${OUT}/layers.log" 2>&1
    rep=$(grep -o '報告：[^ ]*report.md' "${OUT}/layers.log" | tail -1 | sed 's/報告：//')
    if [ -n "${rep}" ] && [ -f "${rep}" ]; then
        say "--- 報告 ${rep}"
        sed -n '/^## 總表/,/^## 各時段細節/p' "${rep}" | head -30 | tee -a "${SUMMARY}"
    else
        say "    ⚠ 沒有報告，log 最後幾行："; tail -15 "${OUT}/layers.log" | sed 's/^/      /' | tee -a "${SUMMARY}"
    fi
}

full() {
    # 完整系統（2026-12-11）：錄影開著（最壞的情況：俯瞰攝影機＋三台下視相機的錄影），不開視窗、不做影片；
    # FULL_SEC：情境做完後系統照常跑，從開始算滿這麼多秒才檢查（itest --soak）。L1 印各容器的 RcvbufErrors 增量、Nav2 等不到接單
    local sc="${FULL_SCENARIO:-patrol_events}"
    say "=== 7 完整系統：${sc}（錄影開著，量 ${FULL_SEC:-600} s）"
    python3 "${REPO}/docker/itest/itest.py" demo --world yard --scenario "${sc}" --seed 7 --dog nav2 --kill-existing \
        --headless --no-video --soak "${FULL_SEC:-600}" > "${OUT}/full_${sc}.log" 2>&1
    no_result "${OUT}/full_${sc}.log"
    rep=$(grep -o '報告：[^ ]*report.md' "${OUT}/full_${sc}.log" | tail -1 | sed 's/報告：//')
    say "--- ${sc}：$(grep -E '通過 [0-9]+、失敗 [0-9]+' "${OUT}/full_${sc}.log" | tail -1 | sed 's/；報告.*//') ${rep}"
    grep -E 'L1 主機負載' "${OUT}/full_${sc}.log" | sed -E 's/^\s+· //' | cut -c1-900 | tee -a "${SUMMARY}"
    grep -E '^\s+✗' "${OUT}/full_${sc}.log" | cut -c1-300 | tee -a "${SUMMARY}"
}

network() {
    # 弱網、斷網、分區（2026-12-11）：協定版本 5、CB-4、閘道加進來之後重跑
    #   comm --dogs 3（C0～C10：C9 100% 斷網、C10 網路分區）→ loss --dogs 3（掉包 LOSS_LEVELS，每級 LOSS_TRIALS 次）
    #   → demo blackout（新流程：閘道＋event_manager＋角色組，閘道也一起斷）
    say "=== 8 弱網、斷網、分區"
    python3 "${REPO}/docker/itest/itest.py" comm --dogs 3 --kill-existing > "${OUT}/net_comm.log" 2>&1
    no_result "${OUT}/net_comm.log"
    say "--- comm：$(grep -E '通過 [0-9]+、失敗 [0-9]+' "${OUT}/net_comm.log" | tail -1 | sed 's/；報告.*//') $(grep -o '報告：[^ ]*' "${OUT}/net_comm.log" | tail -1)"
    grep -E '^\s+✗' "${OUT}/net_comm.log" | cut -c1-300 | tee -a "${SUMMARY}"
    python3 "${REPO}/docker/itest/itest.py" loss --dogs 3 --levels "${LOSS_LEVELS:-30,70}" --trials "${LOSS_TRIALS:-20}" \
        --kill-existing > "${OUT}/net_loss.log" 2>&1
    no_result "${OUT}/net_loss.log"
    say "--- loss：$(grep -E '通過 [0-9]+、失敗 [0-9]+' "${OUT}/net_loss.log" | tail -1 | sed 's/；報告.*//') $(grep -o '報告：[^ ]*' "${OUT}/net_loss.log" | tail -1)"
    grep -E '^\s+✗' "${OUT}/net_loss.log" | cut -c1-300 | tee -a "${SUMMARY}"
    python3 "${REPO}/docker/itest/itest.py" demo --world yard --scenario blackout --seed 7 --dog nav2 --kill-existing \
        --headless --no-record --no-video > "${OUT}/net_blackout.log" 2>&1
    no_result "${OUT}/net_blackout.log"
    say "--- blackout：$(grep -E '通過 [0-9]+、失敗 [0-9]+' "${OUT}/net_blackout.log" | tail -1 | sed 's/；報告.*//') $(grep -o '報告：[^ ]*' "${OUT}/net_blackout.log" | tail -1)"
    grep -E '^\s+✗' "${OUT}/net_blackout.log" | cut -c1-300 | tee -a "${SUMMARY}"
}

case "${STAGE}" in
    unit) unit ;;
    shared) shared ;;
    itest) itest ;;
    load) load ;;
    nav2exp) nav2exp ;;
    layers) layers ;;
    full) full ;;
    network) network ;;
    all) unit && shared && itest ;;
    *) echo "用法：$0 [all|unit|shared|itest|load|nav2exp|layers|full|network]"; exit 1 ;;
esac
say "=== SUMMARY 寫在 ${SUMMARY}"
