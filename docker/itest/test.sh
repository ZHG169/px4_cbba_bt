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
#    bash docker/itest/test.sh batch1213  2026-12-13 這一批（Claude 跑過）：unit shared nodes（must_iface、skew_iface）itest（m3_close_tasks＋6 個情境）
#                                         sign（全隊簽章 require）coop（group S3 協同出價 A/B）replay（重播錄影的試驗）；BATCH_STEPS、BATCH_SCENARIOS 選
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

# ---------- 9 2026-12-13 這一批（Claude 跑；O3 甲、Nav2 擦近、一件事多台、must_return、時鐘偏差、簽章、協同出價、重播錄影）----------
#   bash docker/itest/test.sh batch1213        全部（約 100 分鐘）；BATCH_STEPS 選步驟，例如 BATCH_STEPS="nodes coop"
batch1213() {
    local steps="${BATCH_STEPS:-unit shared nodes itest sign coop replay}"
    say "=== 9 2026-12-13 這一批：${steps}"
    for st in ${steps}; do
        case "${st}" in
        unit|shared) "${st}" ;;
        nodes)
            # must_return、時鐘偏差的節點測試（uav1 容器，各自隔離的 domain／port）
            for t in must_iface skew_iface; do
                docker exec cbba_uav1 bash -lc "cd /home/ncrl/CBBA_BT && OUT=/tmp/cbba_${t} timeout 600 bash ros2_ws/src/swarm_cbba/test/${t}.sh" \
                    > "${OUT}/${t}.log" 2>&1
                say "--- ${t}：$(grep -c '^PASS' "${OUT}/${t}.log") PASS、$(grep -c '^FAIL' "${OUT}/${t}.log") FAIL"
                grep -E '^(FAIL|INFO)' "${OUT}/${t}.log" | cut -c1-300 | tee -a "${SUMMARY}"
            done ;;
        itest)
            # 一件事多台、O3 甲（A1）、Nav2 參數（Z2）：m3_close_tasks＋原本 6 個情境回歸
            SCENARIOS="${BATCH_SCENARIOS:-m3_close_tasks m3_two_persons m3_dog_spots_intruder s4_multi_dog m3_uav_absent m3_uav_fails patrol_events}" itest
            for f in "${OUT}"/itest_*.log; do
                grep -E '^\s+[✓✗·] (A1|M1|S1|Z2|D7) ' "$f" | cut -c1-400 | sed "s|^|  $(basename "$f" .log)：|" | tee -a "${SUMMARY}"
            done ;;
        sign)
            # 簽章：全隊（閘道、無人機、狗）security_mode require 跑一輪入侵情境；金鑰檔放這次的輸出目錄（不進 repo：out/ 在 .gitignore）
            local keys="${OUT}/keys.txt"
            { echo "# 測試用金鑰（每次隨機）：機號 key_id 金鑰"
              for a in 1 2 3 50 51 52 200; do echo "$a 1 $(head -c 32 /dev/urandom | od -An -tx1 | tr -d ' \n')"; done; } > "${keys}"
            local ckeys="/home/ncrl/CBBA_BT/${keys#"${REPO}/"}"
            python3 "${REPO}/docker/itest/itest.py" demo --world yard --scenario m3_two_persons --seed 7 --dog nav2 --kill-existing \
                ${ITEST_ARGS} --node-param security_mode=require --node-param "security_keys_file=${ckeys}" > "${OUT}/sign.log" 2>&1
            no_result "${OUT}/sign.log"
            rep=$(grep -o '報告：[^ ]*report.md' "${OUT}/sign.log" | tail -1 | sed 's/報告：//')
            say "--- 簽章 require（m3_two_persons）：$(grep -E '通過 [0-9]+、失敗 [0-9]+' "${OUT}/sign.log" | tail -1 | sed 's/；報告.*//') ${rep}"
            grep -E '^\s+✗' "${OUT}/sign.log" | cut -c1-300 | tee -a "${SUMMARY}"
            if [ -n "${rep}" ]; then
                local d; d=$(dirname "${rep}")
                say "    簽章：啟動 $(cat "${d}"/node_gcs.log "${d}"/stack_uav*.log "${d}"/dog_cbba_*.log 2>/dev/null | grep -c '簽章：require') 個節點；" \
                    "擋下的 $(cat "${d}"/node_gcs.log "${d}"/stack_uav*.log "${d}"/dog_cbba_*.log 2>/dev/null | grep -cE '沒簽章|驗不過|未授權的 issuer') 行"
            fi ;;
        coop)
            # 協同出價 A/B：itest group 場景三（G17）預設 vs coop_bidding=false
            for mode in on off; do
                local extra=""; [ "${mode}" = off ] && extra="--node-param coop_bidding=false"
                python3 "${REPO}/docker/itest/itest.py" group --dogs 3 --only S3 --kill-existing --no-video ${extra} \
                    > "${OUT}/coop_${mode}.log" 2>&1
                no_result "${OUT}/coop_${mode}.log"
                say "--- 協同出價 ${mode}（group S3）：$(grep -E '通過 [0-9]+、失敗 [0-9]+' "${OUT}/coop_${mode}.log" | tail -1 | sed 's/；報告.*//')"
                grep -E 'G17' "${OUT}/coop_${mode}.log" | grep -E '[✓✗]' | cut -c1-500 | tee -a "${SUMMARY}"
                grep -E '^\s+✗' "${OUT}/coop_${mode}.log" | cut -c1-300 | tee -a "${SUMMARY}"
            done ;;
        replay)
            # 重播錄影的試驗：錄即時的 gazebo.mp4＋Gazebo 狀態紀錄，跑完重播、錄、比
            python3 "${REPO}/docker/itest/itest.py" demo --world yard --scenario m3_two_persons --seed 7 --dog nav2 --kill-existing \
                --headless --no-video --gz-state-log > "${OUT}/replay_run.log" 2>&1
            no_result "${OUT}/replay_run.log"
            rep=$(grep -o '報告：[^ ]*report.md' "${OUT}/replay_run.log" | tail -1 | sed 's/報告：//')
            say "--- 重播試驗的那一輪（m3_two_persons，錄影開著）：$(grep -E '通過 [0-9]+、失敗 [0-9]+' "${OUT}/replay_run.log" | tail -1 | sed 's/；報告.*//') ${rep}"
            grep -E 'L1 主機負載' "${OUT}/replay_run.log" | sed -E 's/^\s+· //' | cut -c1-600 | tee -a "${SUMMARY}"
            if [ -n "${rep}" ]; then
                bash "${REPO}/docker/itest/gz_replay.sh" "$(dirname "${rep}")" > "${OUT}/replay.log" 2>&1
                tee -a "${SUMMARY}" < "${OUT}/replay.log"
            fi ;;
        *) say "不認得的步驟 ${st}" ;;
        esac
    done
}

# ---------- 10 8F 室內情境（2026-12-13，docs/sim_8f_plan.md）：1 台無人機＋3 隻狗 ----------
#   bash docker/itest/test.sh sim8f            unit → shared → 8F 的兩個情境（不錄影、不做影片）
#   SIM8F_STEPS="itest" SIM8F_ARGS="" bash docker/itest/test.sh sim8f    只跑情境、要錄影與影片
sim8f() {
    local steps="${SIM8F_STEPS:-unit shared itest}"
    say "=== 10 8F 室內情境：${steps}"
    for st in ${steps}; do
        case "${st}" in
        unit|shared) "${st}" ;;
        itest)
            for sc in ${SIM8F_SCENARIOS:-8f_elev_intrusion 8f_fire}; do
                python3 "${REPO}/docker/itest/itest.py" demo --world 8f --scenario "${sc}" --seed 7 --dog nav2 --kill-existing \
                    ${SIM8F_ARGS---headless --no-record --no-video} > "${OUT}/itest_${sc}.log" 2>&1
                no_result "${OUT}/itest_${sc}.log"
                rep=$(grep -o '報告：[^ ]*report.md' "${OUT}/itest_${sc}.log" | tail -1 | sed 's/報告：//')
                say "--- ${sc}：$(grep -E '通過 [0-9]+、失敗 [0-9]+' "${OUT}/itest_${sc}.log" | tail -1 | sed 's/；報告.*//') ${rep}"
                grep -E '^\s+[✓✗·] (E1|E2|A1|U2|T1|Z1|Z2|Z3|D5|D7|L1) ' "${OUT}/itest_${sc}.log" | cut -c1-500 | tee -a "${SUMMARY}"
            done ;;
        *) say "不認得的步驟 ${st}" ;;
        esac
    done
}

# ---------- 11 弱網換新流程（2026-12-15）：閘道注入角色組（TaskSpec、Group Commit）的掉包梯度，和舊流程對照 ----------
#   bash docker/itest/test.sh netgw            新流程（loss --dogs 3 --via-gateway）→ 舊流程（loss --dogs 3），同樣的掉包率與次數
#   NETGW_STEPS="new"、LOSS_LEVELS="0,30,70"（預設）、LOSS_TRIALS=20（預設）、GROUP_SIZE=3（預設；1 = 單獨任務）
#   一輪（3 個掉包率 × 20 次）約 25～30 分鐘；兩個流程約 1 小時
netgw() {
    local steps="${NETGW_STEPS:-new old}"
    say "=== 11 弱網換新流程：${steps}（掉包 ${LOSS_LEVELS:-0,30,70}，每級 ${LOSS_TRIALS:-20} 次）"
    for st in ${steps}; do
        local extra=""
        case "${st}" in
        new) extra="--via-gateway --group-size ${GROUP_SIZE:-3}" ;;
        old) extra="" ;;
        *) say "不認得的步驟 ${st}"; continue ;;
        esac
        # shellcheck disable=SC2086
        python3 "${REPO}/docker/itest/itest.py" loss --dogs 3 --levels "${LOSS_LEVELS:-0,30,70}" --trials "${LOSS_TRIALS:-20}" \
            ${extra} --kill-existing > "${OUT}/netgw_${st}.log" 2>&1
        no_result "${OUT}/netgw_${st}.log"
        say "--- ${st}：$(grep -E '通過 [0-9]+、失敗 [0-9]+' "${OUT}/netgw_${st}.log" | tail -1 | sed 's/；報告.*//') $(grep -o '報告：[^ ]*' "${OUT}/netgw_${st}.log" | tail -1)"
        grep -E '^\s+[✓✗·] L[0-9IX]+D? ' "${OUT}/netgw_${st}.log" | cut -c1-600 | tee -a "${SUMMARY}"
    done
}

# ---------- 12 搶走 all-or-nothing 組裡的角色（2026-12-16，docs/cbba_scope_single_vs_team.md 第 4 節）----------
#   bash docker/itest/test.sh g22             group 場景三（--only S3：G16、G17、G13、G22A、G22B、G21A、G21B），約 5～8 分鐘
g22() {
    say "=== 12 搶走 all-or-nothing 組裡的角色（group 場景三）"
    python3 "${REPO}/docker/itest/itest.py" group --dogs 3 --only S3 --kill-existing --no-video > "${OUT}/g22.log" 2>&1
    no_result "${OUT}/g22.log"
    say "--- group S3：$(grep -E '通過 [0-9]+、失敗 [0-9]+' "${OUT}/g22.log" | tail -1 | sed 's/；報告.*//') $(grep -o '報告：[^ ]*' "${OUT}/g22.log" | tail -1)"
    grep -E '^\s+[✓✗·] (G13|G22A|G22B|G21A|G21B) ' "${OUT}/g22.log" | cut -c1-600 | tee -a "${SUMMARY}"
}

case "${STAGE}" in
    g22) g22 ;;
    netgw) netgw ;;
    unit) unit ;;
    shared) shared ;;
    itest) itest ;;
    load) load ;;
    nav2exp) nav2exp ;;
    layers) layers ;;
    full) full ;;
    network) network ;;
    batch1213) batch1213 ;;
    sim8f) sim8f ;;
    all) unit && shared && itest ;;
    *) echo "用法：$0 [all|unit|shared|itest|load|nav2exp|layers|full|network|batch1213|sim8f|netgw|g22]"; exit 1 ;;
esac
say "=== SUMMARY 寫在 ${SUMMARY}"
