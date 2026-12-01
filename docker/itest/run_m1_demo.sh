#!/usr/bin/env bash
# M1 展示的三個情境依序跑（2026-11-30）：無人機執行端、火警（空地協同＋狗用 Nav2）、入侵（團隊型 CBBA）。
# 每個情境的輸出在 docker/itest/out/<時間>_demo/，最後印出三份報告的路徑和 PASS／FAIL。
#
#   bash docker/itest/run_m1_demo.sh            三個都跑
#   bash docker/itest/run_m1_demo.sh s2 s3      只跑指定的（s1、s2、s3）
#   SEED=11 DOG=bt bash docker/itest/run_m1_demo.sh   換種子、換狗的模式（預設 7、nav2）
#
# 某一個失敗照樣往下跑（不同情境互不影響）；結束碼 = 失敗的情境數
set -u
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SEED="${SEED:-7}"
DOG="${DOG:-nav2}"
declare -A SCENARIO=([s1]=m1_s1_uav [s2]=m1_s2_fire [s3]=m1_s3_intrusion)
RUN=("$@")
[ ${#RUN[@]} -eq 0 ] && RUN=(s1 s2 s3)

cd "${REPO}" || exit 1
SUMMARY=()
FAILED=0
for key in "${RUN[@]}"; do
    sc="${SCENARIO[${key}]:-}"
    if [ -z "${sc}" ]; then
        echo "[m1_demo] 不認得 ${key}（要 s1、s2、s3）"
        FAILED=$((FAILED + 1))
        continue
    fi
    echo "================ ${key}：${sc}（seed ${SEED}、--dog ${DOG}）================"
    before="$(ls -td docker/itest/out/*_demo 2>/dev/null | head -1)"
    python3 docker/itest/itest.py demo --world yard --scenario "${sc}" --seed "${SEED}" --dog "${DOG}" --kill-existing
    rc=$?
    out="$(ls -td docker/itest/out/*_demo 2>/dev/null | head -1)"
    [ "${out}" = "${before}" ] && out="（沒有產生輸出）"
    fails=0
    [ -f "${out}/report.md" ] && fails="$(grep -cE '^\| [A-Z][0-9]+ .*\| FAIL \|' "${out}/report.md")"
    if [ "${rc}" -ne 0 ] || [ "${fails}" -gt 0 ]; then
        FAILED=$((FAILED + 1))
        SUMMARY+=("${key} ${sc}：FAIL（${fails} 項）  ${out}/report.md")
    else
        SUMMARY+=("${key} ${sc}：PASS  ${out}/report.md")
    fi
done

echo
echo "================ M1 展示：結果 ================"
printf '%s\n' "${SUMMARY[@]}"
exit "${FAILED}"
