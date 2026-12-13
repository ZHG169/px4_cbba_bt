#!/usr/bin/env bash
# ============================================================
#  [uav / dog / gcs 容器] 網路分區（2026-12-11，itest comm 的 C10）：mesh 網卡「收不到」指定來源 IP 的封包
#
#  和 mesh_tc.sh（全部丟、只在送出端）不同：這裡在收的那端用 tc ingress 過濾來源 IP，所以可以只斷「某幾台」——
#  兩群各自在自己的容器設定對方的 IP，就變成兩群互相聽不到、群內照常。CBBA 是 multicast，目的地都一樣，只能看來源。
#
#  用法：
#    mesh_partition.sh set 172.30.0.13 172.30.0.51 …   收不到這些 IP 送來的封包
#    mesh_partition.sh show
#    mesh_partition.sh clear                           恢復（拿掉 ingress 過濾，不動 mesh_tc.sh 的設定）
# ============================================================
set -euo pipefail

: "${MESH_IP:?這個容器沒有 mesh 網卡}"
IFACE="$(ip -o -4 addr show | awk -v ip="${MESH_IP}" '{split($4, a, "/"); if (a[1] == ip) print $2}')"
IFACE="${IFACE%%@*}"
[ -n "${IFACE}" ] || { echo "找不到 IP 為 ${MESH_IP} 的網卡"; exit 1; }

case "${1:-show}" in
    set)
        shift
        [ "$#" -gt 0 ] || { echo "要給至少一個來源 IP"; exit 1; }
        sudo tc qdisc del dev "${IFACE}" ingress 2>/dev/null || true
        sudo tc qdisc add dev "${IFACE}" ingress
        for ip in "$@"; do
            sudo tc filter add dev "${IFACE}" parent ffff: protocol ip prio 1 u32 match ip src "${ip}/32" action drop
        done
        echo "[mesh_partition] ${IFACE} (${MESH_IP})：收不到 $*"
        ;;
    clear)
        sudo tc qdisc del dev "${IFACE}" ingress 2>/dev/null || true
        echo "[mesh_partition] ${IFACE}：已恢復"
        ;;
    show)
        tc filter show dev "${IFACE}" parent ffff: 2>/dev/null || true
        ;;
    *)
        echo "用法：mesh_partition.sh set <IP>… | show | clear"
        exit 1
        ;;
esac
