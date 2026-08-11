#!/usr/bin/env bash
# Source this file to select the ROS/DDS interface from the actual route to G1.
# It overrides the static CYCLONEDDS_URI from ~/setup_nav2.sh so scripts cannot
# silently use a disconnected VMware NIC.

_g1_setup_error() {
    echo "错误: $*" >&2
}

G1_RESTORE_NOUNSET=false
if [[ $- == *u* ]]; then
    G1_RESTORE_NOUNSET=true
    set +u
fi
if ! source "$HOME/setup_nav2.sh"; then
    _g1_setup_error "无法加载 $HOME/setup_nav2.sh"
    return 1 2>/dev/null || exit 1
fi
if [[ "$G1_RESTORE_NOUNSET" == true ]]; then
    set -u
fi

export G1_IP="${G1_IP:-192.168.123.164}"
if ! G1_ROUTE_OUTPUT="$(ip -4 route get "$G1_IP" 2>/dev/null)"; then
    _g1_setup_error "找不到到 G1($G1_IP) 的 IPv4 路由"
    return 1 2>/dev/null || exit 1
fi

if [[ "$G1_ROUTE_OUTPUT" =~ dev[[:space:]]+([^[:space:]]+) ]]; then
    export G1_NETWORK_INTERFACE="${BASH_REMATCH[1]}"
else
    _g1_setup_error "无法从路由解析 G1 网卡: $G1_ROUTE_OUTPUT"
    return 1 2>/dev/null || exit 1
fi

if [[ "$G1_ROUTE_OUTPUT" =~ src[[:space:]]+([^[:space:]]+) ]]; then
    export G1_LOCAL_IP="${BASH_REMATCH[1]}"
else
    _g1_setup_error "到 G1 的路由没有本机源地址: $G1_ROUTE_OUTPUT"
    return 1 2>/dev/null || exit 1
fi

if ! G1_LINK_STATE="$(ip -br link show dev "$G1_NETWORK_INTERFACE" 2>/dev/null)"; then
    _g1_setup_error "网卡 $G1_NETWORK_INTERFACE 不存在"
    return 1 2>/dev/null || exit 1
fi
if [[ "$G1_LINK_STATE" != *"LOWER_UP"* ]]; then
    _g1_setup_error "G1 网卡未连接: $G1_LINK_STATE"
    return 1 2>/dev/null || exit 1
fi

# CycloneDDS accepts inline XML. Bind discovery to the same interface selected
# by the kernel route; the Unitree SDK2 launch receives this interface as well.
export CYCLONEDDS_URI="<CycloneDDS xmlns=\"https://cdds.io/config\"><Domain><General><Interfaces><NetworkInterface name=\"$G1_NETWORK_INTERFACE\"/></Interfaces></General><Discovery><ParticipantIndex>none</ParticipantIndex><Peers><Peer address=\"$G1_IP\"/></Peers></Discovery></Domain></CycloneDDS>"

echo "G1 ROS 网络: $G1_LOCAL_IP@$G1_NETWORK_INTERFACE -> $G1_IP"

unset G1_ROUTE_OUTPUT G1_LINK_STATE G1_RESTORE_NOUNSET
unset -f _g1_setup_error
