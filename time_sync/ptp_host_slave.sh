#!/usr/bin/env bash

# Linux host PTP hardware-timestamp slave.
# Run without arguments to enter the interface name and start immediately.

set -u

RUN_DIR=/run/v2x-ptp-slave
PROGRAM=${0##*/}

die() {
    echo "错误: $*" >&2
    exit 1
}

require_root() {
    [ "$(id -u)" -eq 0 ] || die "请使用 sudo 运行。"
}

require_command() {
    command -v "$1" >/dev/null 2>&1 || die "未找到 $1；Ubuntu/Debian 请执行：sudo apt install linuxptp ethtool"
}

find_phc() {
    local iface=$1 path
    path=$(readlink -f "/sys/class/net/$iface/device/ptp/"ptp* 2>/dev/null | head -n 1)
    [ -n "$path" ] || die "网卡 $iface 没有 PTP Hardware Clock，不能使用 -H。"
    [ -e "/dev/${path##*/}" ] || die "找不到 /dev/${path##*/}。"
    echo "/dev/${path##*/}"
}

stop_pid() {
    local name=$1 pid_file="$RUN_DIR/$1.pid" pid
    [ -f "$pid_file" ] || return 0
    pid=$(cat "$pid_file" 2>/dev/null || true)
    if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
        kill "$pid"
        sleep 1
        kill -0 "$pid" 2>/dev/null && kill -KILL "$pid" 2>/dev/null || true
    fi
    rm -f "$pid_file"
}

restore_time_services() {
    local service
    [ -f "$RUN_DIR/time-services.before" ] || return 0
    while IFS= read -r service; do
        [ -n "$service" ] && systemctl start "$service" 2>/dev/null || true
    done <"$RUN_DIR/time-services.before"
    rm -f "$RUN_DIR/time-services.before"
}

stop_all() {
    stop_pid phc2sys
    stop_pid ptp4l
    restore_time_services
}

check_no_conflict() {
    if pidof ptp4l >/dev/null 2>&1 || pidof phc2sys >/dev/null 2>&1; then
        die "检测到其他 ptp4l/phc2sys 进程。请先停止旧同步，避免 -S 与 -H 或多个实例同时运行。"
    fi
}

stop_time_services() {
    local service
    : >"$RUN_DIR/time-services.before"
    for service in chrony.service chronyd.service systemd-timesyncd.service ntp.service; do
        if systemctl is-active --quiet "$service" 2>/dev/null; then
            echo "$service" >>"$RUN_DIR/time-services.before"
            systemctl stop "$service" || die "无法停止 $service"
        fi
    done
}

start_slave() {
    local iface=$1 phc

    require_command ip
    require_command pidof
    require_command systemctl
    require_command ptp4l
    require_command phc2sys
    ip link show dev "$iface" >/dev/null 2>&1 || die "网卡不存在: $iface"
    ip link set dev "$iface" up || die "无法启用网卡 $iface"
    phc=$(find_phc "$iface")
    check_no_conflict

    mkdir -p "$RUN_DIR"
    : >"$RUN_DIR/ptp4l.log"
    : >"$RUN_DIR/phc2sys.log"
    printf '%s\n' "$iface" >"$RUN_DIR/interface"
    printf '%s\n' "$phc" >"$RUN_DIR/phc"
    stop_time_services

    nohup ptp4l -i "$iface" -H -4 -E -s -m \
        >>"$RUN_DIR/ptp4l.log" 2>&1 </dev/null &
    echo "$!" >"$RUN_DIR/ptp4l.pid"
    sleep 2
    kill -0 "$(cat "$RUN_DIR/ptp4l.pid")" 2>/dev/null || {
        tail -n 30 "$RUN_DIR/ptp4l.log" >&2
        restore_time_services
        die "ptp4l 启动失败。"
    }

    # Host: interface PHC -> CLOCK_REALTIME.
    nohup phc2sys -s "$iface" -c CLOCK_REALTIME -w -m \
        >>"$RUN_DIR/phc2sys.log" 2>&1 </dev/null &
    echo "$!" >"$RUN_DIR/phc2sys.pid"
    sleep 2
    kill -0 "$(cat "$RUN_DIR/phc2sys.pid")" 2>/dev/null || {
        tail -n 30 "$RUN_DIR/phc2sys.log" >&2
        stop_all
        die "phc2sys 启动失败。"
    }

    echo "上位机 PTP Slave 已启动：interface=$iface，PHC=$phc"
    echo "实时日志：sudo $PROGRAM logs"
    echo "停止同步：sudo $PROGRAM stop"
}

status() {
    local name pid
    for name in ptp4l phc2sys; do
        pid=$(cat "$RUN_DIR/$name.pid" 2>/dev/null || true)
        if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
            echo "$name: 运行中 (PID $pid)"
        else
            echo "$name: 未运行"
        fi
    done
    echo
    tail -n 10 "$RUN_DIR/ptp4l.log" 2>/dev/null || true
    tail -n 10 "$RUN_DIR/phc2sys.log" 2>/dev/null || true
}

require_root

action=${1:-start}
case "$action" in
    start)
        if [ -n "${2:-}" ]; then
            iface=$2
        else
            echo "可用网卡："
            ip -br link 2>/dev/null || true
            echo
            read -r -p "请输入连接 OBU 的有线网卡名: " iface
            [ -n "$iface" ] || die "网卡名不能为空。"
        fi
        start_slave "$iface"
        ;;
    stop)
        stop_all
        echo "上位机 PTP Slave 已停止，并恢复启动前运行的系统校时服务。"
        ;;
    status)
        status
        ;;
    logs)
        tail -n 30 -f "$RUN_DIR/ptp4l.log" "$RUN_DIR/phc2sys.log"
        ;;
    *)
        echo "用法: sudo $PROGRAM [start [网卡] | stop | status | logs]" >&2
        exit 2
        ;;
esac
