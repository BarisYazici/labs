#!/bin/bash
# Best-effort RT tuning for franka_ros2 running kIgnore on a NON-RT kernel.
# Run on the HOST before launching the station. Ported from the droid stack's
# nuc_rt_tune.sh. Not a substitute for PREEMPT_RT, but removes the worst latency
# sources (governor, deep C-states, RT throttling, NIC coalescing).
#
# Pair with the docker-compose franka-robot service (cpuset "2-7", SYS_NICE,
# rtprio/memlock ulimits) so libfranka's internal thread can take SCHED_FIFO.
set -euo pipefail

FR3_IFACE="${FR3_IFACE:-enp0s31f6}"   # NIC on the 172.16.0.x FR3 subnet
ISOL_CPUS="${ISOL_CPUS:-2-7}"          # must match the franka-robot cpuset

echo "[rt-tune] cpufreq governor -> performance"
for g in /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor; do
  [ -w "$g" ] && echo performance | sudo tee "$g" >/dev/null || true
done

echo "[rt-tune] disable RT throttling (sched_rt_runtime_us = -1)"
sudo sysctl -w kernel.sched_rt_runtime_us=-1 >/dev/null

echo "[rt-tune] pin /dev/cpu_dma_latency = 0 (block deep C-states)"
# Hold the file open so the 0us latency request persists; detached.
sudo bash -c 'exec 9<>/dev/cpu_dma_latency; printf "\x00\x00\x00\x00" >&9; (while true; do sleep 3600; done) <&9 &' || true

echo "[rt-tune] disable NIC interrupt coalescing on ${FR3_IFACE}"
sudo ethtool -C "${FR3_IFACE}" rx-usecs 0 tx-usecs 0 2>/dev/null || \
  echo "  (ethtool coalescing not supported on ${FR3_IFACE}; skipping)"

echo "[rt-tune] done. (Optional: add 'isolcpus=${ISOL_CPUS} nohz_full=${ISOL_CPUS} rcu_nocbs=${ISOL_CPUS}'"
echo "          to the GRUB cmdline + reboot to hard-isolate the control cores.)"
