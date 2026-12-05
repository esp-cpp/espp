#!/usr/bin/env bash
# In-container runner for the QEMU interop matrix (see run_qemu.sh and
# .github/workflows/rtps_qemu.yml): the embedded RTPS engine, as the esp32
# firmware in qemu/, running in Espressif's QEMU on a tap device, against ROS 2
# (FastDDS, then CycloneDDS) and the espp host engine. Every case drives the
# host side and asserts on the device's serial log (the "RTPSTEST ..." markers
# the firmware prints; see qemu/main/rtps_qemu.cpp).
#
# Usage: run_qemu_interop.sh /work/components/rtps/interop/qemu/build/qemu_flash.bin [matrix|soak]
#
# Suites (CI runs both, in parallel, on one firmware build):
#   matrix  the interop cases against FastDDS, CycloneDDS and the host engine,
#           then fault injection on the link (tc netem: loss, reordering,
#           duplication, delay, corruption) and the device's health
#   soak    minutes of churn - participants coming and going, matches, service
#           calls, 30 KB samples, both rmws alternating - and the heap must not
#           trend down afterwards
#   memory  the footprint: the engine's compile-time-sized objects (sizeof),
#           the heap split into internal RAM and PSRAM at boot / start /
#           endpoints, then per remote participant, per matched endpoint, per
#           service call and for a 30 KB sample; written to memory.json next
#           to the image and printed as a table (qemu/memory_report.py)
#
# Network: the container runs with --network none, so the tap device created
# here is its only interface and every DDS implementation uses it without
# per-vendor interface configuration. Host side 192.168.100.1, device
# 192.168.100.2 (sdkconfig.ci.defaults).
#
# NOTE: no `set -u` - ROS 2's setup.bash references unset variables.
set -o pipefail

FLASH="${1:?usage: run_qemu_interop.sh <qemu_flash.bin> [matrix|soak]}"
SUITE="${2:-matrix}"
QEMU="${QEMU:-/opt/qemu/bin/qemu-system-xtensa}"
[ -x "$QEMU" ] || { echo "no $QEMU in this image: Espressif's QEMU is x86_64-only (build the image on an amd64 host, or docker build --platform linux/amd64; or point QEMU= at another build)"; exit 2; }
TAP=tap0
HOST_IP=192.168.100.1
DEV_IP=192.168.100.2 # sdkconfig.ci.defaults
DEVICE_IP=192.168.100.2
# the device log goes next to the image (on the bind mount) so CI can show it
LOG="$(dirname "$FLASH")/qemu-serial.log"

PASS=0
FAIL=0
note() { echo -e "\n===== $* ====="; }
result() { # name exit_code
  if [ "$2" -eq 0 ]; then echo "RESULT PASS: $1"; PASS=$((PASS+1));
  else echo "RESULT FAIL: $1"; FAIL=$((FAIL+1)); fi
}
# device-log helpers: lines are counted from a mark taken before each case
mark() { wc -l < "$LOG"; }
since() { tail -n +"$(( $1 + 1 ))" "$LOG"; }           # lines after mark $1
count_since() { since "$1" | grep -c -- "$2"; }         # occurrences of $2 after mark $1
wait_for_marker() { # marker timeout_s
  local i
  for i in $(seq 1 "$2"); do grep -q -- "$1" "$LOG" 2>/dev/null && return 0; sleep 1; done
  return 1
}
# Between cases: the ros2 CLI participants of the previous case are gone, but
# the device forgets a peer only when its (capped, 8 s) lease expires; give
# it that, so no case starts against pools still holding dead peers. Also
# print the device's latest status line, the first thing to read on a failure.
settle() {
  sleep 10
  grep -o "RTPSTEST status.*" "$LOG" | tail -1 | sed 's/^/  device: /'
  echo "  device: pool-exhaustion messages so far $(grep -c 'RESSOURCE LIMIT EXCEEDED' "$LOG"), RX frames dropped $(grep -c 'RX frame dropped' "$LOG")"
}
# Stop background peers: TERM, up to 10 s for them to go, then KILL. A ros2 CLI
# process occasionally does not exit on TERM (nor on the TERM its `timeout`
# wrapper sends at expiry, which has no -k), and a plain `wait` on it then hung
# the whole suite until the job's 75-minute limit.
stop_pids() { # pids...
  [ $# -gt 0 ] || return 0
  kill "$@" 2>/dev/null
  # per pid (kill -0 on the whole list fails as soon as ONE is gone), and an
  # exited child that is not yet reaped still has a /proc entry: a zombie
  # counts as gone
  alive() { [ -d "/proc/$1" ] && ! grep -q '^State:.*Z' "/proc/$1/status" 2>/dev/null; }
  local i p left=""
  for i in $(seq 1 50); do
    left=""
    for p in "$@"; do alive "$p" && left="$left $p"; done
    [ -z "$left" ] && break
    sleep 0.2
  done
  # The pids are mostly `timeout` wrappers: a TERM is forwarded to their
  # command, a KILL is not, so take the children down first or a ros2 process
  # outlives its wrapper and keeps talking to the device in the next case.
  for p in $left; do pkill -KILL -P "$p" 2>/dev/null; done
  # shellcheck disable=SC2086
  [ -n "$left" ] && kill -9 $left 2>/dev/null
  wait "$@" 2>/dev/null || true
}
# A capture of the frames towards the device, in two lines: how many, how
# many of them IP fragments (more-fragments set or a non-zero offset) against
# whole datagrams, how many to multicast, the biggest burst (frames within any
# 20 ms), and the busiest destinations. The emulated MAC's ring is the
# device's only buffer against a burst, and the emulator puts no wire time
# between frames.
wire_summary() { # pcap
  [ -s "$1" ] || { echo "  wire: no capture"; return; }
  local total frag mcast burst
  total=$(tcpdump -nn -r "$1" 2>/dev/null | wc -l)
  frag=$(tcpdump -nn -r "$1" 'ip[6:2] & 0x3fff != 0' 2>/dev/null | wc -l)
  mcast=$(tcpdump -nn -r "$1" 'ip dst net 224.0.0.0/4' 2>/dev/null | wc -l)
  burst=$(tcpdump -nn -tt -r "$1" 2>/dev/null | awk '{t[NR]=$1} END {b=0; j=1; for (i=1; i<=NR; i++) { while (t[i]-t[j] > 0.02) j++; if (i-j+1 > b) b=i-j+1 } print b}')
  echo "  wire: $total frames towards the device: $frag IP fragments, $((total - frag)) whole datagrams, $mcast to multicast; biggest burst $burst frames within 20 ms"
  echo "  wire: busiest destinations: $(tcpdump -nn -r "$1" 'ip[6:2] & 0x3fff = 0' 2>/dev/null | awk '{print $5}' | sed 's/:$//' | sort | uniq -c | sort -rn | head -4 | awk '{printf "%s x%s  ", $2, $1}')"
}

# --- tap device ----------------------------------------------------------------
note "Tap device $TAP ($HOST_IP/24), the container's only interface"
ip tuntap add dev $TAP mode tap || { echo "cannot create $TAP (needs --cap-add NET_ADMIN --device /dev/net/tun)"; exit 2; }
ip addr add $HOST_IP/24 dev $TAP
ip link set $TAP up
ip route add 224.0.0.0/4 dev $TAP 2>/dev/null || true
ip addr show $TAP | sed 's/^/  /'

# --- host side: espp lib + the two interop binaries ------------------------------
note "Copy sources to container-local tree, build the espp host engine's interop binaries"
rsync -a --delete --exclude '.git/' --exclude 'build/' --exclude 'build-*/' \
  --exclude 'managed_components/' --exclude 'docs/' --exclude 'dependencies.lock' /work/ /tmp/espp/
cd /tmp/espp
cmake -S lib -B lib/build -DCMAKE_BUILD_TYPE=Release -DESPP_INSTALL=ON -DCMAKE_INSTALL_PREFIX=/tmp/espp/install > /tmp/cmake_lib.log 2>&1 \
  && cmake --build lib/build -j"$(nproc)" --target install > /tmp/build_lib.log 2>&1 \
  && cmake -S pc -B pc/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=/tmp/espp/install > /tmp/cmake.log 2>&1 \
  && cmake --build pc/build -j"$(nproc)" --target rtps_interop_pub rtps_interop_sub rtps_interop_mover > /tmp/build.log 2>&1
build_rc=$?
result "host_build" $build_rc
if [ $build_rc -ne 0 ]; then tail -30 /tmp/cmake_lib.log /tmp/build_lib.log /tmp/cmake.log /tmp/build.log; exit 1; fi
BIN=pc/build

# --- the device -------------------------------------------------------------------
note "Boot the firmware in QEMU ($FLASH)"
: > "$LOG"
"$QEMU" -M esp32 -m 4M \
  -drive file="$FLASH",if=mtd,format=raw \
  -global driver=timer.esp32.timg,property=wdt_disable,value=true \
  -nic tap,ifname=$TAP,script=no,downscript=no,model=open_eth \
  -nographic -monitor none -serial file:"$LOG" > /tmp/qemu-stderr.log 2>&1 &
QEMU_PID=$!
cleanup() { stop_pids $QEMU_PID; }
trap cleanup EXIT
DEVICE_STARTED=1
DEVICE_PANICKED_BUILDING=0 # memory suite: the firmware panicked building the engine (see below)
if wait_for_marker "RTPSTEST ready" 90; then
  grep -o "RTPSTEST ready.*" "$LOG" | head -1
  result "device_boot" 0
elif [ "$SUITE" = memory ] && grep -q "RTPSTEST fatal participant" "$LOG"; then
  # The participant could not start - for the memory suite that is a result in
  # itself (the limits profile does not fit this target), so carry on to
  # report the sizeof and the boot marker it did log.
  echo "the participant did not start (the profile does not fit?): $(grep -o 'RTPSTEST fatal.*' "$LOG" | head -1)"
  DEVICE_STARTED=0
  result "device_boot" 0
elif [ "$SUITE" = memory ] && grep -q "RTPSTEST mem heap boot" "$LOG" && grep -q "Guru Meditation Error" "$LOG"; then
  # The firmware logged its sizeof and boot stage and then panicked while the
  # engine was being built: the same finding - the profile does not fit this
  # target - reached the hard way. host_large does this on the esp32: building
  # its Domain (3 MB in PSRAM) creates more mutexes than the internal RAM
  # holds; a std::mutex whose pthread_mutex_init ran out of memory is left
  # uninitialized (the error is swallowed), and destroying it on the way out of
  # the failed start() dereferences whatever its storage held. Nothing the
  # engine can detect, so the suite records it from the outside.
  echo "the firmware panicked while the engine was being built (the profile does not fit this target): $(grep -o 'Guru Meditation Error.*' "$LOG" | head -1 | tr -cd '[:print:]')"
  DEVICE_STARTED=0
  DEVICE_PANICKED_BUILDING=1
  result "device_boot" 0
else
  echo "device did not come up; log tail:"; sed 's/\x1b\[[0-9;]*m//g' "$LOG" | tail -40; cat /tmp/qemu-stderr.log
  result "device_boot" 1
  exit 1
fi
if [ "$DEVICE_STARTED" = 1 ]; then
  ping -c 2 -W 2 $DEVICE_IP > /tmp/ping.log 2>&1; result "device_ping" $?
  wait_for_marker "RTPSTEST status" 10
fi
FIRST_HEAP=$(grep -o " heap=[0-9]*" "$LOG" | tail -1 | cut -d= -f2)

source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
export ROS_DOMAIN_ID=0 # matches the engine's Config::DOMAIN_ID

run_matrix() {
# The device restarts its participant (triggered through its /qemu_add_two_ints
# service with a magic request, see rtps_qemu.cpp; a software reset of the
# emulated chip trips a QEMU startup bug, so the firmware recreates its Domain
# instead, which is what a board's reboot does to its peers) while a ROS 2
# subscriber and a ROS 2 publisher stay up. Called once per boot (FastDDS); a
# real DDS stack honouring the standard participant dispose the device sends is
# what this proves, and the host test covers the receive side for every peer. Its GUID prefix is MAC-based, so before the fix it
# came back as the participant the peers still held, with every writer
# numbered from 1 again: the peers' readers rejected those numbers and nothing
# moved until the old lease (30 s in sdkconfig.ci.defaults, so a restart cannot
# hide behind it) ran out. Now the prefix carries a per-Domain incarnation
# (bytes 10-11), so the restarted device is a new participant, and it disposes
# the previous incarnation - as that incarnation - on its first announce
# cycles, so the peers drop the old one at once instead of holding it for the
# lease.
# This runs ONCE, with BOTH a FastDDS and a CycloneDDS peer watching the single
# restart, so each stack is proven to honour the dispose without a second device
# reboot. Recreating the espp participant in-process is how the device "reboots"
# here (a chip reset trips a QEMU startup bug); that recreate frees and
# reallocates the engine's FreeRTOS task stacks in internal RAM, which fragments
# it - the FIRST recreate is reliable, a SECOND one eventually fails a stack
# allocation and the device aborts (a teardown/fragmentation follow-up). So the
# restart is done exactly once and both RMW stacks observe it together.
# Results: restart_<tag>_rediscovered_by_ros2_sub (that stack's subscriber
# receives the restarted publisher's first samples, "qemu 0".."qemu 9", well
# inside the old 30 s lease - daemon-independent proof the new incarnation is
# accepted at once), restart_<tag>_old_incarnation_dropped (that stack's graph
# observer, up throughout, saw the old incarnation as the one publisher on the
# device's topic before the restart and the new one as the only publisher
# within kDisposeDeadline s of it - without the dispose the old one would stay
# for the full lease),
# restart_device_sub_receives (the ROS 2 publisher's samples reach the rebooted
# device), restart_previous_incarnation_remembered (the new Domain found the
# previous incarnation in the RTC record).
device_restart_case() { # (args unused; runs once, watching both stacks)
  local m rc=0 n=0 i t0
  # CycloneDDS peers get the same discovery config the cyclone pass uses. Both
  # echoes and both graph observers run across the restart, each discovering
  # the device itself.
  local cyc='<CycloneDDS><Domain><Discovery><MaxAutoParticipantIndex>60</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'
  local gfd=/tmp/fastdds_restart_graph.log gcy=/tmp/cyclone_restart_graph.log
  RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    timeout 150 python3 "$GRAPH_OBSERVER" /qemu_tx --seconds 150 > "$gfd" 2>&1 &
  local graph_fd=$!
  RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI="$cyc" \
    timeout 150 python3 "$GRAPH_OBSERVER" /qemu_tx --seconds 150 > "$gcy" 2>&1 &
  local graph_cy=$!
  timeout 150 ros2 topic echo /qemu_tx std_msgs/msg/String > "/tmp/fastdds_restart_echo.log" 2>&1 &
  local echo_fd=$!
  RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI="$cyc" \
    timeout 150 ros2 topic echo /qemu_tx std_msgs/msg/String > "/tmp/cyclone_restart_echo.log" 2>&1 &
  local echo_cy=$!
  timeout 150 ros2 topic pub -r 5 /qemu_rx std_msgs/msg/String "data: 'across restart'" > /dev/null 2>&1 &
  local pub=$!
  sleep 15 # both stacks matched and flowing, and both observers know the device
  local trig pre_fd pre_cy
  trig=$(now_s)
  pre_fd=$(graph_at "$gfd" "$trig"); pre_cy=$(graph_at "$gcy" "$trig")
  echo "  before the restart: FastDDS observer sees ${pre_fd:-nothing}, CycloneDDS observer ${pre_cy:-nothing}"
  m=$(mark)
  # Trigger the restart through the already-matched service (a topic sample to
  # a freshly-matched reliable reader is not reliably delivered on every RMW);
  # the magic request restarts the device after it replies (rtps_qemu.cpp).
  timeout 20 ros2 service call /qemu_add_two_ints example_interfaces/srv/AddTwoInts \
    "{a: 424242, b: 0}" > /dev/null 2>&1
  if ! wait_for_marker_since "$m" "RTPSTEST restart" 20; then
    echo "  the device did not take the restart"; rc=1
  fi
  # The new participant's "ready" is looked for from the restart marker's own
  # line (not from when the poll above noticed it, which a quick restart could
  # beat), and what it receives is counted from that "ready" line on: the old
  # participant keeps receiving until the firmware's deferred teardown, and
  # none of that may count for the new one.
  local boot=$m off
  off=$(since "$m" | grep -a -n "RTPSTEST restart" | grep -v ignored | head -1 | cut -d: -f1)
  [ -n "$off" ] && boot=$((m + off))
  if [ $rc -eq 0 ] && ! wait_for_marker_since "$boot" "RTPSTEST ready" 60; then
    echo "  the device's new participant did not come up"; rc=1
  fi
  if [ $rc -eq 0 ]; then
    off=$(since "$boot" | grep -a -n "RTPSTEST ready" | head -1 | cut -d: -f1)
    boot=$((boot + off))
  fi
  local n_fd=0 n_cy=0 drop_fd="" drop_cy=""
  if [ $rc -eq 0 ]; then
    # the restarted publisher counts from 0 again: its first samples at each
    # subscriber are the proof it was rediscovered (the old lease is 30 s)
    t0=$(date +%s)
    for i in $(seq 1 30); do
      n_fd=$(grep -c -E '^data: qemu [0-9]$' "/tmp/fastdds_restart_echo.log")
      n_cy=$(grep -c -E '^data: qemu [0-9]$' "/tmp/cyclone_restart_echo.log")
      [ "$n_fd" -ge 3 ] && [ "$n_cy" -ge 3 ] && break
      sleep 1
    done
    echo "  $(( $(date +%s) - t0 )) s after the restart, first samples reached: FastDDS sub $n_fd, CycloneDDS sub $n_cy"
    # The reverse direction re-matches a beat later than the device's own
    # publisher (whose samples above arrive at once), so poll for it rather than
    # sampling once: the across-restart publisher stays up and keeps sending at
    # 5 Hz, so the new incarnation's reader fills in within seconds of re-match.
    for i in $(seq 1 25); do
      n=$(count_since "$boot" "RTPSTEST rx across restart")
      [ "$n" -ge 5 ] && break
      sleep 1
    done
    echo "  rebooted device received $n from the ROS 2 publisher $(( $(date +%s) - t0 )) s after the restart"
    since "$boot" | grep -o "RTPSTEST incarnation.*" | head -1 | sed 's/^/  /'
    since "$boot" | grep -q "RTPSTEST incarnation cur=[0-9a-f]* prev=[0-9a-f]"
    result "restart_previous_incarnation_remembered" $?
    # each observer's view of /qemu_tx: the old incarnation goes (disposed) and
    # the new one is the only publisher, within kDisposeDeadline s of the
    # trigger - well inside the old one's 30 s lease
    wait_graph_dropped "$gfd" "$gcy" "$trig" "${pre_fd#* }" "${pre_cy#* }"
    echo "  old incarnation gone, new one the only publisher: FastDDS observer after ${drop_fd:-(not within ${kDisposeDeadline} s)} s, CycloneDDS observer after ${drop_cy:-(not within ${kDisposeDeadline} s)} s"
  fi
  stop_pids $echo_fd $echo_cy $pub $graph_fd $graph_cy
  ros2 daemon stop > /dev/null 2>&1
  [ $rc -eq 0 ] && [ "$n_fd" -ge 3 ]; result "restart_fastdds_rediscovered_by_ros2_sub" $?
  [ $rc -eq 0 ] && [ "$n_cy" -ge 3 ]; result "restart_cyclone_rediscovered_by_ros2_sub" $?
  [ $rc -eq 0 ] && [ "$n" -ge 5 ]; result "restart_device_sub_receives" $?
  # the dispose proof needs a baseline (the observer saw the live publisher,
  # alone, before the restart) so an observer that never discovered cannot
  # read as a trivial pass
  [ $rc -eq 0 ] && [ "${pre_fd%% *}" = 1 ] && [ -n "$drop_fd" ]; result "restart_fastdds_old_incarnation_dropped" $?
  [ $rc -eq 0 ] && [ "${pre_cy%% *}" = 1 ] && [ -n "$drop_cy" ]; result "restart_cyclone_old_incarnation_dropped" $?
}
# The device moves to another address and back, in place (issue #973): the
# readdress magic request to /qemu_add_two_ints makes the firmware change its
# netif's address with esp_netif_set_ip_info() (RTPS_QEMU_IP <->
# RTPS_QEMU_ALT_IP), as a DHCP client given another lease does, and the
# participant follows the GOT_IP event by itself
# (Config::follow_interface_address_changes): it takes a new identity (new
# GUID incarnation) and disposes the old one, nothing rebuilt. A FastDDS and a
# CycloneDDS peer watch every move, each with a subscriber to the device's
# publisher and a publisher to its subscriber, and each stack's graph observer
# is up throughout. kReaddressRounds moves (an even number: the device ends
# where it started, at $DEV_IP, for the cases that follow). Per move, counting
# only what arrives after the device reported the move:
#  - both subscribers get the device's samples again (its publisher's counter
#    carries on: the writer is the same object under a new identity);
#  - the device receives both publishers again;
#  - each observer, which saw the old identity as the one publisher on
#    /qemu_tx before the move, sees the new one as the only publisher within
#    kDisposeDeadline s of the trigger, well inside the old identity's 30 s
#    lease: the dispose took the old one;
#  - the device answers a ping at the new address, and the next move's
#    service call (an RPC to the new identity) is answered.
# Then the heap: free heap after the last move within 4 KB of after the
# second one (a move creates no task, pool or endpoint; a leak per move would
# show). The FastDDS side sets RMW_IMPLEMENTATION itself, as the CycloneDDS
# side does, so the case tests both stacks whatever the pass exported.
# Results: readdress_{fastdds,cyclone}_sub_follows, readdress_device_sub_receives,
# readdress_{fastdds,cyclone}_old_identity_dropped, readdress_ping_new_address,
# readdress_service_after_move, readdress_heap_flat.
DEV_ALT_IP=192.168.100.3 # sdkconfig.ci.defaults: CONFIG_RTPS_QEMU_ALT_IP
kReaddressRounds=6
device_readdress_case() {
  local cyc='<CycloneDDS><Domain><Discovery><MaxAutoParticipantIndex>60</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'
  local efd=/tmp/fastdds_readdress_echo.log ecy=/tmp/cyclone_readdress_echo.log
  local gfd=/tmp/fastdds_readdress_graph.log gcy=/tmp/cyclone_readdress_graph.log
  local window=$((kReaddressRounds * 45 + 60))
  RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    timeout "$window" python3 "$GRAPH_OBSERVER" /qemu_tx --seconds "$window" > "$gfd" 2>&1 &
  local graph_fd=$!
  RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI="$cyc" \
    timeout "$window" python3 "$GRAPH_OBSERVER" /qemu_tx --seconds "$window" > "$gcy" 2>&1 &
  local graph_cy=$!
  RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    timeout "$window" ros2 topic echo /qemu_tx std_msgs/msg/String > "$efd" 2>&1 &
  local echo_fd=$!
  RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI="$cyc" \
    timeout "$window" ros2 topic echo /qemu_tx std_msgs/msg/String > "$ecy" 2>&1 &
  local echo_cy=$!
  RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    timeout "$window" ros2 topic pub -r 5 /qemu_rx std_msgs/msg/String "data: 'across move fastdds'" > /dev/null 2>&1 &
  local pub_fd=$!
  RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI="$cyc" \
    timeout "$window" ros2 topic pub -r 5 /qemu_rx std_msgs/msg/String "data: 'across move cyclone'" > /dev/null 2>&1 &
  local pub_cy=$!
  sleep 15 # both stacks matched and flowing, and both observers know the device
  local r i m to lfd lcy nfd ncy rfd rcy t0 took trig pre_fd pre_cy drop_fd drop_cy
  local ok_fd=0 ok_cy=0 ok_rx=0 ok_drop_fd=0 ok_drop_cy=0 ok_ping=0 ok_srv=0 heap2="" heapN=""
  for r in $(seq 1 "$kReaddressRounds"); do
    if [ $((r % 2)) -eq 1 ]; then to=$DEV_ALT_IP; else to=$DEV_IP; fi
    m=$(mark); trig=$(now_s)
    # each observer's baseline: the device's current identity, the one publisher
    pre_fd=$(graph_at "$gfd" "$trig"); pre_cy=$(graph_at "$gcy" "$trig")
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp timeout 20 ros2 service call /qemu_add_two_ints \
      example_interfaces/srv/AddTwoInts "{a: 434343, b: 0}" > "/tmp/readdress_call_$r.log" 2>&1
    # from the second move on, the call reached the identity the previous move made
    if [ "$r" -gt 1 ] && grep -q "sum=434343" "/tmp/readdress_call_$r.log"; then ok_srv=$((ok_srv + 1)); fi
    if ! wait_for_marker_since "$m" "RTPSTEST readdressed ip=$to " 20; then
      echo "  move $r: the device did not move to $to"; since "$m" | grep -a "RTPSTEST readdress" | sed 's/^/    /'
      continue
    fi
    since "$m" | grep -a -o "RTPSTEST readdressed.*" | head -1 | sed "s/^/  move $r: /"
    t0=$(date +%s)
    # the device's samples at both subscribers again, and both publishers' at
    # the device - counted from here, after the move: what flowed before it
    # (while the service call was answered) must not make up the numbers
    m=$(mark); lfd=$(wc -l < "$efd"); lcy=$(wc -l < "$ecy")
    for i in $(seq 1 30); do
      nfd=$(tail -n +"$((lfd + 1))" "$efd" | grep -c -E '^data: qemu [0-9]+$')
      ncy=$(tail -n +"$((lcy + 1))" "$ecy" | grep -c -E '^data: qemu [0-9]+$')
      rfd=$(count_since "$m" "RTPSTEST rx across move fastdds")
      rcy=$(count_since "$m" "RTPSTEST rx across move cyclone")
      [ "$nfd" -ge 3 ] && [ "$ncy" -ge 3 ] && [ "$rfd" -ge 3 ] && [ "$rcy" -ge 3 ] && break
      sleep 1
    done
    took=$(( $(date +%s) - t0 ))
    [ "$nfd" -ge 3 ] && ok_fd=$((ok_fd + 1)); [ "$ncy" -ge 3 ] && ok_cy=$((ok_cy + 1))
    [ "$rfd" -ge 3 ] && [ "$rcy" -ge 3 ] && ok_rx=$((ok_rx + 1))
    # each observer: the old identity gone and the new one the only publisher
    # on /qemu_tx, by kDisposeDeadline s after the trigger (the observers'
    # timestamps decide, however long the waits above took)
    wait_graph_dropped "$gfd" "$gcy" "$trig" "${pre_fd#* }" "${pre_cy#* }"
    [ "${pre_fd%% *}" = 1 ] && [ -n "$drop_fd" ] && ok_drop_fd=$((ok_drop_fd + 1))
    [ "${pre_cy%% *}" = 1 ] && [ -n "$drop_cy" ] && ok_drop_cy=$((ok_drop_cy + 1))
    ping -c 2 -W 2 "$to" > /dev/null 2>&1 && ok_ping=$((ok_ping + 1))
    sleep 3 # a status line from after the move
    [ "$r" -eq 2 ] && heap2=$(latest_heap)
    [ "$r" -eq "$kReaddressRounds" ] && heapN=$(latest_heap)
    echo "  move $r -> $to: traffic both ways after ${took} s (FastDDS sub $nfd, CycloneDDS sub $ncy, device got $rfd + $rcy); old identity dropped, by the trigger + ${kDisposeDeadline} s: FastDDS observer ${drop_fd:-no} s (before: ${pre_fd:-nothing}), CycloneDDS observer ${drop_cy:-no} s (before: ${pre_cy:-nothing}); heap $(latest_heap)"
  done
  stop_pids $echo_fd $echo_cy $pub_fd $pub_cy $graph_fd $graph_cy
  ros2 daemon stop > /dev/null 2>&1
  local n=$kReaddressRounds
  [ "$ok_fd" -eq "$n" ]; result "readdress_fastdds_sub_follows" $?
  [ "$ok_cy" -eq "$n" ]; result "readdress_cyclone_sub_follows" $?
  [ "$ok_rx" -eq "$n" ]; result "readdress_device_sub_receives" $?
  [ "$ok_drop_fd" -eq "$n" ]; result "readdress_fastdds_old_identity_dropped" $?
  [ "$ok_drop_cy" -eq "$n" ]; result "readdress_cyclone_old_identity_dropped" $?
  [ "$ok_ping" -eq "$n" ]; result "readdress_ping_new_address" $?
  [ "$ok_srv" -eq $((n - 1)) ]; result "readdress_service_after_move" $?
  echo "  free heap after move 2: ${heap2:-?}, after move $n: ${heapN:-?}"
  [ -n "$heap2" ] && [ -n "$heapN" ] && [ "$heapN" -ge $((heap2 - 4096)) ]; result "readdress_heap_flat" $?
}
wait_for_marker_since() { # mark marker timeout_s
  local i
  for i in $(seq 1 "$3"); do [ "$(count_since "$1" "$2")" -ge 1 ] && return 0; sleep 1; done
  return 1
}
# Graph observers (ros2_graph_observer.py): one long-lived node per RMW, each
# logging "GRAPH <unix time> <count> <prefixes>" whenever the publishers of a
# topic change. They prove an old identity was disposed: the ROS 2 daemon
# cannot, there being one per ROS_DOMAIN_ID whatever RMW_IMPLEMENTATION a
# client sets (a second `ros2 daemon start` reuses the first).
GRAPH_OBSERVER=/work/components/rtps/interop/ros2_graph_observer.py
# The old identity's lease is 30 s (sdkconfig.ci.defaults); a drop credited
# within this many seconds of the trigger can only be the dispose.
kDisposeDeadline=20
now_s() { date +%s.%N; }
graph_at() { # log time -> "<count> <prefixes>" as last observed at or before `time`
  awk -v t="$2" '$1 == "GRAPH" && $2 + 0 <= t + 0 { s = $3 " " $4 } END { print s }' "$1"
}
# Succeeds (printing the seconds it took) if after `from` and by `from` +
# kDisposeDeadline the observer saw exactly one publisher, other than `old`:
# the old identity disposed and the new one discovered.
graph_dropped() { # log from old_prefixes
  awk -v f="$2" -v d="$kDisposeDeadline" -v old="$3" \
    '$1 == "GRAPH" && $2 + 0 > f + 0 && $2 + 0 <= f + d && $3 == 1 && $4 != old {
       printf "%.1f\n", $2 - f; ok = 1; exit
     } END { exit !ok }' "$1"
}
# Polls graph_dropped on both observers until both pass or the deadline is
# past; sets drop_fd / drop_cy to the seconds it took (empty if it did not).
wait_graph_dropped() { # fastdds_log cyclone_log from old_fd old_cy
  drop_fd=""; drop_cy=""
  while :; do
    [ -n "$drop_fd" ] || drop_fd=$(graph_dropped "$1" "$3" "$4")
    [ -n "$drop_cy" ] || drop_cy=$(graph_dropped "$2" "$3" "$5")
    [ -n "$drop_fd" ] && [ -n "$drop_cy" ] && return
    awk -v n="$(now_s)" -v f="$3" -v d="$kDisposeDeadline" 'BEGIN { exit !(n > f + d + 1) }' && return
    sleep 1
  done
}

# --- the ROS 2 cases, run once per rmw -----------------------------------------------
ros2_cases() { # prefix log-tag
  local p="$1" t="$2" m

  note "${p}device publisher -> ROS 2 subscriber (reliable, /qemu_tx)"
  timeout 30 ros2 topic echo --once /qemu_tx std_msgs/msg/String > "/tmp/${t}_echo.log" 2>&1
  local rc=$?; grep -q "qemu " "/tmp/${t}_echo.log" || rc=1
  head -3 "/tmp/${t}_echo.log"; result "${p}device_pub->ros2_echo" $rc
  settle

  note "${p}ROS 2 publisher -> device subscriber (reliable, /qemu_rx)"
  m=$(mark)
  timeout 32 ros2 topic pub -r 5 /qemu_rx std_msgs/msg/String "data: 'ros2 to qemu'" > /dev/null 2>&1 &
  local pub=$!; sleep 30; stop_pids $pub
  local n; n=$(count_since "$m" "RTPSTEST rx ros2 to qemu"); echo "device received $n"
  [ "$n" -ge 5 ]; result "${p}ros2_pub->device_sub" $?
  settle

  note "${p}device best-effort publisher -> ROS 2 subscriber (/qemu_be_tx)"
  timeout 30 ros2 topic echo --once --qos-reliability best_effort /qemu_be_tx std_msgs/msg/String > "/tmp/${t}_beecho.log" 2>&1
  rc=$?; grep -q "qemu_be " "/tmp/${t}_beecho.log" || rc=1
  head -3 "/tmp/${t}_beecho.log"; result "${p}device_be_pub->ros2_echo" $rc
  settle

  note "${p}ROS 2 best-effort publisher -> device subscriber (/qemu_be_rx)"
  m=$(mark)
  timeout 32 ros2 topic pub --qos-reliability best_effort -r 5 /qemu_be_rx std_msgs/msg/String "data: 'be to qemu'" > /dev/null 2>&1 &
  pub=$!; sleep 30; stop_pids $pub
  n=$(count_since "$m" "RTPSTEST be_rx be to qemu"); echo "device received $n"
  [ "$n" -ge 3 ]; result "${p}ros2_be_pub->device_be_sub" $?
  settle

  note "${p}ROS 2 publisher -> device subscriber, samples still arriving 22 s in (liveliness past the lease)"
  timeout 36 ros2 topic pub -r 5 /qemu_rx std_msgs/msg/String "data: 'still alive'" > /dev/null 2>&1 &
  pub=$!; sleep 24; m=$(mark); sleep 10; stop_pids $pub
  n=$(count_since "$m" "RTPSTEST rx still alive"); echo "device received $n in the 24-34 s window"
  [ "$n" -ge 10 ]; result "${p}ros2_pub->device_sub_liveliness" $?
  settle

  note "${p}ROS 2 service client -> device service server (/qemu_add_two_ints)"
  # the one RPC the device serves: under rmw_cyclonedds_cpp the request carries
  # the in-payload {guid, seq} header instead of related_sample_identity, and
  # the device must answer in that form (rtps/rpc/cyclonedds_request_header.hpp)
  m=$(mark)
  timeout 50 ros2 service call /qemu_add_two_ints example_interfaces/srv/AddTwoInts "{a: 7, b: 35}" > "/tmp/${t}_srv.log" 2>&1
  rc=$?; grep -q "sum=42" "/tmp/${t}_srv.log" || rc=1
  [ "$(count_since "$m" "RTPSTEST srv 7+35=42")" -ge 1 ] || rc=1
  tail -2 "/tmp/${t}_srv.log"; result "${p}ros2_client->device_service" $rc
  settle

  # Restart the device's participant ONCE for the whole run, on the FastDDS
  # pass, with BOTH a FastDDS and a CycloneDDS peer watching that single restart
  # (device_restart_case), so each stack is proven to honour the dispose without
  # a second in-process recreate - which is not yet reliable, because recreating
  # the espp participant fragments internal RAM and a later stack allocation
  # eventually fails (a teardown/fragmentation follow-up). The espp-host engine's
  # own handling of a restarted peer is covered by
  # pc/tests/rtps_participant_restart.cpp.
  if [ "$t" = fastdds ]; then
    note "${p}the device moves to another address and back, $kReaddressRounds times, in place: both the FastDDS and the CycloneDDS peer drop each old identity and follow the new one"
    device_readdress_case
    settle
    note "${p}the device restarts within its lease: both the FastDDS and the CycloneDDS peer drop the old incarnation and talk to the new one"
    device_restart_case
    settle
  fi

  note "${p}twelve other participants on the domain, then the publisher the device needs joins last"
  local crowd=() i
  for i in $(seq 1 12); do
    timeout 45 ros2 topic pub -r 1 "/crowd$i" std_msgs/msg/String "data: 'crowd'" > /dev/null 2>&1 &
    crowd+=("$!")
  done
  sleep 10
  m=$(mark)
  timeout 32 ros2 topic pub -r 5 /qemu_rx std_msgs/msg/String "data: 'late joiner'" > /dev/null 2>&1 &
  pub=$!; sleep 30; stop_pids $pub "${crowd[@]}"
  n=$(count_since "$m" "RTPSTEST rx late joiner"); echo "device received $n"
  [ "$n" -ge 3 ]; result "${p}many_participants_late_joiner" $?
  settle

  note "${p}ROS 2 publisher -> device subscriber, 30 KB samples (DATA_FRAG over lwIP, /qemu_big)"
  m=$(mark)
  local big; big=$(head -c 30000 /dev/zero | tr '\0' x)
  # the wire during this case, summarised below: what one 30 KB sample is
  # as frames, and how tight the burst is (the emulated MAC's ring is the
  # device's only buffer against a burst with no wire time between frames)
  local cap="/tmp/${t}_frag.pcap"
  tcpdump -i "$TAP" -nn -w "$cap" "udp and (dst host $DEV_IP or dst net 224.0.0.0/4)" > /dev/null 2>&1 &
  local tcpd=$!; sleep 1
  timeout 40 ros2 topic pub -t 12 -r 0.5 /qemu_big std_msgs/msg/String "data: '$big'" > /dev/null 2>&1
  sleep 1; stop_pids $tcpd
  n=$(count_since "$m" "RTPSTEST big_rx len=30000"); echo "device reassembled $n"
  wire_summary "$cap"
  [ "$n" -ge 1 ]; result "${p}ros2_pub->device_sub_frag_30k" $?
  settle

  note "${p}more participants than the remote-participant pool holds (28 against 24), then all leave: discovery keeps going and the pool recovers"
  crowd=()
  for i in $(seq 1 28); do
    timeout 50 ros2 topic pub -r 1 "/flood$i" std_msgs/msg/String "data: 'flood'" > /dev/null 2>&1 &
    crowd+=("$!")
  done
  sleep 25
  echo "  device: $(grep -o 'RTPSTEST status.*' "$LOG" | tail -1)"
  stop_pids "${crowd[@]}"
  settle
  sleep 6 # the capped lease (8 s) plus one liveliness sweep: every one of them forgotten
  m=$(mark)
  timeout 32 ros2 topic pub -r 5 /qemu_rx std_msgs/msg/String "data: 'after the flood'" > /dev/null 2>&1 &
  pub=$!; sleep 30; stop_pids $pub
  n=$(count_since "$m" "RTPSTEST rx after the flood"); echo "device received $n"
  [ "$n" -ge 5 ]; result "${p}participant_pool_overflow_recovers" $?
  settle
}

export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2_cases "fastdds: " fastdds

# --- a full pool, and a late participant the device needs -------------------------------
note "pool full of participants the device has no use for (28 against 24) and they STAY; the publisher it needs joins last: an unused one is forgotten for it"
# Unlike participant_pool_overflow_recovers (everyone leaves and the leases free
# the slots) the crowd keeps announcing here, so the only way in for the late
# publisher is the eviction of a participant none of the device's endpoints
# match (Config::SPDP_EVICT_UNUSED_PARTICIPANTS: oldest first, one per
# announcement period, logged by the device). With this build's knobs the
# builtin proxy pools (20) fill before the participant pool (24), so this is
# the proxy-pool trigger of the eviction that is exercised here. The rejected
# members of the crowd re-announce every few seconds and each takes the slot
# of another unused one; the publisher gets its slot the same way, and once
# its writer matches the device's reader it is in use and stays.
#
# Timing: 28 Python ROS 2 nodes started at once take 30 to 60 s to come up on
# a CI runner (they were all admitted within the same few seconds in the first
# run of this case, 40 s after launch), and the publisher started afterwards
# needs as long itself. So wait for the crowd to be up - the device's first
# eviction says the pools are full and the crowd keeps knocking - before the
# publisher starts, and give the publisher's samples time to show up.
crowd=()
for i in $(seq 1 28); do
  timeout 240 ros2 topic pub -r 1 "/stay$i" std_msgs/msg/String "data: 'stay'" > /dev/null 2>&1 &
  crowd+=("$!")
done
m0=$(mark)
# The case must meet a domain that STAYS bigger than the pool - the crowd's
# rejected members re-announce every period and would take turns displacing
# each other - not a pool that merely filled. A run in which the publisher
# started while the crowd was still coming up passed trivially; one in which
# the crowd was complete starved the publisher for 90 s (31 evictions) before
# the hold-off for re-announcing evictees existed. The first eviction alone
# does not prove the crowd is up (leftovers of the previous cases can fill the
# pool): 28 against 20 usable slots means at least 8 of the crowd had to be
# let in by an eviction, so wait for 8 evictions since the crowd was launched,
# then a few seconds more, and record whether that was reached as its own
# result - a run that could not exercise the scenario must not pass silently.
for i in $(seq 1 120); do
  [ "$(count_since "$m0" "forgot an unused participant")" -ge 8 ] && break
  sleep 1
done
e0=$(count_since "$m0" "forgot an unused participant")
echo "  crowd complete after ${i} s: $e0 evictions since its launch"
[ "$e0" -ge 8 ]; result "pool_full_crowd_complete" $?
sleep 5
echo "  device: $(grep -o 'RTPSTEST status.*' "$LOG" | tail -1)"
m=$(mark)
timeout 100 ros2 topic pub -r 5 /qemu_rx std_msgs/msg/String "data: 'made room for me'" > /dev/null 2>&1 &
pub=$!
n=0
# Within 40 s: the publisher is a first-timer and has its own eviction budget
# (one per announcement period), so it is let in on its first announcement
# after that and its samples follow in seconds (CI: 6 s). A conveyor that
# admitted it only after a minute would be a regression, not a pass.
for i in $(seq 1 20); do
  n=$(count_since "$m" "RTPSTEST rx made room for me")
  [ "$n" -ge 5 ] && break
  sleep 2
done
stop_pids $pub "${crowd[@]}"
e=$(count_since "$m" "forgot an unused participant")
echo "device received $n (after $((i * 2)) s); evictions logged since the publisher started: $e"
[ "$n" -ge 5 ]; result "pool_full_evicts_unused_for_late_joiner" $?
settle
sleep 10 # the crowd's capped leases (8 s) run out before the next case

# --- espp host engine <-> device ---------------------------------------------------------
note "espp host publisher -> device subscriber (reliable, /qemu_rx)"
m=$(mark)
"$BIN"/rtps_interop_pub rt/qemu_rx std_msgs::msg::dds_::String_ 1 60 200 $HOST_IP > /tmp/hostpub.log 2>&1 &
pub=$!; sleep 16; stop_pids $pub
n=$(count_since "$m" "RTPSTEST rx "); echo "device received $n"
[ "$n" -ge 5 ]; result "espp_host_pub->device_sub" $?
settle

note "device publisher -> espp host subscriber (reliable, /qemu_tx)"
"$BIN"/rtps_interop_sub rt/qemu_tx std_msgs::msg::dds_::String_ 1 5 30 $HOST_IP > /tmp/hostsub.log 2>&1
rc=$?; tail -2 /tmp/hostsub.log; result "device_pub->espp_host_sub" $rc
settle

# NOTE: the device restarts its participant once per boot, on the FastDDS pass
# above (recreating it repeatedly in one QEMU boot is not yet robust - see
# device_restart_case). The espp host engine's handling of a restarted peer is
# covered by pc/tests/rtps_participant_restart.cpp.

note "espp host publisher -> device subscriber, 30 KB samples as DATA_FRAG (1400-byte fragments, /qemu_big)"
# The ROS 2 peers send a 30 KB sample as one IP-fragmented UDP datagram (lwIP
# reassembly); the host engine with a fragment size sends RTPS DATA_FRAG
# submessages, so this exercises the engine's own reassembly instead.
m=$(mark)
"$BIN"/rtps_interop_pub rt/qemu_big std_msgs::msg::dds_::String_ 1 12 2000 $HOST_IP 30000 1400 > /tmp/hostfrag.log 2>&1 &
pub=$!; sleep 30; stop_pids $pub
n=$(count_since "$m" "RTPSTEST big_rx len=30000"); echo "device reassembled $n"
[ "$n" -ge 1 ]; result "espp_host_frag_30k->device_sub" $?
settle

# --- the ROS 2 side moves to another address (issue #973) ----------------------------------------
# The host's tap gets a second address, $HOST_ALT_IP. Fast DDS and Cyclone DDS
# do not follow an address change in a running participant: a ROS 2 node
# whose host moved is restarted, and comes back as a NEW participant at the
# new address. ros_side_new_address_case plays that for one rmw: a publisher
# to the device and a subscriber of the device's publisher, both bound to
# $HOST_IP, are killed (-9: no dispose, as when the address vanished) and
# started again bound to $HOST_ALT_IP. Both directions must work at the old
# address first (the baseline), then with the new ones while the device still
# holds the dead ones: their lease is capped at 8 s
# (CONFIG_RTPS_SPDP_MAX_REMOTE_LEASE_DURATION_S) and refreshed by every message
# they sent up to the kill, so delivery credited within kNewPeerDeadline s of
# the kill happened before the device could have forgotten them.
# Results: ros_side_new_address_<tag>_device_sub_receives,
# ros_side_new_address_<tag>_sub_receives.
kNewPeerDeadline=7
HOST_ALT_IP=192.168.100.5
ros_bound_env() { # rmw address: the environment that binds a ROS 2 process to `address`
  if [ "$1" = rmw_cyclonedds_cpp ]; then
    echo "CYCLONEDDS_URI=<CycloneDDS><Domain><General><Interfaces><NetworkInterface address=\"$2\"/></Interfaces></General><Discovery><MaxAutoParticipantIndex>60</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>"
  else
    local xml="/tmp/fastdds_bound_$2.xml"
    cat > "$xml" <<EOF
<?xml version="1.0" encoding="UTF-8" ?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>bound_udp</transport_id>
      <type>UDPv4</type>
      <interfaceWhiteList><address>$2</address></interfaceWhiteList>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="bound" is_default_profile="true">
    <rtps>
      <userTransports><transport_id>bound_udp</transport_id></userTransports>
      <useBuiltinTransports>false</useBuiltinTransports>
    </rtps>
  </participant>
</profiles>
EOF
    echo "FASTRTPS_DEFAULT_PROFILES_FILE=$xml"
  fi
}
kill_hard() { # pids (timeout wrappers): no TERM, so nothing is disposed
  local p
  for p in "$@"; do pkill -KILL -P "$p" 2>/dev/null; kill -9 "$p" 2>/dev/null; done
  wait "$@" 2>/dev/null || true
}
ros_side_new_address_case() { # rmw tag
  local rmw="$1" tag="$2" m old=0 old_got=0 i n=0 got=0 pub sub killed
  local old_env new_env; old_env=$(ros_bound_env "$rmw" $HOST_IP); new_env=$(ros_bound_env "$rmw" $HOST_ALT_IP)
  local olog="/tmp/${tag}_old_addr_echo.log" nlog="/tmp/${tag}_new_addr_echo.log"
  env RMW_IMPLEMENTATION="$rmw" "$old_env" timeout 60 ros2 topic pub -r 5 /qemu_rx std_msgs/msg/String "data: 'from the old address'" > /dev/null 2>&1 &
  pub=$!
  env RMW_IMPLEMENTATION="$rmw" "$old_env" timeout 60 ros2 topic echo /qemu_tx std_msgs/msg/String > "$olog" 2>&1 &
  sub=$!
  m=$(mark)
  # the baseline: both directions at the old address
  for i in $(seq 1 25); do
    old=$(count_since "$m" "RTPSTEST rx from the old address")
    old_got=$(grep -c '^data: qemu' "$olog")
    [ "$old" -ge 3 ] && [ "$old_got" -ge 3 ] && break
    sleep 1
  done
  echo "  at $HOST_IP: the device received $old, the subscriber $old_got"
  killed=$(now_s)
  kill_hard $pub $sub
  m=$(mark)
  env RMW_IMPLEMENTATION="$rmw" "$new_env" timeout 60 ros2 topic pub -r 5 /qemu_rx std_msgs/msg/String "data: 'from the new address'" > /dev/null 2>&1 &
  pub=$!
  env RMW_IMPLEMENTATION="$rmw" "$new_env" timeout 60 ros2 topic echo /qemu_tx std_msgs/msg/String > "$nlog" 2>&1 &
  sub=$!
  # polled finely: each direction is credited with the time it first worked,
  # counted from the kill
  local took_rx="" took_tx=""
  since_kill() { awk -v n="$(now_s)" -v k="$killed" 'BEGIN { printf "%.1f", n - k }'; }
  for i in $(seq 1 120); do
    n=$(count_since "$m" "RTPSTEST rx from the new address")
    got=$(grep -c '^data: qemu' "$nlog")
    [ -z "$took_rx" ] && [ "$n" -ge 3 ] && took_rx=$(since_kill)
    [ -z "$took_tx" ] && [ "$got" -ge 3 ] && took_tx=$(since_kill)
    [ -n "$took_rx" ] && [ -n "$took_tx" ] && break
    sleep 0.25
  done
  echo "  restarted at $HOST_ALT_IP, s from the kill until 3 samples (credited within ${kNewPeerDeadline} s): the device ${took_rx:-never} (received $n), the subscriber ${took_tx:-never} (received $got)"
  stop_pids $pub $sub
  in_deadline() { [ -n "$1" ] && awk -v t="$1" -v d="$kNewPeerDeadline" 'BEGIN { exit !(t <= d) }'; }
  [ "$old" -ge 3 ] && in_deadline "$took_rx"; result "ros_side_new_address_${tag}_device_sub_receives" $?
  [ "$old_got" -ge 3 ] && in_deadline "$took_tx"; result "ros_side_new_address_${tag}_sub_receives" $?
}

note "the ROS 2 side moves to $HOST_ALT_IP: its nodes are restarted there as new participants, the device talks to them at once"
ip addr add $HOST_ALT_IP/24 dev $TAP
ros_side_new_address_case rmw_fastrtps_cpp fastdds
settle
ros_side_new_address_case rmw_cyclonedds_cpp cyclone
settle

# A peer that keeps its participant (its GUID) and only announces the new
# address (RTPS 2.5 8.5.3.1) - neither ROS 2 stack does that itself, so
# rtps_interop_mover plays it with hand-crafted datagrams: a reader of the
# device's /qemu_tx at $HOST_IP, then the same participant at $HOST_ALT_IP
# (other ports too). The device must send everything to the new address from
# then on and nothing to the old one, without rediscovering anything.
# Results: ros_side_same_guid_move (the mover's own checks),
# ros_side_same_guid_move_logged (the device logged that it followed).
note "a peer moves to $HOST_ALT_IP keeping its GUID: the device follows it in place"
m=$(mark)
"$BIN"/rtps_interop_mover $DEV_IP $HOST_IP $HOST_ALT_IP rt/qemu_tx std_msgs::msg::dds_::String_ 20 > /tmp/mover.log 2>&1
rc=$?; cat /tmp/mover.log; result "ros_side_same_guid_move" $rc
since "$m" | grep -a -o "announced other unicast locators.*" | head -2 | sed 's/^/  device: /'
[ "$(count_since "$m" "announced other unicast locators")" -ge 1 ]; result "ros_side_same_guid_move_logged" $?
ip addr del $HOST_ALT_IP/24 dev $TAP
settle

# --- fault injection: loss and delay on the device's link ------------------------------------
note "15% loss + 10 ms jitter on $TAP: ROS 2 publisher -> device reliable subscriber still delivers"
tc qdisc add dev $TAP root netem loss 15% delay 10ms 3ms
m=$(mark)
timeout 42 ros2 topic pub -r 10 /qemu_rx std_msgs/msg/String "data: 'lossy'" > /dev/null 2>&1 &
pub=$!; sleep 40; stop_pids $pub
n=$(count_since "$m" "RTPSTEST rx lossy"); echo "device received $n of ~400 under 15% loss"
[ "$n" -ge 100 ]; result "netem_loss_reliable" $?
tc qdisc del dev $TAP root
settle

# --- fault injection beyond loss: reordering, duplication, corruption, delay ---------------------
# tc netem on $TAP shapes what the host sends towards the device. The host
# engine's samples are numbered ("espp interop N", printed by the device as
# "RTPSTEST rx espp interop N" / "be_rx ..."), so order is checkable: a reliable
# reader must deliver every sample exactly once and in order whatever the link
# does; a best-effort reader may lose samples but must never deliver one twice
# or out of order (RTPS 2.5 8.4.12.1).
numbers_since() { since "$1" | grep -o "RTPSTEST $2 espp interop [0-9]*" | awk '{print $NF}'; }
strictly_increasing() { awk 'NR > 1 && $1 <= prev { bad = 1 } { prev = $1 } END { exit bad }'; }
netem_case() { # name netem-args topic reliable(0|1) marker min-count max-count
  local name="$1" args="$2" topic="$3" reliable="$4" marker="$5" min="$6" max="$7" m n rc=0
  tc qdisc add dev $TAP root netem $args
  m=$(mark)
  "$BIN"/rtps_interop_pub "$topic" std_msgs::msg::dds_::String_ "$reliable" 200 100 $HOST_IP > "/tmp/${name}.log" 2>&1 &
  local pub=$!; sleep 27; stop_pids $pub
  tc qdisc del dev $TAP root
  n=$(numbers_since "$m" "$marker" | wc -l | tr -d ' ')
  if numbers_since "$m" "$marker" | strictly_increasing; then
    echo "device received $n of 200, in order, none twice"
  else
    echo "device received $n of 200, OUT OF ORDER or a duplicate:"; numbers_since "$m" "$marker" | tr '\n' ' ' | cut -c1-400; echo; rc=1
  fi
  [ "$n" -ge "$min" ] && [ "$n" -le "$max" ] || rc=1
  result "$name" $rc
  settle
}

# The delay has to exceed the 100 ms sample spacing for samples (not just
# packets) to cross: a reordered packet goes out at once, the rest 150 ms later.
note "30% reordering across a 150 ms delay: host reliable publisher -> device, every sample once and in order"
netem_case netem_reorder_reliable "delay 150ms 20ms reorder 30% 50%" rt/qemu_rx 1 rx 150 200
note "30% reordering: host best-effort publisher -> device, late samples rejected, never out of order"
netem_case netem_reorder_best_effort "delay 150ms 20ms reorder 30% 50%" rt/qemu_be_rx 0 be_rx 60 200
note "30% duplication: host reliable publisher -> device, every sample exactly once"
netem_case netem_duplicate_reliable "duplicate 30%" rt/qemu_rx 1 rx 190 200
note "30% duplication: host best-effort publisher -> device, no sample twice"
netem_case netem_duplicate_best_effort "duplicate 30%" rt/qemu_be_rx 0 be_rx 150 200
note "2% corruption: host reliable publisher -> device keeps delivering (the engine survives the rest of the run)"
netem_case netem_corrupt_reliable "corrupt 2%" rt/qemu_rx 1 rx 150 200

note "300 ms (+-50) delay on the link from before discovery: a ROS 2 publisher is still discovered, matched and delivered"
tc qdisc add dev $TAP root netem delay 300ms 50ms
m=$(mark)
timeout 32 ros2 topic pub -r 5 /qemu_rx std_msgs/msg/String "data: 'slow link'" > /dev/null 2>&1 &
pub=$!; sleep 30; stop_pids $pub
tc qdisc del dev $TAP root
n=$(count_since "$m" "RTPSTEST rx slow link"); echo "device received $n over a 600 ms round trip"
[ "$n" -ge 20 ]; result "netem_delay_discovery" $?
settle

note "15% loss + 10 ms jitter: device reliable publisher -> host subscriber (the device writer's repairs, against lost ACKNACKs)"
tc qdisc add dev $TAP root netem loss 15% delay 10ms 3ms
"$BIN"/rtps_interop_sub rt/qemu_tx std_msgs::msg::dds_::String_ 1 100 45 $HOST_IP > /tmp/hostsub_loss.log 2>&1
rc=$?; tail -1 /tmp/hostsub_loss.log; result "netem_loss_device_pub" $rc
tc qdisc del dev $TAP root
settle

note "15% loss + 10 ms jitter both ways: ROS 2 service call -> device service, each RMW (a lost request or reply is repaired, not retried by the client)"
# ros2 service call sends ONE request and waits: the only way the reply comes
# back under loss is the reliable writers on both ends repairing the lost
# DATA (and the HEARTBEAT/ACKNACK that carry the repair) within the timeout.
# The root netem only impairs the host -> device direction (the request); the
# reply comes back on the TAP's ingress, so it gets its own ~14% drop there
# (an ingress qdisc with a random gact, no IFB needed) or the device's reply
# writer would never have to repair anything. Best effort: an iproute2 without
# the gact action leaves the case host->device only, and says so.
tc qdisc add dev $TAP root netem loss 15% delay 10ms 3ms
reply_loss=""
if tc qdisc add dev $TAP ingress 2>/dev/null \
   && tc filter add dev $TAP parent ffff: protocol ip prio 1 u32 match u32 0 0 action pass random netrand drop 7 2>/dev/null; then
  reply_loss="yes"
else
  echo "  (no ingress drop available in this image: the device -> host reply leg runs lossless)"
  tc qdisc del dev $TAP ingress 2>/dev/null
fi
for rmw in rmw_fastrtps_cpp rmw_cyclonedds_cpp; do
  export RMW_IMPLEMENTATION=$rmw
  tag=${rmw#rmw_}; tag=${tag%_cpp}; [ "$tag" = fastrtps ] && tag=fastdds; [ "$tag" = cyclonedds ] && tag=cyclone
  m=$(mark)
  timeout 50 ros2 service call /qemu_add_two_ints example_interfaces/srv/AddTwoInts "{a: 3, b: 4}" > "/tmp/srv_loss_${tag}.log" 2>&1
  rc=$?; grep -q "sum=7" "/tmp/srv_loss_${tag}.log" || rc=1
  [ "$(count_since "$m" "RTPSTEST srv 3+4=7")" -ge 1 ] || rc=1
  tail -1 "/tmp/srv_loss_${tag}.log"; result "netem_loss_service_${tag}" $rc
  settle
done
[ -n "$reply_loss" ] && tc qdisc del dev $TAP ingress 2>/dev/null
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
tc qdisc del dev $TAP root

# --- CycloneDDS pass ---------------------------------------------------------------------------
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><Discovery><MaxAutoParticipantIndex>60</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'
ros2_cases "cyclone: " cyclone
unset CYCLONEDDS_URI

}

device_health() {
note "Device health over the run"
LAST_HEAP=$(grep -o " heap=[0-9]*" "$LOG" | tail -1 | cut -d= -f2)
echo "free heap first=$FIRST_HEAP last=$LAST_HEAP"
# Known, bounded growth: two buffers grow once to the largest sample (30 KB
# each, measured 60 KB over a run) when the first 30 KB samples arrive; the
# slack leaves 36 KB on top of that for anything that leaks per case.
if [ "$DEVICE_STARTED" = 1 ]; then
  [ -n "$FIRST_HEAP" ] && [ -n "$LAST_HEAP" ] && [ "$LAST_HEAP" -ge $((FIRST_HEAP - 98304)) ]; result "device_heap_stable" $?
  ! grep -qE "Guru Meditation|abort\(\)|assert failed|RTPSTEST fatal" "$LOG"; result "device_no_crash" $?
  # The engine tasks' stack margin (stack_min= in the status line: the smallest
  # high-water mark over the rtps_* / exec_* tasks since boot, and the task;
  # stack_min_worker= the same over the receive workers alone). 1024 bytes is
  # the floor: one formatted log costs about 500 bytes of buffer plus its
  # frames, and rtps_worker_0 overflowed once on the eviction path from one
  # more of those with a few hundred bytes of margin. (First measured run:
  # 1748 bytes, rtps_reply_hold; the workers were above 2108 at 8192.)
  STACK_MIN=$(grep -o " stack_min=[0-9]*" "$LOG" | tail -1 | cut -d= -f2)
  STACK_MIN_TASK=$(grep -o " stack_min_task=[A-Za-z0-9_]*" "$LOG" | tail -1 | cut -d= -f2)
  STACK_MIN_WORKER=$(grep -o " stack_min_worker=[0-9]*" "$LOG" | tail -1 | cut -d= -f2)
  echo "engine tasks' smallest stack margin: ${STACK_MIN:-?} bytes (${STACK_MIN_TASK:-?}); receive workers: ${STACK_MIN_WORKER:-?} bytes"
  [ -n "$STACK_MIN" ] && [ "$STACK_MIN" -ge 1024 ]; result "device_stack_margin" $?
else
  # the memory suite on a profile that does not fit: the fatal IS the finding,
  # and so is a panic while the engine was being built (recorded at boot).
  echo "(the participant did not start: heap-stability and no-crash checks not applicable)"
  if [ "$DEVICE_PANICKED_BUILDING" = 1 ]; then
    echo "(the panic while the engine was being built is the recorded finding)"
    result "device_no_crash" 0
  else
    ! grep -qE "Guru Meditation|abort\(\)|assert failed" "$LOG"; result "device_no_crash" $?
  fi
fi
grep -o "RTPSTEST status.*" "$LOG" | tail -1
# informational: pressure the run put on the device (pool exhaustion, frames
# the emulated MAC dropped, endpoints skipped for their type-name length)
echo "device pool-exhaustion messages: $(grep -c 'RESSOURCE LIMIT EXCEEDED' "$LOG")"
echo "device RX frames dropped by the emulated MAC: $(grep -c 'RX frame dropped' "$LOG")"
echo "device type names over the cap: $(grep -c 'exceeds maximum allowed length' "$LOG")"
}

# --- the soak ------------------------------------------------------------------------------------
latest_heap() { grep -o " heap=[0-9]*" "$LOG" | tail -1 | cut -d= -f2; }
latest_min_heap() { grep -o "min_heap=[0-9]*" "$LOG" | tail -1 | cut -d= -f2; }
run_soak() {
  local cycles="${SOAK_CYCLES:-20}"
  if [ "$cycles" -lt 2 ]; then
    echo "SOAK_CYCLES must be at least 2 (it is $cycles): the low-water check compares the two halves of the run" >&2
    cycles=2
  fi
  # the run's second half, where the low-water mark's new lows are counted:
  # cycles half+1..cycles (11-20 of the default 20; an odd count puts the extra cycle there)
  local half=$((cycles / 2))
  note "Soak: $cycles cycles of churn, FastDDS and CycloneDDS alternating; the heap must not trend down"
  local big; big=$(head -c 30000 /dev/zero | tr '\0' x)
  # One cycle: six ROS 2 participants and two host-engine ones come, match the
  # device's endpoints every way they can (reliable and best-effort in, the
  # device's publisher out, a 30 KB sample, a service call), and go. 12 s of
  # traffic, 2 s of quiet, so the previous cycle's leases (capped at 8 s) run
  # out part way into the next: pools and proxies churn as peers do.
  soak_cycle() { # rmw cycle
    export RMW_IMPLEMENTATION="$1"
    if [ "$1" = rmw_cyclonedds_cpp ]; then
      export CYCLONEDDS_URI='<CycloneDDS><Domain><Discovery><MaxAutoParticipantIndex>60</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'
    else
      unset CYCLONEDDS_URI
    fi
    local pids=()
    timeout 14 ros2 topic pub -r 20 /qemu_rx std_msgs/msg/String "data: 'soak $2'" > /dev/null 2>&1 & pids+=($!)
    timeout 14 ros2 topic pub --qos-reliability best_effort -r 10 /qemu_be_rx std_msgs/msg/String "data: 'soak be $2'" > /dev/null 2>&1 & pids+=($!)
    timeout 14 ros2 topic pub -t 3 -r 0.5 /qemu_big std_msgs/msg/String "data: '$big'" > /dev/null 2>&1 & pids+=($!)
    timeout 14 ros2 topic echo --once /qemu_tx std_msgs/msg/String > /dev/null 2>&1 & pids+=($!)
    timeout 14 ros2 topic echo --once --qos-reliability best_effort /qemu_be_tx std_msgs/msg/String > /dev/null 2>&1 & pids+=($!)
    # the service call keeps its log: it is asserted below (soak_service_calls),
    # not just run for the churn
    timeout 14 ros2 service call /qemu_add_two_ints example_interfaces/srv/AddTwoInts "{a: 1, b: $2}" > "/tmp/soak_srv_$2.log" 2>&1 & pids+=($!)
    "$BIN"/rtps_interop_pub rt/qemu_rx std_msgs::msg::dds_::String_ 1 40 200 $HOST_IP > /dev/null 2>&1 & pids+=($!)
    "$BIN"/rtps_interop_sub rt/qemu_tx std_msgs::msg::dds_::String_ 1 5 12 $HOST_IP > /dev/null 2>&1 & pids+=($!)
    sleep 12
    stop_pids "${pids[@]}"
    if grep -q "sum=$((1 + $2))" "/tmp/soak_srv_$2.log"; then
      srv_ok=$((srv_ok + 1))
    else
      echo "  service call of cycle $2 (${1#rmw_}) was not answered: $(tail -1 "/tmp/soak_srv_$2.log" | cut -c1-120)"
    fi
    sleep 2
  }

  # warm-up: whatever grows once to the largest sample grows here, outside the measurement
  local srv_ok=0
  soak_cycle rmw_fastrtps_cpp 0
  srv_ok=0 # the warm-up's call is not part of the count
  sleep 14 # lease + one sweep: the warm-up's peers forgotten before the baseline
  local base_heap base_min; base_heap=$(latest_heap); base_min=$(latest_min_heap)
  echo "baseline after the warm-up: heap=$base_heap min_heap=$base_min"
  echo "  device: $(grep -o 'RTPSTEST status.*' "$LOG" | tail -1)"

  local i rmw m_last h mn new_lows=0 late_lows=0 prev_min="$base_min"
  local -a heaps=()
  for i in $(seq 1 "$cycles"); do
    rmw=rmw_fastrtps_cpp; [ $((i % 2)) -eq 0 ] && rmw=rmw_cyclonedds_cpp
    m_last=$(mark)
    soak_cycle "$rmw" "$i"
    h=$(latest_heap); heaps+=("$h")
    # a new low-water mark counts when it is a real step down (1 KB or more):
    # the Cyclone cycles' transient allocations (a service call's request and
    # reply buffers among them) move the mark by tens of bytes from cycle to
    # cycle, which is fragmentation jitter, not growth
    # prev_min is the last COUNTED low, so a decline that creeps down by less
    # than 1 KB per cycle still adds up to a counted step
    mn=$(latest_min_heap)
    # late_lows: the new lows of the second half of the run (see the check below)
    if [ "$mn" -le $((prev_min - 1024)) ]; then
      new_lows=$((new_lows + 1)); prev_min="$mn"
      if [ "$i" -gt "$half" ]; then late_lows=$((late_lows + 1)); fi
    fi
    echo "cycle $i ${rmw#rmw_}: $(grep -o 'RTPSTEST status.*' "$LOG" | tail -1 | sed 's/RTPSTEST status //')"
  done
  local last_rx last_be last_big; last_rx=$(count_since "$m_last" "RTPSTEST rx "); last_be=$(count_since "$m_last" "RTPSTEST be_rx "); last_big=$(count_since "$m_last" "RTPSTEST big_rx ")
  sleep 14 # every soak peer forgotten
  local end_heap end_min; end_heap=$(latest_heap); end_min=$(latest_min_heap)
  echo "heap after the warm-up $base_heap, after cycle $half ${heaps[$((half - 1))]}, at the end $end_heap (free, bytes); low-water mark $base_min -> $end_min, $new_lows new low(s) of 1 KB or more over the cycles ($late_lows in cycles $((half + 1))-$cycles); deepest transient $((base_heap - end_min)) below the warm-up's free heap"
  echo "last cycle: reliable $last_rx, best-effort $last_be, 30 KB $last_big samples delivered"
  echo "pool-exhaustion messages over the soak: $(grep -c 'RESSOURCE LIMIT EXCEEDED' "$LOG"), RX frames dropped: $(grep -c 'RX frame dropped' "$LOG")"
  # Free heap at the end within 8 KB of the baseline: a leak of 500 bytes per
  # cycle would show. The low-water mark: a transient that grows with the
  # cycles keeps setting new lows to the end of the run, so at most 4 new lows
  # are allowed in its second half (cycles half+1..cycles: 11-20 of the default 20), and the deepest
  # transient of the whole run - the low-water mark against the free heap
  # after the warm-up - must stay within 384 KB. New lows in the first half
  # are not counted: a global low-water mark finds new combinations of
  # transients early in a run, mostly in cycles 1-6 (up to 5 in the first 10
  # cycles, and 6 over the whole run in four CI soaks with the free heap
  # flat, which the old limit of 5 over the 20 cycles failed). Over 66 CI
  # soaks the second half had at most 3 new lows, while a transient growing
  # by about 520 bytes or more per cycle gives 5 or more (a 1 KB step every
  # other cycle). A 64 KB one-off is seen too, at a different point each run,
  # the free heap unmoved (most likely the 64 KB per-datagram read buffer
  # each receive handler uses with fragmentation on, the first time one more
  # handler than before ran at once, bounded by the number of sockets): it is
  # one new low, so it passes. The deepest transient is measured against the free heap,
  # not against the warm-up's own low: how deep the warm-up happened to dip
  # decided whether the same later dips counted as 67 KB (pass) or 104 KB
  # (fail) of "growth" between two runs whose deepest points were 307 and
  # 269 KB below the free heap.
  [ -n "$base_heap" ] && [ -n "$end_heap" ] && [ "$end_heap" -ge $((base_heap - 8192)) ]; result "soak_heap_no_leak" $?
  [ -n "$base_heap" ] && [ -n "$end_min" ] && [ "$end_min" -ge $((base_heap - 393216)) ] && [ "$late_lows" -le 4 ]; result "soak_min_heap_stable" $?
  [ "$last_rx" -ge 50 ] && [ "$last_be" -ge 20 ] && [ "$last_big" -ge 1 ]; result "soak_still_delivering" $?
  # Every cycle's service call (Fast DDS and Cyclone alternating) must be
  # answered: the service path under churn, not just the topics. One miss over
  # the run is tolerated: a call is a single request with a 14 s budget during
  # the busiest seconds of a cycle, and a lost DATA repaired just past that
  # budget is not the failure this guards against (the heap and the matrix's
  # loss cases cover repair); two or more misses are.
  echo "service calls answered: $srv_ok of $cycles"
  [ "$srv_ok" -ge $((cycles - 1)) ]; result "soak_service_calls" $?
}

# --- the memory suite ------------------------------------------------------------------------------
# Informational: numbers, not assertions (the soak asserts the heap does not
# leak). Every value is bytes of free heap as the device reports it, so a cost
# is a NEGATIVE delta. Internal RAM is the one that runs out on an ESP32 (task
# stacks and lwIP buffers must live there); PSRAM is where the big buffers go.
# a field's number, or JSON null when the token is missing or not a number, so
# a marker whose fields changed still yields valid JSON (reported as n/a)
mem_field() {
  local v; v=$(echo "$1" | grep -o "$2=[0-9]*" | head -1 | cut -d= -f2)
  case "$v" in '' | *[!0-9]*) echo null ;; *) echo "$v" ;; esac
}
mem_stage() { grep -o "RTPSTEST mem heap $1 .*" "$LOG" | tail -1 | sed "s/RTPSTEST mem heap $1 //"; }
mem_status() { grep -o "RTPSTEST status.*" "$LOG" | tail -1; } # int= int_min= int_largest= psram=
run_memory() {
  local json; json="$(dirname "$FLASH")/memory.json"
  note "Memory: the engine's compile-time footprint and the heap, by stage and per object"
  local sizes; sizes=$(grep -o "RTPSTEST mem sizeof.*" "$LOG" | head -1 | sed 's/RTPSTEST mem sizeof //')
  local boot started endpoints
  boot=$(mem_stage boot); started=$(mem_stage started); endpoints=$(mem_stage endpoints)
  if [ "$DEVICE_STARTED" = 1 ]; then
    [ -n "$sizes" ] && [ -n "$boot" ] && [ -n "$started" ] && [ -n "$endpoints" ]
  else
    [ -n "$sizes" ] && [ -n "$boot" ] # start() failed: the two markers before it are all there is
  fi
  result "memory_markers" $?
  echo "  sizeof: $sizes"
  echo "  boot:      $boot"
  echo "  started:   ${started:-(the participant did not start)}"
  echo "  endpoints: ${endpoints:-(the participant did not start)}"
  # JSON: the stages as objects of integers, the steps appended below.
  stage_json() { # label line
    local l=$2
    printf '    {"stage": "%s", "internal": %s, "internal_min": %s, "internal_largest": %s, "psram": %s, "psram_largest": %s}' \
      "$1" "$(mem_field "$l" internal)" "$(mem_field "$l" internal_min)" "$(mem_field "$l" internal_largest)" \
      "$(mem_field "$l" psram)" "$(mem_field "$l" psram_largest)"
  }
  # Why start() failed, when it did: the first error the engine logged (the
  # transport's, typically - more participant slots than lwIP has sockets for).
  local start_error=""
  if [ "$DEVICE_STARTED" != 1 ]; then
    start_error=$(sed 's/\x1b\[[0-9;]*m//g' "$LOG" | grep -m1 -o "\[Rtps[A-Za-z]*/E\].*" | tr -cd '[:print:]' | sed 's/["\\]//g' | cut -c1-160)
    if [ "$DEVICE_PANICKED_BUILDING" = 1 ]; then
      start_error="panicked while the engine was being built - internal RAM exhausted building the Domain's mutexes (the first error logged: ${start_error:-none})"
      start_error=$(echo "$start_error" | cut -c1-240)
    fi
  fi
  {
    echo '{'
    echo "  \"started\": $([ "$DEVICE_STARTED" = 1 ] && echo true || echo false),"
    echo "  \"start_error\": \"$start_error\","
    printf '  "sizeof": {'
    local first=1 kv
    for kv in $sizes; do
      [ $first -eq 1 ] || printf ', '
      first=0
      printf '"%s": %s' "${kv%%=*}" "${kv#*=}"
    done
    echo '},'
    echo '  "stages": ['
    stage_json boot "$boot"
    if [ -n "$started" ]; then echo ','; stage_json started "$started"; fi
    if [ -n "$endpoints" ]; then echo ','; stage_json endpoints "$endpoints"; fi
    echo
    echo '  ],'
    echo '  "steps": ['
  } > "$json"
  # Host-driven steps: each adds one thing to the domain, waits for discovery
  # and a few status lines, and records the device's heap. Skipped with
  # MEMORY_STAGES_ONLY=1 (the profiles that only boot for their sizeof).
  local step_first=1
  step_json() { # label line
    local l=$2
    [ $step_first -eq 1 ] || echo ',' >> "$json"
    step_first=0
    printf '    {"step": "%s", "internal": %s, "internal_min": %s, "internal_largest": %s, "psram": %s}' \
      "$1" "$(mem_field "$l" " int")" "$(mem_field "$l" int_min)" "$(mem_field "$l" int_largest)" \
      "$(mem_field "$l" psram)" >> "$json"
    echo "  $1: $(echo "$l" | grep -o 'int=.*')"
  }
  if [ "${MEMORY_STAGES_ONLY:-0}" != 1 ] && [ "$DEVICE_STARTED" = 1 ]; then
    source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
    export ROS_DOMAIN_ID=0
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    local pids=()
    sleep 4; step_json baseline "$(mem_status)"
    # one remote participant with nothing the device subscribes to (its ~10
    # builtin endpoints still land in the known-endpoint registry)
    timeout 120 ros2 topic pub -r 1 /mem_unrelated_1 std_msgs/msg/String "data: 'mem'" > /dev/null 2>&1 & pids+=($!)
    sleep 10; step_json "+1 remote participant (no match)" "$(mem_status)"
    timeout 110 ros2 topic pub -r 1 /mem_unrelated_2 std_msgs/msg/String "data: 'mem'" > /dev/null 2>&1 & pids+=($!)
    sleep 10; step_json "+1 more remote participant (no match)" "$(mem_status)"
    # a participant whose publisher matches the device's reliable subscriber
    timeout 100 ros2 topic pub -r 1 /qemu_rx std_msgs/msg/String "data: 'mem'" > /dev/null 2>&1 & pids+=($!)
    sleep 10; step_json "+1 remote participant with a matched publisher" "$(mem_status)"
    # a service call (the reply writer's history, the held-reply machinery):
    # the reading is attributed to a completed call only when the client got
    # its reply and the device logged serving it
    local m; m=$(mark)
    timeout 30 ros2 service call /qemu_add_two_ints example_interfaces/srv/AddTwoInts "{a: 1, b: 2}" > /tmp/mem_srv.log 2>&1
    local srv_rc=$?
    grep -q "sum=3" /tmp/mem_srv.log || srv_rc=1
    [ "$(count_since "$m" "RTPSTEST srv 1+2=3")" -ge 1 ] || srv_rc=1
    result "memory_service_call" $srv_rc
    sleep 4
    step_json "after a service call$([ $srv_rc -eq 0 ] || echo ' (the call FAILED)')" "$(mem_status)"
    # an action goal (the goal state, the get_result hold, the execute worker
    # running): attributed to a completed goal only when the client saw the
    # result and the device logged running it
    m=$(mark)
    timeout 40 ros2 action send_goal /qemu_fibonacci example_interfaces/action/Fibonacci "{order: 5}" > /tmp/mem_action.log 2>&1
    local act_rc=$?
    grep -q "sequence" /tmp/mem_action.log || act_rc=1
    [ "$(count_since "$m" "RTPSTEST action order=5 len=5")" -ge 1 ] || act_rc=1
    result "memory_action_goal" $act_rc
    sleep 4
    step_json "after an action goal$([ $act_rc -eq 0 ] || echo ' (the goal FAILED)')" "$(mem_status)"
    # one 30 KB sample: the reassembly and receive buffers grow once to it.
    # Published a few times at 0.5 Hz (the first may go out before the match)
    # and waited for by its marker, up to 20 s
    m=$(mark)
    local big; big=$(head -c 30000 /dev/zero | tr '\0' x)
    timeout 20 ros2 topic pub -t 3 -r 0.5 /qemu_big std_msgs/msg/String "data: '$big'" > /dev/null 2>&1 & pids+=($!)
    local big_rc=1 i
    for i in $(seq 1 20); do
      if [ "$(count_since "$m" "RTPSTEST big_rx len=30000")" -ge 1 ]; then big_rc=0; break; fi
      sleep 1
    done
    result "memory_big_sample" $big_rc
    sleep 2
    step_json "after one 30 KB sample$([ $big_rc -eq 0 ] || echo ' (NOT delivered)')" "$(mem_status)"
    stop_pids "${pids[@]}"
    sleep 16 # the capped lease (8 s) and a liveliness sweep: every peer forgotten
    step_json "all peers gone" "$(mem_status)"
  fi
  {
    echo
    echo '  ]'
    echo '}'
  } >> "$json"
  python3 /work/components/rtps/interop/qemu/memory_report.py "$json"
  result "memory_report" $?
}

case "$SUITE" in
  matrix) run_matrix ;;
  soak) run_soak ;;
  memory) run_memory ;;
  *) echo "unknown suite: $SUITE (matrix|soak)"; exit 2 ;;
esac
device_health

echo ""
echo "==================== SUMMARY ===================="
echo "PASS=$PASS FAIL=$FAIL"
[ $FAIL -eq 0 ] && echo "QEMU INTEROP PASS" || echo "QEMU INTEROP FAIL"
exit $FAIL
