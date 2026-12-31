#!/usr/bin/env bash
# Phase A1 - diagnose "Switch controller timed out after 5 seconds".
# Run while the simulation is up, in a sourced terminal:
#   ros2 run so101_manipulation diagnose_controllers.sh            (or bash diagnose_controllers.sh)
# Optional: WORLD=<gz world name> to target the pause check (auto-detected otherwise).
set -u
ok()   { printf '  \e[32m[ OK ]\e[0m %s\n' "$*"; }
bad()  { printf '  \e[31m[FAIL]\e[0m %s\n' "$*"; FAILS=$((FAILS+1)); }
info() { printf '  [info] %s\n' "$*"; }
FAILS=0
T=8   # seconds per probe

echo "== 1. Gazebo world running and UNPAUSED"
WORLD=${WORLD:-$(gz service -l 2>/dev/null | sed -n 's#^/world/\([^/]*\)/control$#\1#p' | head -n1)}
if [ -z "$WORLD" ]; then bad "no gz world found (is gz sim running? same GZ_PARTITION?)"; else
  ok "world: $WORLD"
  STATS=$(timeout $T gz topic -e -n 1 -t /world/$WORLD/stats 2>/dev/null)
  if echo "$STATS" | grep -q 'paused: true'; then
    bad "world is PAUSED -> gz_ros2_control never updates -> every switch times out"
    info "fix: press play in the GUI, start with 'gz sim -r', or run:"
    info "  gz service -s /world/$WORLD/control --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean --timeout 3000 --req 'pause: false'"
  else
    ok "not paused"
  fi
  RTF=$(echo "$STATS" | sed -n 's/^real_time_factor: //p')
  [ -n "$RTF" ] && info "real-time factor: $RTF  (<0.2 means very slow physics: check mesh collisions / step size)"
  SIMT1=$(echo "$STATS" | sed -n '/^sim_time/,/}/p' | sed -n 's/.*sec: //p' | head -n1)
  sleep 2
  SIMT2=$(timeout $T gz topic -e -n 1 -t /world/$WORLD/stats 2>/dev/null | sed -n '/^sim_time/,/}/p' | sed -n 's/.*sec: //p' | head -n1)
  if [ -n "$SIMT1" ] && [ -n "$SIMT2" ] && [ "$SIMT2" != "$SIMT1" ]; then ok "gz sim time advances ($SIMT1 -> $SIMT2 s)"; else bad "gz sim time not advancing ($SIMT1 -> $SIMT2)"; fi
  info "physics <max_step_size> (world file) must be <= 1/update_rate (0.01 s for 100 Hz)."
  info 'A gz_ros2_control warning "simulation period (0 s)" most likely means the first update saw dt=0,'
  info "typically because the world was paused - check 1 above; it is not a YAML problem."
fi

echo "== 2. Exactly one robot / one controller manager"
MODELS=$(gz model --list 2>/dev/null)
echo "$MODELS" | sed 's/^/        /'
CMS=$(ros2 node list 2>/dev/null | grep -c 'controller_manager$')
if [ "$CMS" = "1" ]; then ok "one /controller_manager"; else bad "$CMS controller_manager nodes (expected 1): duplicate spawn or second launch running"; fi
ros2 node list 2>/dev/null | grep -E 'controller|gz_ros|robot_state' | sed 's/^/        /'

echo "== 3. /clock bridged and advancing"
if timeout $T ros2 topic echo /clock --once >/dev/null 2>&1; then ok "/clock received"; else bad "/clock not received (bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' missing?)"; fi
timeout $T ros2 topic hz /clock 2>/dev/null | head -n 3 | sed 's/^/        /'
for n in /controller_manager /robot_state_publisher; do
  v=$(timeout $T ros2 param get $n use_sim_time 2>/dev/null)
  info "$n use_sim_time: ${v:-unknown}"
done

echo "== 4. Controllers and interfaces"
timeout $T ros2 control list_controllers 2>&1 | sed 's/^/        /'
timeout $T ros2 control list_hardware_interfaces 2>&1 | sed 's/^/        /'
CLAIMED=$(timeout $T ros2 control list_hardware_interfaces 2>/dev/null | grep -c '/position \[available\] \[claimed\]')
if [ "$CLAIMED" -ge 6 ]; then ok "$CLAIMED position command interfaces claimed"; else bad "$CLAIMED/6 position command interfaces claimed"; fi

echo "== 5. Joint state feedback"
if timeout $T ros2 topic echo /joint_states --once 2>/dev/null | grep -q shoulder_pan; then ok "/joint_states contains arm joints"; else bad "no arm joints on /joint_states (joint_state_broadcaster not active)"; fi
PUBS=$(ros2 topic info /joint_states -v 2>/dev/null | grep -c 'Node name')
info "/joint_states publishers: $PUBS"
ros2 topic info /joint_states -v 2>/dev/null | grep 'Node name' | sed 's/^/        /'
ros2 node list 2>/dev/null | grep -q joint_state_publisher && bad "joint_state_publisher(_gui) is running: it fabricates joint states - stop it"

echo
if [ $FAILS -eq 0 ]; then echo "All checks passed."; else echo "$FAILS check(s) failed - fix the first failure first."; fi
exit $FAILS
