"""Phase D - TF health audit (diagnoses TF_OLD_DATA / jumping transforms).

    ros2 run mobile_manipulator_bringup tf_audit --ros-args -p use_sim_time:=true -p duration:=20.0

Listens to /tf and /tf_static for `duration` seconds and reports, per
(parent -> child) dynamic transform:
  * publish rate
  * stamps going BACKWARDS (the direct cause of TF_OLD_DATA warnings)
  * repeated identical stamps (TF_REPEATED_DATA)
  * age relative to /clock (stamps from wall time in a sim-time system
    show up as huge positive/negative offsets)
  * child frames with MORE THAN ONE parent (broken tree)
  * frames published both static and dynamic
Also lists the publishers of /tf and the nodes with use_sim_time=false
cannot be queried cheaply, so check them with `ros2 param get <node> use_sim_time`.
Expected for this robot: odom->base_footprint from odom_tf_broadcaster only,
map->odom from slam_toolbox only, wheels from robot_state_publisher.
"""
import sys
import time
from collections import defaultdict

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage

from so101_manipulation.arm_interface import spin_in_background


class TfAudit(Node):
    def __init__(self):
        super().__init__('tf_audit')
        self.duration = float(self.declare_parameter('duration', 20.0).value)
        self.dyn = defaultdict(lambda: dict(n=0, back=0, rep=0, last=None, first_wall=None,
                                            lag=[], parents=set()))
        self.static = {}
        self.clock = None
        self.create_subscription(TFMessage, '/tf', self.on_tf, 200)
        self.create_subscription(TFMessage, '/tf_static', self.on_static,
                                 QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Clock, '/clock', lambda m: setattr(self, 'clock', m.clock), 10)

    def on_tf(self, msg):
        for t in msg.transforms:
            key = t.child_frame_id
            st = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
            e = self.dyn[key]
            e['parents'].add(t.header.frame_id)
            e['n'] += 1
            e['first_wall'] = e['first_wall'] or time.monotonic()
            if e['last'] is not None:
                if st < e['last']:
                    e['back'] += 1
                elif st == e['last']:
                    e['rep'] += 1
            e['last'] = st
            if self.clock is not None:
                e['lag'].append(self.clock.sec + self.clock.nanosec * 1e-9 - st)

    def on_static(self, msg):
        for t in msg.transforms:
            self.static[t.child_frame_id] = t.header.frame_id

    def run(self):
        log = self.get_logger()
        log.info(f'listening to /tf for {self.duration:.0f} s ...')
        time.sleep(self.duration)
        problems = 0
        pubs = self.get_publishers_info_by_topic('/tf')
        log.info('/tf publishers: ' + ', '.join(sorted(f'{p.node_namespace.rstrip("/")}/{p.node_name}' for p in pubs)))
        log.info(f'{"child":28s} {"parent(s)":22s} {"rate":>7s} {"back":>5s} {"rep":>5s} {"lag ms":>8s}')
        for child, e in sorted(self.dyn.items()):
            dt = max(1e-3, time.monotonic() - e['first_wall'])
            lag = (sum(e['lag']) / len(e['lag']) * 1000) if e['lag'] else float('nan')
            flag = []
            if len(e['parents']) > 1:
                flag.append('MULTIPLE PARENTS')
            if e['back']:
                flag.append('STAMPS GO BACKWARDS (TF_OLD_DATA)')
            if e['rep'] > 0.1 * e['n']:
                flag.append('repeated stamps')
            if child in self.static:
                flag.append('ALSO STATIC')
            if e['lag'] and abs(lag) > 1000:
                flag.append('stamp far from /clock (wall vs sim time?)')
            problems += bool(flag)
            log.info(f'{child:28s} {",".join(sorted(e["parents"])):22s} {e["n"] / dt:7.1f} '
                     f'{e["back"]:5d} {e["rep"]:5d} {lag:8.1f}  {"; ".join(flag)}')
        parents_static = defaultdict(set)
        for c, p in self.static.items():
            parents_static[c].add(p)
        for c, ps in parents_static.items():
            if c in self.dyn and not (ps & self.dyn[c]['parents']):
                log.warning(f'{c}: static parent {ps} differs from dynamic parent {self.dyn[c]["parents"]}')
                problems += 1
        if 'base_footprint' in self.dyn and self.dyn['base_footprint']['parents'] != {'odom'}:
            log.warning(f'base_footprint parents {self.dyn["base_footprint"]["parents"]} (expected only odom)')
            problems += 1
        log.info(f'{len(self.static)} static frames. {"NO PROBLEMS FOUND" if not problems else f"{problems} problem(s)"}')
        return problems == 0


def main(args=None):
    rclpy.init(args=args)
    node = TfAudit()
    ex, _ = spin_in_background(node)
    try:
        ok = node.run()
    finally:
        ex.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
