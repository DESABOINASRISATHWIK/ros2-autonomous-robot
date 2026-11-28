"""Execute a PickPlacePlan on the robot (shared by the demo and the mission)."""
from __future__ import annotations

import time
from typing import Callable, Optional, Tuple

from .arm_interface import ArmInterface
from .grasp_planner import PickPlacePlan

Check = Callable[[], Tuple[bool, str]]


def execute_plan(arm: ArmInterface, plan: PickPlacePlan, log,
                 verify: Optional[Check] = None, pre_attach: Optional[Check] = None,
                 should_abort: Optional[Callable[[], bool]] = None,
                 before_close: Optional[Check] = None) -> Tuple[bool, str]:
    """Run the steps in order.

    verify()      called after 'lift' (or 'stow_with_object' if no lift):
                  confirms the object is really in the hand
    pre_attach()  called before a virtual-grasp 'attach': refuse to glue an
                  object that is not actually between the jaws
    should_abort  polled between steps (mission cancel / e-stop)
    """
    verified = verify is None
    for s in plan.steps:
        if should_abort is not None and should_abort():
            return False, f'aborted before {s.label}'
        if s.kind == 'arm':
            ok, msg = arm.move_joints([s.q], speed=s.speed, ignore=('object',))
            if (not ok and 'collision' in msg and arm.planner_home is not None
                    and s.label != 'grasp'):
                log.warning(f'{s.label}: {msg} -> retry via home')
                ok, msg = arm.move_joints([arm.planner_home, s.q], speed=s.speed, ignore=('object',))
        elif s.kind == 'gripper':
            if s.label == 'close' and before_close is not None:
                ok, msg = before_close()
                if msg:
                    log.info(f'  [approach-check  ] {"ok" if ok else "FAILED"} - {msg}')
                if not ok:
                    return False, f'close: {msg}'
            ok, msg = arm.move_gripper(s.gripper)
            time.sleep(0.3)
        elif s.kind == 'attach':
            ok, msg = (True, 'attached')
            if pre_attach is not None:
                ok, msg = pre_attach()
            if ok:
                arm.attach()
                time.sleep(0.2)
        elif s.kind == 'detach':
            arm.detach()
            ok, msg = True, 'detached'
            time.sleep(0.2)
        else:
            ok, msg = False, f'unknown step {s.kind}'
        log.info(f'  [{s.label:16s}] {"ok" if ok else "FAILED: " + msg}')
        if not ok:
            return False, f'{s.label}: {msg}'
        if not verified and s.label in ('lift', 'stow_with_object'):
            ok, msg = verify()
            verified = True
            log.info(f'  [grasp-verify    ] {"ok" if ok else "FAILED"} - {msg}')
            if not ok:
                return False, f'grasp verification: {msg}'
    return True, 'done'
