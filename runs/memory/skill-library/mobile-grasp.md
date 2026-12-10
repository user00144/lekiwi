# Mobile Grasping: verified pick / place / arm repairs

Auto-curated by the plan-act loop from episodes verified on this robot (VERIFY turn on a fresh
observation + host measurements). Source of truth: `index.json`; do not edit by hand.

## S002 · pick object_slipped -> gripper>move_to>home>drive>locate>move_to>gripper>move_to>gripper>move_to>home>drive>move_to>gripper>move_to>home>drive>locate>drive>locate>drive>locate>move_to>gripper>move_to

**Trigger:** pick ends with object_slipped during a task like "Inspect Front and Wrist Camera, and Place the cube into the cup"

**Contrast:** pick([0.2626, -0.0457, -0.0901])  # failed: lift: stopped mid-motion by the in-motion monitor at 6% (gripper 26.485% < 27.0%): the object is probably no longer between the jaws failed; the steps below then succeeded in the same verified episode.

**Snippet (executed skill calls, host-recorded):**

```text
observe()
gripper(54.6%)
move_to([0.259, -0.0448, -0.045], approach='grasp')
home()
observe()
drive(x=-0.13 m/s, y=0.0 m/s, theta=0.0 deg/s, 340 ms)
locate('cube') -> xyz [0.2671, -0.0296, -0.0901], reachable=True
move_to([0.2671, -0.0296, -0.0501], approach='grasp')
move_to([0.269, -0.028, -0.08], approach='grasp')
gripper(26.0%)
gripper(54.6%)
move_to([0.289, -0.024, -0.079], approach='grasp')
observe()
move_to([0.3, -0.017, -0.079], approach='grasp')
observe()
gripper(26.0%)
move_to([0.286, -0.017, -0.063], approach='grasp')  # failed: move_to: stopped mid-motion by the in-motion monitor at 6% (gripper 26.485% < 27.0%): the object is probably no longer between the jaws
gripper(54.6%)
move_to([0.282, -0.018, -0.043], approach='grasp')
home()
observe()
drive(x=0.1 m/s, y=0.0 m/s, theta=0.0 deg/s, 350 ms)
move_to([0.255, -0.025, -0.046], approach='grasp')
move_to([0.278, -0.023, -0.068], approach='grasp')
gripper(26.0%)
observe()
move_to([0.275, -0.023, -0.042], approach='grasp')
home()
observe()
drive(x=0.0 m/s, y=0.0 m/s, theta=-65.0 deg/s, 550 ms)
drive(x=0.0 m/s, y=0.0 m/s, theta=-55.0 deg/s, 550 ms)
locate('cup base') -> xyz [0.3746, -0.0104, -0.0901], reachable=False
drive(x=0.17 m/s, y=0.0 m/s, theta=0.0 deg/s, 740 ms)
locate('cup base') -> xyz [0.316, 0.0122, -0.0901], reachable=False
drive(x=0.12 m/s, y=0.0 m/s, theta=0.0 deg/s, 610 ms)
locate('cup base') -> xyz [0.26, 0.0119, -0.0901], reachable=True
move_to([0.17, 0.01, 0.12], approach='free')
move_to([0.257, 0.012, 0.12], approach='free')
move_to([0.28, 0.012, 0.114], approach='free')
observe()
move_to([0.3, 0.012, 0.111], approach='free')
gripper(54.6%)
move_to([0.277, 0.012, 0.136], approach='free')
```

**Strategy (verifier note):** Fix found by testing H1 (grip_lost): The cube was too far forward in the jaws for both pads to seat securely. Tip contact let the cube turn or slip as the jaws settled, leaving too little grip to start the lift. -> Advance the stowed base about 3 cm before the next staged grasp. Check fore-aft overlap at grasp height, wait for the closed grip to settle above 27%, then test with a short monitored lift over the carpet. Use both cameras to confirm pad contact before lifting. At the cup, use the wrist view to center the cube over the opening and the front view to confirm rim clearance before relea

**Provenance:** task="Inspect Front and Wrist Camera, and Place the cube into the cup", run=20261119T074250Z-f07b1095, date=2026-11-19, verification={"verify_confirmed": true, "executed_skills": true, "no_unresolved_motion_failure": true, "expected_gripper_state": null, "gripper_percent": 54.146, "passed": true}; confirmed in 3 later run(s), failed on reuse 4 time(s).

## S003 · move_to object_slipped -> gripper>move_to

**Trigger:** move_to ends with object_slipped during a task like "Inspect Front and Wrist Camera, and Place the cube into the cup"

**Contrast:** move_to([0.286, -0.017, -0.063], approach='grasp')  # failed: move_to: stopped mid-motion by the in-motion monitor at 6% (gripper 26.485% < 27.0%): the object is probably no longer between the jaws failed; the steps below then succeeded in the same verified episode.

**Snippet (executed skill calls, host-recorded):**

```text
gripper(54.6%)
move_to([0.282, -0.018, -0.043], approach='grasp')
```

**Strategy (verifier note):** Fix found by testing H1 (grip_lost): The cube was too far forward in the jaws for both pads to seat securely. Tip contact let the cube turn or slip as the jaws settled, leaving too little grip to start the lift. -> Advance the stowed base about 3 cm before the next staged grasp. Check fore-aft overlap at grasp height, wait for the closed grip to settle above 27%, then test with a short monitored lift over the carpet. Use both cameras to confirm pad contact before lifting. At the cup, use the wrist view to center the cube over the opening and the front view to confirm rim clearance before relea

**Provenance:** task="Inspect Front and Wrist Camera, and Place the cube into the cup", run=20261119T074250Z-f07b1095, date=2026-11-19, verification={"verify_confirmed": true, "executed_skills": true, "no_unresolved_motion_failure": true, "expected_gripper_state": null, "gripper_percent": 54.146, "passed": true}; confirmed in 3 later run(s), failed on reuse 4 time(s).

