# Episodic Workflows: verified task sequences

Auto-curated by the plan-act loop from episodes verified on this robot (VERIFY turn on a fresh
observation + host measurements). Source of truth: `index.json`; do not edit by hand.

## S001 · Inspect Front and Wrist Camera, and Place the cube into the cup (gripper>move_to>home>drive>move_to>gripper>move_to>home>drive>locate>drive>locate>drive>locate>move_to>gripper>move_to)

**Trigger:** Task similar to "Inspect Front and Wrist Camera, and Place the cube into the cup" with cube, cup base

**Snippet (executed skill calls, host-recorded):**

```text
gripper(54.6%)
move_to([0.282, -0.018, -0.043], approach='grasp')
home()
drive(x=0.1 m/s, y=0.0 m/s, theta=0.0 deg/s, 350 ms)
move_to([0.255, -0.025, -0.046], approach='grasp')
move_to([0.278, -0.023, -0.068], approach='grasp')
gripper(26.0%)
move_to([0.275, -0.023, -0.042], approach='grasp')
home()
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
move_to([0.3, 0.012, 0.111], approach='free')
gripper(54.6%)
move_to([0.277, 0.012, 0.136], approach='free')
```

**Strategy (verifier note):** Fix found by testing H1 (grip_lost): The cube was too far forward in the jaws for both pads to seat securely. Tip contact let the cube turn or slip as the jaws settled, leaving too little grip to start the lift. -> Advance the stowed base about 3 cm before the next staged grasp. Check fore-aft overlap at grasp height, wait for the closed grip to settle above 27%, then test with a short monitored lift over the carpet. Use both cameras to confirm pad contact before lifting. At the cup, use the wrist view to center the cube over the opening and the front view to confirm rim clearance before relea

**Provenance:** task="Inspect Front and Wrist Camera, and Place the cube into the cup", run=20261119T074250Z-f07b1095, date=2026-11-19, verification={"verify_confirmed": true, "executed_skills": true, "no_unresolved_motion_failure": true, "expected_gripper_state": null, "gripper_percent": 54.146, "passed": true}; confirmed in 1 later run(s), failed on reuse 1 time(s).

## S004 · Inspect Front and Wrist Camera, and Place the cube into the cup (home>locate>drive>locate>drive>locate>drive>locate>drive>locate>drive>locate>gripper>locate>move_to>gripper>move_to>home>drive>locate>drive>locate>move_to>gripper>home>drive>locate>drive>locate>move_to>gripper>move_to>home>drive>move_to>locate>move_to>gripper)

**Trigger:** Task similar to "Inspect Front and Wrist Camera, and Place the cube into the cup" with cube, cup base

**Snippet (executed skill calls, host-recorded):**

```text
home()
locate('cube') -> xyz [0.8896, 0.291, -0.0901], reachable=False
drive(x=0.2 m/s, y=0.065 m/s, theta=0.0 deg/s, 850 ms)
locate('cube') -> xyz [0.708, 0.197, -0.0901], reachable=False
drive(x=0.22 m/s, y=0.1 m/s, theta=0.0 deg/s, 900 ms)
locate('cube') -> xyz [0.6588, 0.0824, -0.0901], reachable=False
drive(x=0.2 m/s, y=0.04 m/s, theta=0.0 deg/s, 800 ms)
locate('cube') -> xyz [0.4985, 0.01, -0.0901], reachable=False
drive(x=0.17 m/s, y=0.0 m/s, theta=0.0 deg/s, 750 ms)
locate('cube') -> xyz [0.343, -0.0015, -0.0901], reachable=False
drive(x=0.12 m/s, y=0.0 m/s, theta=0.0 deg/s, 530 ms)
locate('cube') -> xyz [0.2843, -0.0031, -0.0901], reachable=True
gripper(54.6%)
locate('cube') -> xyz [0.2733, 0.0007, -0.0901], reachable=True
move_to([0.2733, 0.0007, -0.0501], approach='grasp')
move_to([0.282, 0.0007, -0.072], approach='grasp')
gripper(26.0%)
move_to([0.2815, 0.0011, -0.046], approach='grasp')
move_to([0.263, 0.0011, -0.039], approach='grasp')
home()
drive(x=0.0 m/s, y=0.0 m/s, theta=-55.0 deg/s, 520 ms)
drive(x=0.0 m/s, y=0.0 m/s, theta=-55.0 deg/s, 550 ms)
locate('cup base') -> xyz [0.4274, 0.0063, -0.0901], reachable=False
drive(x=0.14 m/s, y=0.0 m/s, theta=0.0 deg/s, 720 ms)
locate('cup base') -> xyz [0.2898, 0.0015, -0.0901], reachable=True
move_to([0.17, 0.0015, 0.13], approach='free')
move_to([0.26, 0.024, 0.132], approach='free')
move_to([0.291, 0.005, 0.132], approach='free')
move_to([0.312, -0.004, 0.13], approach='free')
move_to([0.327, -0.006, 0.13], approach='free')
move_to([0.322, -0.0044, 0.137], approach='free')
gripper(54.6%)
home()
drive(x=0.0 m/s, y=0.0 m/s, theta=38.0 deg/s, 450 ms)
locate('cube') -> xyz [0.327, 0.0148, -0.0901], reachable=False
drive(x=0.115 m/s, y=0.0 m/s, theta=0.0 deg/s, 420 ms)
locate('cube') -> xyz [0.2917, 0.0031, -0.0901], reachable=True
move_to([0.2917, 0.0031, -0.05], approach='grasp')
move_to([0.299, 0.007, -0.066], approach='grasp')
gripper(26.0%)
move_to([0.281, 0.007, -0.033], approach='grasp')
home()
drive(x=0.0 m/s, y=0.0 m/s, theta=-40.0 deg/s, 460 ms)
move_to([0.17, 0.002, 0.13], approach='free')
locate('cup base') -> xyz [0.2591, 0.0006, -0.0901], reachable=True
move_to([0.282, -0.004, 0.117], approach='free')
move_to([0.293, -0.0033, 0.103], approach='free')
move_to([0.301, -0.0033, 0.109], approach='free')
gripper(54.6%)
```

**Strategy (verifier note):** Release close above the rim with the arm stationary, then check the cup bottom through the front camera and through the opening with the wrist camera. Release with the arm stationary and the jaws just clear of the rim. Verify the cube at the bottom through the front camera and through the opening with the wrist camera.

**Provenance:** task="Inspect Front and Wrist Camera, and Place the cube into the cup", run=20261119T082327Z-b7b61849, date=2026-11-19, verification={"verify_confirmed": true, "executed_skills": true, "no_unresolved_motion_failure": true, "expected_gripper_state": null, "gripper_percent": 54.146, "passed": true}; confirmed in 0 later run(s), failed on reuse 0 time(s).

