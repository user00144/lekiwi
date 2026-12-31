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

**Provenance:** task="Inspect Front and Wrist Camera, and Place the cube into the cup", run=20261119T074250Z-f07b1095, date=2026-11-19, verification={"verify_confirmed": true, "executed_skills": true, "no_unresolved_motion_failure": true, "expected_gripper_state": null, "gripper_percent": 54.146, "passed": true}; confirmed in 3 later run(s), failed on reuse 2 time(s).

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

## S005 · Find the cube. It will be area B (scan_place>traverse>drive>scan_place>traverse>scan_place>turn_to>traverse>scan_place>turn_to>traverse>scan_place>turn_to)

**Trigger:** Task similar to "Find the cube. It will be area B"

**Snippet (executed skill calls, host-recorded):**

```text
scan_place()
traverse()
drive(x=0.12 m/s, y=0.0 m/s, theta=0.0 deg/s, 650 ms)
scan_place()
traverse()
scan_place()
turn_to()
traverse()
scan_place()
turn_to()
traverse()
scan_place()
turn_to()
```

**Strategy (verifier note):** At the aisle end, scan diagonally around the partition edges to reveal alcoves hidden from the straight-ahead view. At the aisle end, scan diagonally past both partition edges to inspect alcoves hidden from the straight-ahead view.

**Provenance:** task="Find the cube. It will be area B", run=20261210T110522Z-76ae5192, date=2026-12-10, verification={"verify_confirmed": true, "executed_skills": true, "no_unresolved_motion_failure": true, "expected_gripper_state": null, "gripper_percent": 54.146, "passed": true}; confirmed in 2 later run(s), failed on reuse 3 time(s).

## S006 · Pick up the cube. (scan_place>turn_to>traverse>scan_place>turn_to>drive>home>drive>traverse>move_to>drive>traverse>scan_place>turn_to>traverse>scan_place>turn_to>drive>locate>drive>traverse>locate>drive>locate>drive>locate>drive>locate>move_to>gripper>move_to)

**Trigger:** Task similar to "Pick up the cube." with cube

**Snippet (executed skill calls, host-recorded):**

```text
scan_place()
turn_to()
traverse()
scan_place()
turn_to()
drive(x=0.08 m/s, y=0.0 m/s, theta=0.0 deg/s, 300 ms)
home()
drive(x=0.12 m/s, y=0.0 m/s, theta=0.0 deg/s, 650 ms)
traverse()
move_to([0.16, 0.006, 0.07], approach='free')
drive(x=0.1 m/s, y=0.025 m/s, theta=0.0 deg/s, 600 ms)
traverse()
scan_place()
turn_to()
traverse()
scan_place()
turn_to()
drive(x=0.0 m/s, y=0.1 m/s, theta=0.0 deg/s, 650 ms)
drive(x=0.12 m/s, y=0.0 m/s, theta=0.0 deg/s, 900 ms)
drive(x=0.0 m/s, y=0.0 m/s, theta=-28.0 deg/s, 850 ms)
drive(x=0.0 m/s, y=0.0 m/s, theta=-28.0 deg/s, 850 ms)
locate('cube') -> xyz [1.0593, -0.282, -0.0901], reachable=False
drive(x=0.13 m/s, y=0.0 m/s, theta=0.0 deg/s, 800 ms)
drive(x=0.13 m/s, y=0.0 m/s, theta=0.0 deg/s, 850 ms)
drive(x=0.0 m/s, y=0.0 m/s, theta=-25.0 deg/s, 850 ms)
traverse()
locate('cube') -> xyz [0.4424, 0.0078, -0.0901], reachable=False
drive(x=0.12 m/s, y=0.0 m/s, theta=0.0 deg/s, 950 ms)
locate('cube') -> xyz [0.3579, -0.0015, -0.0901], reachable=False
drive(x=0.1 m/s, y=0.0 m/s, theta=0.0 deg/s, 850 ms)
locate('cube') -> xyz [0.2975, -0.0025, -0.0901], reachable=True
drive(x=0.1 m/s, y=0.0 m/s, theta=0.0 deg/s, 350 ms)
locate('cube') -> xyz [0.2778, -0.0037, -0.0901], reachable=True
move_to([0.2778, -0.0037, -0.044], approach='grasp')
move_to([0.285, -0.0037, -0.069], approach='grasp')
gripper(26.0%)
move_to([0.2824, -0.0033, -0.042], approach='grasp')
```

**Strategy (verifier note):** Use a fresh locate from inside calibrated reach, check pad contact in the wrist view, and verify floor clearance after a short monitored lift. Confirm the actual held pose when the shoulder stops short. Locate the cube within calibrated reach, check both pad contacts in the wrist view, and use a short monitored lift. If the arm stops short, verify floor clearance and grip stability at the measured pose.

**Provenance:** task="Pick up the cube.", run=20261210T111320Z-1a34512b, date=2026-12-10, verification={"verify_confirmed": true, "executed_skills": true, "no_unresolved_motion_failure": true, "expected_gripper_state": null, "gripper_percent": 27.537, "passed": true}; confirmed in 1 later run(s), failed on reuse 2 time(s).

## S007 · Without bumping into any walls, fetch the cube from place A and bring  (traverse>move_to>traverse>scan_place>traverse>drive>traverse>drive>locate>drive>locate>drive>locate>drive>locate>gripper>move_to>gripper>move_to>home>drive)

**Trigger:** Task similar to "Without bumping into any walls, fetch the cube from place A and bring it back to where you started." with cube

**Snippet (executed skill calls, host-recorded):**

```text
traverse()
move_to([0.16, 0.006, 0.11], approach='free')
traverse()
scan_place()
traverse()
drive(x=0.1 m/s, y=0.0 m/s, theta=0.0 deg/s, 900 ms)
drive(x=0.0 m/s, y=0.0 m/s, theta=28.0 deg/s, 900 ms)
drive(x=0.095 m/s, y=0.0 m/s, theta=0.0 deg/s, 850 ms)
drive(x=0.085 m/s, y=-0.035 m/s, theta=0.0 deg/s, 850 ms)
drive(x=0.095 m/s, y=-0.015 m/s, theta=0.0 deg/s, 900 ms)
drive(x=0.0 m/s, y=0.0 m/s, theta=28.0 deg/s, 900 ms)
drive(x=0.06 m/s, y=-0.075 m/s, theta=0.0 deg/s, 850 ms)
traverse()
drive(x=0.075 m/s, y=-0.045 m/s, theta=0.0 deg/s, 850 ms)
drive(x=0.0 m/s, y=0.0 m/s, theta=26.0 deg/s, 800 ms)
drive(x=0.095 m/s, y=-0.025 m/s, theta=0.0 deg/s, 850 ms)
drive(x=0.1 m/s, y=0.0 m/s, theta=0.0 deg/s, 900 ms)
locate('cube') -> xyz [0.5033, 0.083, -0.0901], reachable=False
drive(x=0.11 m/s, y=0.025 m/s, theta=0.0 deg/s, 900 ms)
locate('cube') -> xyz [0.4368, 0.0685, -0.0901], reachable=False
drive(x=0.115 m/s, y=0.045 m/s, theta=0.0 deg/s, 900 ms)
locate('cube') -> xyz [0.3491, 0.0308, -0.0901], reachable=False
drive(x=0.1 m/s, y=0.035 m/s, theta=0.0 deg/s, 850 ms)
locate('cube') -> xyz [0.2804, -0.0117, -0.0901], reachable=True
gripper(54.6%)
move_to([0.2804, -0.0117, -0.044], approach='grasp')
move_to([0.287, -0.017, -0.069], approach='grasp')
move_to([0.286, -0.023, -0.069], approach='grasp')
move_to([0.285, -0.031, -0.069], approach='grasp')
gripper(26.0%)
move_to([0.283, -0.029, -0.043], approach='grasp')
move_to([0.25, -0.022, -0.025], approach='grasp')
home()
drive(x=-0.1 m/s, y=-0.035 m/s, theta=0.0 deg/s, 850 ms)
drive(x=-0.11 m/s, y=-0.035 m/s, theta=0.0 deg/s, 900 ms)
drive(x=-0.11 m/s, y=-0.025 m/s, theta=0.0 deg/s, 900 ms)
drive(x=-0.1 m/s, y=0.0 m/s, theta=0.0 deg/s, 900 ms)
drive(x=-0.095 m/s, y=0.0 m/s, theta=0.0 deg/s, 900 ms)
drive(x=0.0 m/s, y=0.0 m/s, theta=-25.0 deg/s, 760 ms)
drive(x=-0.075 m/s, y=0.03 m/s, theta=0.0 deg/s, 850 ms)
drive(x=-0.1 m/s, y=0.0 m/s, theta=0.0 deg/s, 950 ms)
drive(x=-0.09 m/s, y=0.025 m/s, theta=0.0 deg/s, 900 ms)
drive(x=0.0 m/s, y=0.0 m/s, theta=-24.0 deg/s, 650 ms)
drive(x=-0.095 m/s, y=0.015 m/s, theta=0.0 deg/s, 850 ms)
drive(x=-0.09 m/s, y=0.03 m/s, theta=0.0 deg/s, 900 ms)
drive(x=0.0 m/s, y=0.0 m/s, theta=-24.0 deg/s, 850 ms)
drive(x=-0.105 m/s, y=0.025 m/s, theta=0.0 deg/s, 900 ms)
drive(x=-0.105 m/s, y=0.02 m/s, theta=0.0 deg/s, 950 ms)
drive(x=-0.115 m/s, y=0.02 m/s, theta=0.0 deg/s, 950 ms)
drive(x=0.0 m/s, y=0.0 m/s, theta=-22.0 deg/s, 850 ms)
drive(x=-0.135 m/s, y=0.0 m/s, theta=0.0 deg/s, 950 ms)
drive(x=-0.135 m/s, y=0.0 m/s, theta=0.0 deg/s, 950 ms)
drive(x=-0.135 m/s, y=0.0 m/s, theta=0.0 deg/s, 950 ms)
drive(x=-0.14 m/s, y=0.0 m/s, theta=0.0 deg/s, 950 ms)
drive(x=-0.14 m/s, y=0.0 m/s, theta=0.0 deg/s, 950 ms)
drive(x=-0.14 m/s, y=0.0 m/s, theta=0.0 deg/s, 950 ms)
drive(x=-0.12 m/s, y=0.0 m/s, theta=0.0 deg/s, 950 ms)
drive(x=-0.1 m/s, y=0.0 m/s, theta=0.0 deg/s, 750 ms)
drive(x=-0.08 m/s, y=0.0 m/s, theta=0.0 deg/s, 600 ms)
drive(x=0.0 m/s, y=0.085 m/s, theta=0.0 deg/s, 800 ms)
drive(x=0.0 m/s, y=0.065 m/s, theta=-2.0 deg/s, 800 ms)
```

**Strategy (verifier note):** Use short reverse steps and compare both near support feet and the far seam with the starting image before stopping. Use the far seam and support feet on both sides to judge return position, then confirm the cube with a fresh wrist image while stopped.

**Provenance:** task="Without bumping into any walls, fetch the cube from place A and bring it back to where you started.", run=20261210T115025Z-fb42694e, date=2026-12-10, verification={"verify_confirmed": true, "executed_skills": true, "no_unresolved_motion_failure": true, "expected_gripper_state": null, "gripper_percent": 27.723, "passed": true}; confirmed in 0 later run(s), failed on reuse 2 time(s).

