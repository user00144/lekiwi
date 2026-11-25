# Failure Ledger: approaches already tried

Auto-recorded by the plan-act loop from failed attempts (infrastructure stops excluded).
Source of truth: the JSON file next to this one; do not edit by hand.

## F001 · resolved · Front-camera locate followed by a standard pick, then a wrist-guided regrasp near the arm's forward reach. The grip monitor stopped both lifts near the floor.

**Host evidence:** last tools `move_to>gripper>move_to>gripper>move_to`, last arm target [0.28, -0.02, -0.06]

**Task:** Inspect Front and Wrist Camera, and Place the cube into the cup

**Failure:** skill-level move_to object_slipped at step 'move_to' (robot stopped the arm in motion at 6%: gripper 26.485% < 27.0%); failed 1 time(s). Last reason: The grip monitor stopped both lifts, and both cameras show the cube still on the carpet. The wrist-guided correction left the cube at the pad tips and the arm fell short near full extension. Replan from a closer base stance so the arm has room to seat both pads before a monitored test lift.

**Executed (host-recorded):**

```text
move_to([0.2671, -0.0296, -0.0501], approach='grasp')
move_to([0.269, -0.028, -0.08], approach='grasp')
gripper(26.0%)
gripper(54.6%)
move_to([0.289, -0.024, -0.079], approach='grasp')
move_to([0.3, -0.017, -0.079], approach='grasp')
gripper(26.0%)
move_to([0.286, -0.017, -0.063], approach='grasp')  # failed: move_to: stopped mid-motion by the in-motion monitor at 6% (gripper 26.485% < 27.0%): the object is probably no longer between the jaws
```

**Why (hypothesis, supported):** grip_lost — The cube was too far forward in the jaws for both pads to seat securely. Tip contact let the cube turn or slip as the jaws settled, leaving too little grip to start the lift.

**Change to test it:** With the jaws open and the arm retracted, move the base a few centimeters closer before repeating the staged grasp. Use the wrist view to seat the cube deeper between the pads before closure. — expected: The wrist view shows both pads seated against opposite sides of the cube. The settled gripper stays above 27%, and a short monitored lift visibly clears the carpet.

**Aspects (last review):**
- inspection: **error** — The front view established reachability at step 9. At the retry, I mistook the cube appearing between the jaws for enough overlap with both pads. The wrist frames show contact near the tips. → fix: Pause with the jaws open at grasp height and use the wrist view to check fore-aft overlap and lateral centering before closing.
- execution: **error** — The grip monitor stopped the first lift at 6% when the gripper read 26.485%, below the 27% threshold. The staged retry also stopped, with the gripper already below threshold at motion start. → fix: Reopen and reseat the jaws. Attempt a short monitored lift only after both pads visibly contact the cube and the settled reading stays above threshold.
- planning: **error** — The initial pick bundled closure and lift before a wrist check. The retry added a wrist check but continued from a stance where the arm fell short on the forward correction. → fix: Retract the arm and move the base slightly closer to give the gripper room to advance. Use the wrist view to finish alignment if the cube leaves the front camera's view.

- Tested in 20261119T074250Z-f07b1095 attempt 2: supported — change: Advance the stowed base about 3 cm before the next staged grasp. Check fore-aft overlap at grasp height, wait for the closed grip to settle above 27%, then test with a short monitored lift over the carpet.

**Resolved by:** 20261119T074250Z-f07b1095

## F002 · resolved · Raised free approach with incremental forward corrections, followed by release based on front alignment and partial wrist overlap. The cube landed beside the cup.

**Host evidence:** last tools `locate>drive>locate>move_to>gripper`, last arm target [0.32, 0.0, 0.12]

**Task:** Inspect Front and Wrist Camera, and Place the cube into the cup

**Failure:** task-level goal goal_not_achieved; failed 1 time(s). Last reason: The release missed. The front image shows the cube on the carpet left of the upright cup, and the wrist image shows the empty cup. Both views supported lateral alignment, but the release pose still needed a reliable depth check.

**Executed (host-recorded):**

```text
drive(x=0.12 m/s, y=0.0 m/s, theta=0.0 deg/s, 550 ms)
locate('cup base') -> xyz [0.2811, 0.0069, -0.0901], reachable=True
move_to([0.17, 0.007, 0.12], approach='free')
move_to([0.278, 0.007, 0.12], approach='free')
move_to([0.299, 0.007, 0.116], approach='free')
move_to([0.314, 0.008, 0.11], approach='free')
move_to([0.324, 0.008, 0.117], approach='free')
gripper(54.6%)
```

**Why (hypothesis, inconclusive):** release_misaligned — The cube's vertical footprint still overlapped the near rim at release. It may have clipped the rim and deflected onto the carpet.

**Change to test it:** After regrasping, use a more top-down wrist view at the release pose. Center the cube's vertical footprint within the near and far rim edges before opening. — expected: The changed view should expose the depth offset before release. Correcting it should let the cube pass through the rim and appear at the bottom of the cup.

**Aspects (last review):**
- inspection: **error** — The front view showed lateral alignment, but the cube hid the near rim in the wrist view. I treated partial overlap in that oblique view as confirmation of depth. → fix: Get a more top-down wrist view that resolves both rim edges and shows whether the cube's full vertical footprint fits inside the opening.
- execution: **error** — The elbow repeatedly undershot the final approach targets and settled in a stable hold. The gripper opened as commanded and the cube left the jaws. The frames do not show whether it struck the rim. → fix: After an undershoot, use the measured pose to choose a new waypoint with enough height to clear the rim, then recheck both views.
- planning: **error** — Step 32 released the cube before the plan's depth check was satisfied. The earlier lift undershoot had already been recovered, and the cube remained seated through the transfer. → fix: Make confirmed vertical clearance inside the opening a prerequisite for release. Change the viewing pose if the held cube masks a rim edge.

- Tested in 20261119T075412Z-3d06b510 attempt 2: inconclusive — change: Identify both inner rim edges from a laterally offset, more top-down wrist pose before centering. Use that rim reference and the measured arm pose to confirm the full vertical drop path before opening.
- Tested in 20261119T081234Z-93f63080 attempt 1: inconclusive — change: Resolve both inner rim arcs from an offset wrist view and center the cube's full vertical footprint. Raise about 1 cm from that aligned pose, then recheck the drop path and full jaw-opening clearance before release.

**Resolved by:** 20261119T082327Z-b7b61849

## F003 · resolved · locate>move_to>gripper>move_to>gripper (last arm target [0.34, -0.02, 0.12])

**Host evidence:** last tools `locate>move_to>gripper>move_to>gripper`, last arm target [0.34, -0.02, 0.12]

**Task:** Inspect Front and Wrist Camera, and Place the cube into the cup

**Failure:** task-level goal goal_not_achieved; failed 1 time(s). Last reason: budget_steps

**Executed (host-recorded):**

```text
move_to([0.278, 0.034, -0.074], approach='grasp')
gripper(26.0%)
move_to([0.273, 0.035, -0.044], approach='grasp')
move_to([0.24, 0.043, 0.143], approach='free')
move_to([0.302, 0.026, 0.14], approach='free')
move_to([0.328, -0.015, 0.13], approach='free')
move_to([0.337, -0.019, 0.126], approach='free')
gripper(54.6%)
```

**Resolved by:** 20261119T082327Z-b7b61849

