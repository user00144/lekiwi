# Episode reflections (kiwi-01)

Written by the robot after each failed episode and read back at PLANNING of similar tasks. You may edit the text; keep each `<!-- reflection ... -->` line.

## Cup tipped during release and verification ran out of decisions

<!-- reflection {"run": "/home/jwshin/Lekiwi/runs/20261119T075412Z-3d06b510", "task": "Inspect Front and Wrist Camera, and Place the cube into the cup", "outcome": "budget_steps", "at": "2026-11-19T08:07:07.043418+00:00", "confidence": "medium"} -->
*2026-11-19 08:07 UTC · run `20261119T075412Z-3d06b510` · outcome **budget_steps** · confidence medium*

**Task.** Inspect Front and Wrist Camera, and Place the cube into the cup

**What happened.** The first staged grasp held, but the cube landed on the carpet to the left of the cup after release from a measured tip height of 0.099 m. I regrasped the cube, aligned it from an offset wrist view, and released from a measured tip height of 0.112 m. The final front frame showed the cup on its side with a cube-shaped reflection visible through the opening, and the episode reached zero decisions before verification.

**Why it failed.** Inspection and planning both contributed. The first release went ahead with uncertain depth alignment. On the second attempt I used the offset-view correction and saw both rim arcs, but inferred clearance from apparent overlap and checked the closed jaws without establishing clearance through their full opening sweep. The cup tipped during the release interval. The frames leave jaw contact and an off-center cube impact both plausible. The decision budget also left no room to act on the refreshed front frame.

**Regret.** I should have checked the full jaw opening path against the lip before commanding the second release. I should have reserved four decisions for release, a camera refresh, a clear viewing move if needed, and completion.

**Next time:**
- When both rim arcs are visible, check the cube's vertical footprint against the inner rim before opening.
- When the closed jaw tips are close to the lip, raise and recheck clearance for both jaws through the full opening sweep.
- When a release is approaching, reserve four decisions for release, camera refresh, a clear viewing move, and completion.
- When the cup tips, use a fresh view to establish the cube's position and cup orientation before deciding how to recover.

**Next hypothesis to test.** A jaw tip may have swept into the lip during the second release. Test this by raising the held cube about 1 cm from the aligned pose, rechecking depth and lateral alignment, and opening only once both jaw tips visibly clear the lip throughout the sweep. If jaw contact caused the tip, the cup should stay upright during opening.

**Evidence.** Attempt 1's recovery-start front frame shows the cube on the carpet beside the upright cup. Before the second release, the front view shows jaw tips close to the lip and the wrist view shows both rim arcs. After the gripper-only command, the wrist shows empty jaws and the rim displaced from view. The refreshed front frame shows the cup on its side. The host measured 54.0% jaw opening, no unresolved motion failure, and no completed verification. H1 remains inconclusive.

**Hypotheses this episode:** H1 release_misaligned — inconclusive: The cube's vertical footprint still overlapped the near rim at release. It may have clipped the rim and deflected onto the carpet.

## The search used up the decision budget before the cube was within reach

<!-- reflection {"run": "/home/irslab/Documents/dev/lekiwi/runs/20261210T113426Z-4aca4eca", "task": "Without bumping into any walls, fetch the cube from place A and bring it back to where you started.", "outcome": "budget_steps", "at": "2026-12-10T11:43:10.880670+00:00", "confidence": "high"} -->
*2026-12-10 11:43 UTC · run `20261210T113426Z-4aca4eca` · outcome **budget_steps** · confidence high*

**Task.** Without bumping into any walls, fetch the cube from place A and bring it back to where you started.

**What happened.** The robot made 31 skill calls, confirmed B in the right alcove, then found the cube on the carpet just left of the A marker beyond the left partition tip. A left pivot hid the cube behind the near partition, and reversing the pivot restored the view. The final locate estimated the cube at x = 0.69 m and y = 0.32 m, outside calibrated reach. The decision budget reached zero before any pickup or return.

**Why it failed.** Planning spent too much of the decision budget on scans from positions where the partitions still blocked the view, then on confirming B before exploring the left approach. An inspection error near A also cost two turns. The cube was visible from an oblique angle, but I turned toward it before clearing the near partition tip. The host recorded no unresolved motion failure.

**Regret.** I should have used the wrist camera at the first close radar stop and continued to the left approach once the near floor was visible. At the first clear sighting beside A, I should have kept the oblique heading and advanced along the visible carpet past the tip before trying to center the cube.

**Next time:**
- When close radar returns appear in the front camera’s blind zone, hold the base still and raise the wrist camera to inspect the near floor.
- When the partition still hides the corner floor, move to a visibly clear closer viewpoint before scanning again.
- When approaching A from the aisle, stay to the right of the left partition foot and keep the oblique view until the tip clears the path toward the cube.
- When the cube is visible from afar, approach on clear carpet and locate again inside calibrated reach before grasping.
- Before spending decisions on another survey, reserve enough for the approach, grasp, return, and verification.

**Next hypothesis to test.** Once the left tip is visible, short diagonal steps along the clear carpet to its right may expose a direct approach from the aisle without the B detour. Test this by keeping the oblique heading until a fresh view shows the cube beside A and the partition tip clear of the chassis path toward it.

**Evidence.** Frames after steps 26–29 show the A marker, the cube to its left, occlusion after the pivot, and restored visibility after the reverse pivot. The close forward radar pair disappeared after the arm was raised with the base stationary. The final locate reported an uncalibrated, unreachable point. The host recorded zero picks, a closed-empty gripper, and zero remaining decisions.

## Out-of-range elbow blocked homing before departure

<!-- reflection {"run": "/home/irslab/Documents/dev/lekiwi/runs/20261210T121816Z-cfb6c1f3", "task": "Without bumping into any walls, fetch the cube from place B and bring it back to where you started.", "outcome": "blocked", "at": "2026-12-10T12:20:13.965531+00:00", "confidence": "high"} -->
*2026-12-10 12:20 UTC · run `20261210T121816Z-cfb6c1f3` · outcome **blocked** · confidence high*

**Task.** Without bumping into any walls, fetch the cube from place B and bring it back to where you started.

**What happened.** The elbow started at 97.978°, above its calibrated maximum of 94.462°. The host rejected the only skill call, home, before sending a motion command. The base stayed parked, and the episode ended with zero picks.

**Why it failed.** The arm was already outside its calibrated joint range when the episode began. The planning error was treating home as a recovery skill even though it requires a valid starting pose. The earlier reflection’s approach and viewpoint lessons were incorporated into the route plan, but the arm fault prevented any navigation.

**Regret.** I should have treated the invalid calibration and disabled Cartesian motion as a blocker during initial planning. I should have made supported arm recovery a prerequisite before requesting home or planning the route in detail.

**Next time:**
- When the host reports invalid calibration and an out-of-range starting joint, keep the base parked and require supported arm recovery before homing.
- When the operator completes recovery, check a fresh observation for valid calibration and executable Cartesian motion before requesting home.
- When home is rejected before motion, retry only after fresh telemetry confirms the blocking condition has cleared.

**Next hypothesis to test.** H1 remains untested. After operator-assisted recovery returns the elbow to its calibrated range, refresh telemetry. If both reason codes clear and Cartesian motion is executable, request home with the base parked and verify that the arm reaches the compact pose.

**Evidence.** The elbow encoder read 3134 against a calibrated maximum of 3094. The host rejected home with `calibration_invalid` and `runtime_seed_out_of_range`. The reported arm pose stayed fixed, the gripper was closed and empty, and the front view showed the starting aisle.

**Hypotheses this episode:** H1 robot_fault — untested: The elbow encoder was outside its calibrated range, so the host rejected the current joint pose as the starting point for home before sending a motion command.

## Arm telemetry failed before the deeper grasp could be lifted

<!-- reflection {"run": "/home/irslab/Documents/dev/lekiwi/runs/20261210T122223Z-0c629f62", "task": "Without bumping into any walls, fetch the cube from place B and bring it back to where you started.", "outcome": "blocked", "at": "2026-12-10T12:37:52.403670+00:00", "confidence": "medium"} -->
*2026-12-10 12:37 UTC · run `20261210T122223Z-0c629f62` · outcome **blocked** · confidence medium*

**Task.** Without bumping into any walls, fetch the cube from place B and bring it back to where you started.

**What happened.** I reached place B from the recorded starting aisle with no observed wall contact. Several shallow closures failed to establish a stable grip, and the monitor stopped the first test lift at 6% when the gripper read 26.547%, below the 27% threshold. From a closer stance, both pads visibly contacted the cube and the opening initially read 30.322%. The gripper then reported device error 32, and the next observation detected zero arm servo boards, leaving the robot parked at B with the cube on the carpet.

**Why it failed.** The earlier elbow recovery lesson was applied. Fresh telemetry showed the elbow within range and homing succeeded. The pickup then stalled because I misread the cube's depth in the jaw gap and used an immediate post-close reading to start a lift before the grip settled. The closer stance improved pad overlap, but loss of arm-board communication disabled Cartesian motion before I could verify a lift or stow the arm. The cause of the communication loss is unknown.

**Regret.** I should have checked fore-aft overlap on both pads before the first closure. When the opening was barely above threshold, I should have taken a fresh stationary reading and used the closer stance sooner if the grip settled low.

**Next time:**
- When the wrist view shows overlap only at the pad tips, keep the jaws open and adjust the stance or approach depth on clear carpet.
- When the jaws close on the cube, get fresh wrist imagery and a settled reading above 27% before testing a short monitored lift.
- When arm telemetry disappears, keep the base parked until a fresh observation confirms live readings for all joints and the gripper, valid calibration, and Cartesian readiness.
- When the cube is visibly off the carpet and the arm is stowed, retrace the checked path and match nearby support feet and the far panel seam to the departure frame.

**Next hypothesis to test.** H1 remains untested through lift. After supported arm recovery, use the closer stance, confirm both pad faces overlap the cube in the wrist view, and check the settled opening before a short monitored lift. The cube should rise clear of the carpet while the opening stays above 27%.

**Evidence.** Step 44 records the monitor stop at 26.547%. Wrist frames around steps 51–52 show deeper seating and contact on both sides. Steps 53–54 show gripper telemetry loss followed by zero detected servo boards. The final front frame shows the cube still on the carpet beside the B marker.

**Hypotheses this episode:** H1 grasp_missed — untested: The first closure caught the cube near the ends of the pads. That shallow contact let the jaws settle toward their empty closure. The closer stance improved pad

