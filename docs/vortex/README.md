# Vortex fleet firmware books

This folder holds the two books for the Vortex fleet firmware. The fleet
firmware is ArduPilot `Copter-4.7.3` with the Vortex commits, on the branch
`vortex/fleet-4.7`. [VORTEX.md](../../VORTEX.md) gives the branch rules.

On 2026-12-23 the access model of the owner rulings R1 to R7 came on top of
this tree. It is built, gate pending. On 2026-12-24 the owner removed the
cloud arming lock: one normal arm
([section 3.4](developer-guide/03-4-arming.md)).

The books describe the tree of step 3: the items F-20, F-21, F-26 and the
fault tests of F-24 (with the companion failsafe flight), on step 2. Step 2
has the items F-18, F-19 and F-22, with the owner rulings S-113 to S-129 and
the cloud arming lock rule of 2026-12-22 (replaced on 2026-12-24). This tree is step 3 on step 2. The
fleet branch takes it only after its gate record is GREEN and the owner
approves. Its gate record is not in this book. Step 2 goes into the fleet
branch first.

Step 1 (`abf4282edf`) is in the fleet branch. It is fleet `810072ac39` plus
F-17, F-23, F-11, the test part of F-26, F-29 and F-30. Fleet `810072ac39`
contains the items F-8, F-9, F-9b, F-10, F-12, F-13, F-14 and F-16. No step
is a release, and no step is certified. A green gate is not a release. The
developer guide
([chapter 8](developer-guide/08-open-work.md)) gives the state of each
item.

| Book | For | Start here |
|---|---|---|
| User guide | Pilots, operators and the staff who set up and admit an aircraft | [user-guide/README.md](user-guide/README.md) |
| Developer guide | Engineers of the firmware team | [developer-guide/README.md](developer-guide/README.md) |

The books are written in ASD-STE100 Simplified Technical English. The
`vortex docs check` CI workflow (`Tools/scripts/vortex_check_docs.py`) checks
every page of both books against the code: each path, parameter, DDS topic
and Vortex autotest that a page names must exist in the tree.
