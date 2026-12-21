# Vortex fleet firmware books

This folder holds the two books for the Vortex fleet firmware. The fleet
firmware is ArduPilot `Copter-4.7.3` with the Vortex commits, on the branch
`vortex/fleet-4.7`. [VORTEX.md](../../VORTEX.md) gives the branch rules.

The books describe the tree of the step 1 candidate: fleet `810072ac39`
plus the merged topics F-17, F-23, F-11 and the test part of F-26. Fleet
`810072ac39` contains the items F-8, F-9, F-9b, F-10, F-12, F-13, F-14 and
F-16. The gate of the candidate did not run before this text was written.
The candidate is not a release, and it is not certified. A green gate is
not a release. The developer guide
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
