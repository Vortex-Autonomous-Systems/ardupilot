# Vortex fleet firmware books

This folder holds the two books for the Vortex fleet firmware. The fleet
firmware is ArduPilot `Copter-4.7.3` with the Vortex commits, on the branch
`vortex/fleet-4.7`. [VORTEX.md](../../VORTEX.md) gives the branch rules.

The books describe the tree of fleet `9e8e22ea3a`, the head of
`vortex/fleet-4.7` on 2026-12-18. This fleet contains the items F-8, F-9,
F-9b, F-10, F-12, F-13, F-14 and F-16. Item F-11 is not in it. This fleet
is not a release, and it is not certified.

| Book | For | Start here |
|---|---|---|
| User guide | Pilots, operators and the staff who set up and admit an aircraft | [user-guide/README.md](user-guide/README.md) |
| Developer guide | Engineers of the firmware team | [developer-guide/README.md](developer-guide/README.md) |

The books are written in ASD-STE100 Simplified Technical English. The
`vortex docs check` CI workflow (`Tools/scripts/vortex_check_docs.py`) checks
every page of both books against the code: each path, parameter, DDS topic
and Vortex autotest that a page names must exist in the tree.
