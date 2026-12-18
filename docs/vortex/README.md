# Vortex fleet firmware books

This folder holds the two books for the Vortex fleet firmware. The fleet
firmware is ArduPilot `Copter-4.7.3` with the Vortex commits, on the branch
`vortex/fleet-4.7`. [VORTEX.md](../../VORTEX.md) gives the branch rules.

The books describe the tree of the integration head `vortex/fleet-4.7-rc`:
the fleet plus the items F-9b, F-13 and F-16. The fleet branch takes this
head when its gate is green.

| Book | For | Start here |
|---|---|---|
| User guide | Pilots, operators and the staff who set up and admit an aircraft | [user-guide/README.md](user-guide/README.md) |
| Developer guide | Engineers of the firmware team | [developer-guide/README.md](developer-guide/README.md) |

The books are written in ASD-STE100 Simplified Technical English. The
`vortex docs check` CI workflow (`Tools/scripts/vortex_check_docs.py`) checks
every page of both books against the code: each path, parameter, DDS topic
and Vortex autotest that a page names must exist in the tree.
