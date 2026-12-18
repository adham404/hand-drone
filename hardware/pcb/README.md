# Electronics (Via)

Boards are described in Python and built with [Via](https://via.computer) (`reagent-systems/via`, MIT),
which drives KiCad 10, ngspice and FreeRouting.

```bash
workcenter design design.py --route   # write schematic + routed board
workcenter gates .                    # ERC, DRC, SIM, EXPORT -> GREEN/RED
workcenter next                       # what to fix when a gate fails
```

Fab outputs (Gerbers, drill, BOM, PDF) land in `build/fab/` only when every gate passes.

Note: Via is v0.1 and officially targets Ubuntu 24.04; on macOS follow its Mac guide or run it in a Linux VM/container.
