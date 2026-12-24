(close-registers)=

# Closing Register Loops

`close_registers` turns a hexagonal layout of a network that {ref}`open_registers <open-registers>` opened back into a
sequential layout. It replaces each register's primary input and output pins with wires and connects them by a return
wire around the left or the right side of the layout, choosing the sides that give the shortest loops. All loops have
the same length, a multiple of the number of clock phases, so that the register values of one clock cycle arrive
together; shorter ones get detours and meanders. A loop of `n` phases holds `n / 4` values at once with four phases.

Return wires run diagonally where other wires cross them and straight along a row elsewhere. A step along the row can
take a detour through the next row, which adds one tile. The remaining primary inputs and outputs move to the top and the bottom row and cross the
return wires on Bestagon's crossing tile.

The next inputs of a computation are due exactly `n / 4` clock cycles after the previous ones. The layout accepts new
inputs in every clock cycle and thus runs `n / 4` independent computations in turns. Pass the closed registers to
`critical_path_length_and_throughput` to obtain this number. Loops hold undefined values at power-up, so the circuit
has to set its registers itself, for example with a `load` input.

The input layout is row-clocked with pointy-top tiles and has all register pins in its outer rows, as
`hexagonalization` produces with extended input and output pins. The return wires need tiles that the Bestagon gate
library does not provide: wires that carry signals sideways or northwards, turns with both ports on the same side, and individual
clock numbers.

::::{tab-set}
:sync-group: language

:::{tab-item} C++
:sync: cpp

**Header:** `fiction/physical_design/close_registers.hpp`

```{doxygenstruct} fiction::physical_design::close_registers_params
:members:
```

```{doxygenstruct} fiction::physical_design::closed_register
:members:
```

```{doxygenstruct} fiction::physical_design::closed_layout
:members:
```

```{doxygenfunction} fiction::physical_design::close_registers

```

:::

::::
