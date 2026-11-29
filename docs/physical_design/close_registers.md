(close-registers)=

# Closing Register Loops

`close_registers` turns a hexagonal layout of a network that {ref}`open_registers <open-registers>` opened back into a
sequential layout. For every register, it replaces the register's primary input and primary output pins with wires and
connects them by a return wire around the outside of the layout. The return wire leaves the bottom row, rises beside the
layout, and enters the top row, with its own clock numbers wherever the row clocking does not fit. Each return wire
runs around the left or the right side: `close_registers` splits the registers by the position of their pins and
searches for the split with the shortest loops. The search moves the split until the loops get longer, so it finds the
shortest loops if they fall and then rise across the splits. Every loop is a multiple of the number of clock phases
long, so a loop of `n` phases holds `n / 4` values at once with four phases. The return wires need tiles that the
Bestagon gate library does not provide: wires that carry signals northwards and turns with both ports on the same side.

The input layout is row-clocked with pointy-top tiles and has all register pins in its outer rows, as
`hexagonalization` produces with extended input and output pins. All loops must have the same length so that the
register values of one clock cycle arrive together. Nested return wires are longer the further out they run, so
`close_registers` pads the inner ones with meanders: the wire descends again next to its rising part and rises once
more, which takes two columns per meander. The loops then share the length of the longest one, rounded up to a multiple
of the number of clock phases.

The other primary inputs and outputs in the outer rows move to the top and the bottom row of the enlarged layout, so
that the return wires enclose no pin. Their wires cross the return wires on the crossing tile that Bestagon provides.
The inputs move up by a multiple of the clocking period, so each closed register reports a `reset_tile` on its loop, as
many tiles before the register output: the reset value enters the loop there, and the register value of a clock cycle
meets the inputs of that cycle. The outputs arrive the corresponding number of clock phases later.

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
