/*
 * Copyright (c) 2018 - 2023 Marcel Walter
 * Copyright (c) 2023 - present Chair for Design Automation, Technical University of Munich
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

/**
 * @file
 * @brief Closes the feedback loops that `open_registers` opened by routing a return wire around a hexagonal layout.
 * @author Jan Hampe (janhampe)
 */

#pragma once

#include "fiction/layouts/arrangement.hpp"
#include "fiction/layouts/clocking_scheme.hpp"
#include "fiction/layouts/gate_layout.hpp"
#include "fiction/layouts/hexagonal_layout.hpp"
#include "fiction/layouts/layout_base.hpp"
#include "fiction/synthesis/open_registers.hpp"

#include <fmt/format.h>
#include <mockturtle/networks/sequential.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <numeric>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace fiction::physical_design
{

/**
 * Parameters for `close_registers`.
 */
struct close_registers_params
{
    /**
     * Minimum number of empty columns between the layout and the innermost return wire.
     */
    uint32_t gap{1};
    /**
     * Number of columns from one return wire to the next.
     */
    uint32_t spacing{3};
};

/**
 * A register whose feedback loop `close_registers` closed.
 */
struct closed_register
{
    /**
     * Name of the register, i.e., of the primary input that carried its output.
     */
    std::string name;
    /**
     * The register's information, including its reset value.
     */
    mockturtle::register_t info;
    /**
     * Tile of the former register input pin, now the wire where the return wire starts.
     */
    layouts::layout_base::coordinate input_tile;
    /**
     * Tile of the former register output pin, now the wire where the loop re-enters the layout. Before the first value
     * has gone once around the loop, this is where the reset value has to come from.
     */
    layouts::layout_base::coordinate output_tile;
    /**
     * Tiles of the return wire from `input_tile` to `output_tile`, both excluded, in signal order.
     */
    std::vector<layouts::layout_base::coordinate> return_wire;
    /**
     * Number of tiles in the loop, which equals its delay in clock phases. The loop holds `loop_length / num_clocks()`
     * values at once.
     */
    uint32_t loop_length{0};
};

/**
 * Result of `close_registers`.
 */
struct closed_layout
{
    /**
     * The layout with closed feedback loops.
     */
    layouts::hexagonal_gate_layout layout;
    /**
     * One entry per closed register, in the order of the given registers.
     */
    std::vector<closed_register> registers;
};

namespace detail
{

/**
 * Finds a primary input or output by name.
 *
 * @param lyt Layout to search.
 * @param input `true` to search the primary inputs, `false` for the primary outputs.
 * @param name Name to find.
 * @return The terminal named `name`.
 * @throws std::invalid_argument If no terminal or more than one terminal carries `name`.
 */
[[nodiscard]] inline layouts::layout_object_id find_terminal(const layouts::hexagonal_gate_layout& lyt,
                                                             const bool input, const std::string& name)
{
    std::optional<layouts::layout_object_id> found{};

    const auto count = input ? lyt.num_pis() : lyt.num_pos();
    for (auto i = 0u; i < count; ++i)
    {
        const auto id = input ? lyt.pi_at(i) : lyt.po_at(i);
        if (lyt.get_name(id) == name)
        {
            if (found)
            {
                throw std::invalid_argument(fmt::format("the layout has more than one primary {} named '{}'",
                                                        input ? "input" : "output", name));
            }
            found = id;
        }
    }

    if (!found)
    {
        throw std::invalid_argument(
            fmt::format("the layout has no primary {} named '{}'", input ? "input" : "output", name));
    }

    return *found;
}
/**
 * Unwraps a neighbor coordinate.
 *
 * @param c Neighbor, or no value at the border of the routing frame.
 * @return The neighbor.
 * @throws std::logic_error If there is no neighbor, i.e., the routing frame is too small.
 */
[[nodiscard]] inline layouts::layout_base::coordinate neighbor(const std::optional<layouts::layout_base::coordinate>& c)
{
    if (!c)
    {
        throw std::logic_error("a return wire left its routing frame");
    }

    return *c;
}
/**
 * The tiles of one return wire, and the rows it spans.
 */
struct return_lane
{
    /**
     * Tiles from the register input to the register output, both excluded, in signal order.
     */
    std::vector<layouts::layout_base::coordinate> tiles;
    /**
     * Lowest row, i.e., the largest y-coordinate, of the lane.
     */
    int32_t bottom{0};
    /**
     * Highest row, i.e., the smallest y-coordinate, of the lane.
     */
    int32_t top{0};
};
/**
 * Routes one return wire in a pointy-top hexagonal frame. The wire leaves the register input to the south-east until
 * it reaches `column`, turns around, rises along the column, turns around again, and enters the register output from
 * the north-east. Every step changes the row by one, so a loop through the wire is twice as long as the number of rows
 * it spans. The descent is extended until that length is a multiple of `num_clocks`.
 *
 * @param frame Geometry to route in.
 * @param input Register input pin, in the bottom row of the placed logic.
 * @param output Register output pin, in the top row of the placed logic.
 * @param column Column at which the wire rises.
 * @param num_clocks Number of clock phases.
 * @return The return wire.
 * @throws std::logic_error If the wire does not fit into `frame`.
 */
[[nodiscard]] inline return_lane route_return_lane(const layouts::hexagonal_layout&        frame,
                                                   const layouts::layout_base::coordinate& input,
                                                   const layouts::layout_base::coordinate& output, const int32_t column,
                                                   const uint32_t num_clocks)
{
    // the tiles from `start`, excluded, to the first tile at or beyond `column`, stepping with `step`
    const auto walk_to_column = [column](auto current, const auto& step)
    {
        std::vector<layouts::layout_base::coordinate> tiles{};
        while (tiles.empty() || current.x < column)
        {
            current = neighbor(step(current));
            tiles.push_back(current);
        }
        return tiles;
    };

    // descent: south-east from the register input
    auto descent = walk_to_column(input, [&frame](const auto& c) { return frame.south_east(c); });
    // arrival, walked backwards: north-east from the register output
    const auto arrival = walk_to_column(output, [&frame](const auto& c) { return frame.north_east(c); });

    // the loop is 2 * (bottom - top) phases long
    while ((2 * (descent.back().y - arrival.back().y)) % static_cast<int32_t>(num_clocks) != 0)
    {
        descent.push_back(neighbor(frame.south_east(descent.back())));
    }

    // ascent: from the north-east of the lower turn to the south-east of the upper turn, stepping towards the column
    // of the latter
    const auto end = neighbor(frame.south_east(arrival.back()));

    std::vector<layouts::layout_base::coordinate> ascent{neighbor(frame.north_east(descent.back()))};
    while (ascent.back().y > end.y)
    {
        const auto ne = neighbor(frame.north_east(ascent.back()));
        const auto nw = neighbor(frame.north_west(ascent.back()));
        ascent.push_back(std::abs(ne.x - end.x) <= std::abs(nw.x - end.x) ? ne : nw);
    }
    if (ascent.back() != end)
    {
        throw std::logic_error("a return wire cannot reach its upper turn");
    }

    return_lane lane{.tiles = {}, .bottom = descent.back().y, .top = arrival.back().y};
    lane.tiles.insert(lane.tiles.end(), descent.cbegin(), descent.cend());
    lane.tiles.insert(lane.tiles.end(), ascent.cbegin(), ascent.cend());
    lane.tiles.insert(lane.tiles.end(), arrival.crbegin(), arrival.crend());

    return lane;
}
/**
 * Rounds `value` down to a multiple of `unit`.
 *
 * @param value Nonnegative value.
 * @param unit Positive unit.
 * @return The largest multiple of `unit` that is at most `value`.
 */
[[nodiscard]] constexpr int32_t round_down(const int32_t value, const int32_t unit) noexcept
{
    return (value / unit) * unit;
}

}  // namespace detail

/**
 * Closes the feedback loops of a layout whose network was opened by `open_registers`. For every register, the primary
 * output that receives the register input and the primary input that carries the register output become wires, and a
 * return wire connects them around the outside of the layout. The other primary inputs and outputs remain.
 *
 * The return wires leave the bottom row to the south-east, rise to the right of the layout, and enter the top row from
 * the north-east. They therefore need tiles whose ports differ from those of the Bestagon library: wires that carry
 * signals northwards, and turns with both ports on the same side. Every tile of a return wire whose clock number does
 * not follow from the row clocking gets an individual clock number, so that each tile is clocked one phase after its
 * predecessor. Every loop's length is a multiple of the number of clock phases, so a loop holds
 * `loop_length / num_clocks()` values at once. The layout is enlarged as needed and its contents are moved down by a
 * multiple of the clocking scheme's period.
 *
 * All loops must have the same length, so that the register values of one clock cycle arrive together. Nested return
 * wires are longer the further out they run, so layouts with more than one register are not supported yet unless
 * their loops happen to be equally long.
 *
 * @param lyt Row-clocked hexagonal layout with pointy-top tiles, e.g., from `hexagonalization` with extended input and
 * output pins. Every register output pin must lie in the top row and every register input pin in the bottom row.
 * @param registers The register pairs that `open_registers` returned for the layout's network.
 * @param ps Parameters.
 * @return The layout with closed loops and one entry per register.
 * @throws std::invalid_argument If the layout is not row-clocked with pointy-top tiles, a register pin is missing or
 * not in its outer row, the return wires would cross, or the loops would differ in length.
 * @throws std::logic_error If a return wire collides with another object, which the construction rules out.
 */
[[nodiscard]] inline closed_layout close_registers(const layouts::hexagonal_gate_layout&          lyt,
                                                   const std::vector<synthesis::opened_register>& registers,
                                                   const close_registers_params&                  ps = {})
{
    using coordinate = layouts::layout_base::coordinate;

    closed_layout result{.layout = lyt.clone(), .registers = {}};

    if (registers.empty())
    {
        return result;
    }

    if (!layouts::is_row_arrangement(lyt.get_arrangement()))
    {
        throw std::invalid_argument("closing registers requires a hexagonal layout with pointy-top tiles");
    }
    if (!lyt.is_clocking_scheme(layouts::clocking::ROW_NAME) || !lyt.is_regularly_clocked())
    {
        throw std::invalid_argument("closing registers requires a layout with regular row clocking");
    }

    const auto width  = static_cast<int32_t>(lyt.width());
    const auto height = static_cast<int32_t>(lyt.height());
    const auto phases = lyt.num_clocks();

    struct register_pins
    {
        layouts::layout_object_id output;
        layouts::layout_object_id input;
        coordinate                output_tile;
        coordinate                input_tile;
    };

    std::vector<register_pins> pins{};
    for (const auto& r : registers)
    {
        const auto output = detail::find_terminal(lyt, true, r.pi_name);
        const auto input  = detail::find_terminal(lyt, false, r.po_name);
        pins.push_back(
            {.output = output, .input = input, .output_tile = lyt.get_tile(output), .input_tile = lyt.get_tile(input)});

        if (pins.back().output_tile.y != 0 || pins.back().input_tile.y != height - 1)
        {
            throw std::invalid_argument(fmt::format(
                "the pins of register '{}' must lie in the top and the bottom row of the layout", r.pi_name));
        }
    }

    // the return wire of the rightmost register input runs innermost; nested wires do not cross if the register
    // outputs come in the same order
    std::vector<std::size_t> order(registers.size());
    std::iota(order.begin(), order.end(), std::size_t{0});
    std::ranges::sort(order,
                      [&pins](const auto a, const auto b) { return pins[a].input_tile.x > pins[b].input_tile.x; });
    for (std::size_t k = 1; k < order.size(); ++k)
    {
        if (pins[order[k]].output_tile.x >= pins[order[k - 1]].output_tile.x)
        {
            throw std::invalid_argument(fmt::format("the return wires of registers '{}' and '{}' would cross",
                                                    registers[order[k - 1]].pi_name, registers[order[k]].pi_name));
        }
    }

    // route in a frame that is large enough in every direction; rows move by multiples of the period, which keeps the
    // row clocking and the offset of the shifted rows
    const int32_t period    = phases % 2 == 0 ? phases : 2 * phases;
    const auto    outermost = width + static_cast<int32_t>(ps.gap + (ps.spacing * (registers.size() - 1)));
    const auto    margin    = (((2 * (outermost + period + 2)) / period) + 1) * period;

    const layouts::hexagonal_layout frame{lyt.get_arrangement(), {outermost + period + 4, height + (2 * margin), 1}};

    std::vector<detail::return_lane> lanes(registers.size());
    for (std::size_t k = 0; k < order.size(); ++k)
    {
        const auto& p   = pins[order[k]];
        lanes[order[k]] = detail::route_return_lane(frame, {p.input_tile.x, p.input_tile.y + margin},
                                                    {p.output_tile.x, p.output_tile.y + margin},
                                                    width + static_cast<int32_t>(ps.gap + (ps.spacing * k)), phases);
    }

    const auto loop_length = [height](const detail::return_lane& lane)
    { return static_cast<uint32_t>(height + static_cast<int32_t>(lane.tiles.size())); };

    for (std::size_t i = 1; i < lanes.size(); ++i)
    {
        if (loop_length(lanes[i]) != loop_length(lanes[0]))
        {
            throw std::invalid_argument(
                fmt::format("the loops of registers '{}' and '{}' would differ in length ({} and {} phases), which is "
                            "not supported yet",
                            registers[0].pi_name, registers[i].pi_name, loop_length(lanes[0]), loop_length(lanes[i])));
        }
    }

    // drop the unused rows above the highest return wire
    const auto top    = std::ranges::min(lanes, {}, &detail::return_lane::top).top;
    const auto bottom = std::ranges::max(lanes, {}, &detail::return_lane::bottom).bottom;
    const auto drop   = detail::round_down(top, period);
    const auto shift  = margin - drop;

    int32_t right = width - 1;
    for (auto& lane : lanes)
    {
        for (auto& t : lane.tiles)
        {
            t.y -= drop;
            right = std::max(right, t.x);
        }
    }

    auto& out = result.layout;
    out.resize({right + 1, bottom - drop + 1, lyt.layers()});

    // move the contents down, starting at the bottom row so that every target is free, and moving ground tiles before
    // the crossings above them
    std::vector<layouts::layout_object_id> objects{};
    out.foreach_object([&objects](const auto& id) { objects.push_back(id); });
    std::ranges::sort(objects,
                      [&out](const auto& a, const auto& b)
                      {
                          const auto ta = out.get_tile(a);
                          const auto tb = out.get_tile(b);
                          return ta.y != tb.y ? ta.y > tb.y : ta.z < tb.z;
                      });
    for (const auto& id : objects)
    {
        const auto t = out.get_tile(id);
        out.move_object(id, {t.x, t.y + shift, t.z});
    }

    std::set<coordinate> used{};
    for (const auto& lane : lanes)
    {
        for (const auto& t : lane.tiles)
        {
            for (auto z = 0u; z < out.layers(); ++z)
            {
                if (out.find_object({t.x, t.y, static_cast<int32_t>(z)}).has_value())
                {
                    throw std::logic_error(
                        fmt::format("a return wire collides with the object at ({},{},{})", t.x, t.y, z));
                }
            }
            if (!used.insert(t).second)
            {
                throw std::logic_error(fmt::format("two return wires share the tile ({},{})", t.x, t.y));
            }
        }
    }

    for (std::size_t i = 0; i < registers.size(); ++i)
    {
        const auto& r    = registers[i];
        const auto& p    = pins[i];
        const auto& lane = lanes[i];

        const auto driver = out.source({.object = p.input, .index = 0});
        if (!driver)
        {
            throw std::invalid_argument(fmt::format("the register input pin '{}' is not driven", r.po_name));
        }

        std::vector<layouts::layout_input_port> sinks{};
        out.foreach_sink(p.output, [&sinks](const auto& port) { sinks.push_back(port); });

        const auto input_tile  = out.get_tile(p.input);
        const auto output_tile = out.get_tile(p.output);

        out.remove(p.input);
        out.remove(p.output);

        auto previous = out.create_buf(*driver, input_tile);
        out.set_name(previous, r.po_name);

        auto clock = out.get_clock_number(input_tile);
        for (const auto& t : lane.tiles)
        {
            clock = static_cast<decltype(clock)>((clock + 1) % phases);
            if (out.get_clock_number(t) != clock)
            {
                out.assign_clock_number(t, clock);
            }
            previous = out.create_buf(previous, t);
        }

        if ((clock + 1) % phases != out.get_clock_number(output_tile))
        {
            throw std::logic_error(fmt::format("the return wire of register '{}' arrives out of phase", r.pi_name));
        }

        const auto entry = out.create_buf(previous, output_tile);
        out.set_name(entry, r.pi_name);
        for (const auto& port : sinks)
        {
            out.connect(entry, port);
        }

        result.registers.push_back({
            .name        = r.pi_name,
            .info        = r.info,
            .input_tile  = input_tile,
            .output_tile = output_tile,
            .return_wire = lane.tiles,
            .loop_length = loop_length(lane),
        });
    }

    return result;
}

}  // namespace fiction::physical_design
