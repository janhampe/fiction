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
#include <limits>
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
    uint32_t gap{0};
    /**
     * Number of columns from one return wire to the next, not counting the two columns that each meander of the inner
     * wire takes. Must be at least 1, so that neighboring return wires use neighboring tiles at the closest.
     */
    uint32_t spacing{1};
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
    /**
     * Largest depth that each meander of the lane can take.
     */
    std::vector<int32_t> max_depths;
};
/**
 * Routes one return wire in a pointy-top hexagonal frame. The wire leaves the register input to the south-east until
 * it reaches `column`, turns around, rises, turns around again, and enters the register output from the north-east.
 * Every step changes the row by one.
 *
 * Without meanders, the wire rises along `column`, and the descent is extended until the loop length is a multiple of
 * `num_clocks`. Each meander takes two more columns: the wire rises in one column, turns around below the wire that
 * enters the register output, descends in the next column, and turns around again to rise in the column after that.
 * A meander of depth `d` descends over `d + 1` tiles and adds `2 * d + 4` tiles to the loop. The meanders lie above the
 * lower turn, so they leave the rows below the lane free for the lanes around it.
 *
 * @param frame Geometry to route in.
 * @param input Register input pin, in the bottom row of the placed logic.
 * @param output Register output pin, in the top row of the placed logic.
 * @param column Column at which the wire rises.
 * @param num_clocks Number of clock phases.
 * @param depths Depth of each meander, at most the lane's `max_depths`, which do not depend on `depths`.
 * @return The return wire.
 * @throws std::logic_error If the wire does not fit into `frame`.
 */
[[nodiscard]] inline return_lane route_return_lane(const layouts::hexagonal_layout&        frame,
                                                   const layouts::layout_base::coordinate& input,
                                                   const layouts::layout_base::coordinate& output, const int32_t column,
                                                   const uint32_t num_clocks, const std::vector<int32_t>& depths)
{
    using coordinate = layouts::layout_base::coordinate;

    // the tiles from `start`, excluded, to the first tile at or beyond `target`, stepping with `step`
    const auto walk_to_column = [](auto current, const int32_t target, const auto& step)
    {
        std::vector<coordinate> tiles{};
        while (tiles.empty() || current.x < target)
        {
            current = neighbor(step(current));
            tiles.push_back(current);
        }
        return tiles;
    };

    const auto meanders = static_cast<int32_t>(depths.size());

    // descent: south-east from the register input
    auto descent = walk_to_column(input, column, [&frame](const auto& c) { return frame.south_east(c); });
    // the first rising column; each meander adds two more
    const auto first = neighbor(frame.north_east(descent.back())).x;
    // arrival, walked backwards: north-east from the register output to the last rising column
    const auto arrival = walk_to_column(output, meanders == 0 ? column : first + (2 * meanders),
                                        [&frame](const auto& c) { return frame.north_east(c); });

    if (meanders == 0)
    {
        // the loop is 2 * (bottom - top) phases long
        while ((2 * (descent.back().y - arrival.back().y)) % static_cast<int32_t>(num_clocks) != 0)
        {
            descent.push_back(neighbor(frame.south_east(descent.back())));
        }
    }

    return_lane lane{.tiles = descent, .bottom = descent.back().y, .top = arrival.back().y, .max_depths = {}};

    // each meander turns around one row below the arrival in the two columns of its upper turn, and descends at most
    // to the row above the lower turn
    std::vector<int32_t> tops{};
    for (auto i = 0; i < meanders; ++i)
    {
        const auto x   = first + (2 * i);
        auto       low = std::numeric_limits<int32_t>::min();
        for (const auto& t : arrival)
        {
            if (t.x == x || t.x == x + 1)
            {
                low = std::max(low, t.y);
            }
        }
        tops.push_back(low + 1);
        lane.max_depths.push_back(lane.bottom - 1 - tops.back());

        if (lane.max_depths.back() < 0)
        {
            throw std::logic_error("a return wire has no room for a meander");
        }
    }

    auto       current = descent.back();
    const auto step    = [&lane, &current](const std::optional<coordinate>& c)
    {
        current = neighbor(c);
        lane.tiles.push_back(current);
    };
    // steps up or down until `row`, choosing the neighbor whose x-coordinate is closer to `x`
    const auto rise_or_fall = [&frame, &current, &step](const int32_t row, const int32_t x)
    {
        while (current.y != row)
        {
            const auto up = current.y > row;
            const auto e  = neighbor(up ? frame.north_east(current) : frame.south_east(current));
            const auto w  = neighbor(up ? frame.north_west(current) : frame.south_west(current));
            step(std::abs(e.x - x) <= std::abs(w.x - x) ? e : w);
        }
    };

    // lower turn
    step(frame.north_east(current));
    for (auto i = 0; i < meanders; ++i)
    {
        const auto x = first + (2 * i);

        rise_or_fall(tops[static_cast<std::size_t>(i)], x);
        step(frame.north_east(current));
        step(frame.south_east(current));
        rise_or_fall(tops[static_cast<std::size_t>(i)] + depths[static_cast<std::size_t>(i)], x + 1);
        step(frame.south_east(current));
        step(frame.north_east(current));
    }

    // last rise: to the south-east of the upper turn
    const auto end = neighbor(frame.south_east(arrival.back()));
    rise_or_fall(end.y, end.x);
    if (current != end)
    {
        throw std::logic_error("a return wire cannot reach its upper turn");
    }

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
 * All loops have the same length, so that the register values of one clock cycle arrive together. Nested return wires
 * are longer the further out they run, so the inner ones get meanders: each meander descends next to the rising part of
 * the wire and rises again, which takes two more columns. The meanders move the outer wires outwards, which makes those
 * longer too, so `close_registers` adds meanders until every loop can reach the length of the longest one, rounded up
 * to a multiple of the number of clock phases.
 *
 * @param lyt Row-clocked hexagonal layout with pointy-top tiles, e.g., from `hexagonalization` with extended input and
 * output pins. Every register output pin must lie in the top row and every register input pin in the bottom row.
 * @param registers The register pairs that `open_registers` returned for the layout's network.
 * @param ps Parameters.
 * @return The layout with closed loops and one entry per register.
 * @throws std::invalid_argument If `ps.spacing` is 0, the layout is not row-clocked with pointy-top tiles, a register
 * pin is missing or not in its outer row, or the return wires would cross.
 * @throws std::logic_error If a return wire collides with another object or misses its length, which the construction
 * rules out.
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

    if (ps.spacing == 0)
    {
        throw std::invalid_argument("return wires need a spacing of at least one column");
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

    const int32_t period = phases % 2 == 0 ? phases : 2 * phases;

    const auto loop_length = [height](const detail::return_lane& lane)
    { return static_cast<uint32_t>(height + static_cast<int32_t>(lane.tiles.size())); };

    // the number of meanders per lane, and the depth of each; meanders widen a lane and move the lanes around it
    // outwards, which makes those longer, so the meanders are added until every lane can reach the longest loop
    std::vector<std::vector<int32_t>> depths(registers.size());
    std::vector<detail::return_lane>  lanes(registers.size());
    int32_t                           margin = 0;

    const auto route = [&]
    {
        // the rising column of each lane, from the inside out; each meander widens its lane by two columns
        std::vector<int32_t> columns(order.size());
        auto                 column = width + static_cast<int32_t>(ps.gap);
        for (const auto i : order)
        {
            columns[i] = column;
            column += static_cast<int32_t>(ps.spacing + (2 * depths[i].size()));
        }
        const auto outermost = columns[order.back()] + static_cast<int32_t>(2 * depths[order.back()].size());

        // a frame that is large enough in every direction; rows move by multiples of the period, which keeps the row
        // clocking and the offset of the shifted rows
        margin = (((2 * (outermost + period + 2)) / period) + 1) * period;
        const layouts::hexagonal_layout frame{lyt.get_arrangement(),
                                              {outermost + period + 4, height + (2 * margin), 1}};

        for (std::size_t i = 0; i < pins.size(); ++i)
        {
            const auto& p = pins[i];
            lanes[i] =
                detail::route_return_lane(frame, {p.input_tile.x, p.input_tile.y + margin},
                                          {p.output_tile.x, p.output_tile.y + margin}, columns[i], phases, depths[i]);
        }
    };

    // each meander adds at least one depth unit; the limit only guards against a geometry that cannot converge
    constexpr uint32_t max_rounds = 1000;

    uint32_t target = 0;
    for (uint32_t round = 0;; ++round)
    {
        if (round == max_rounds)
        {
            throw std::logic_error("the loops cannot be padded to equal lengths");
        }

        for (auto& d : depths)
        {
            std::ranges::fill(d, 0);
        }
        route();

        // every loop length is even, and the target is a multiple of the number of clock phases
        target = 0;
        for (const auto& lane : lanes)
        {
            target = std::max(target, loop_length(lane));
        }
        target = ((target + static_cast<uint32_t>(period) - 1) / static_cast<uint32_t>(period)) *
                 static_cast<uint32_t>(period);

        bool done = true;
        for (std::size_t i = 0; i < lanes.size(); ++i)
        {
            const auto reach =
                loop_length(lanes[i]) +
                (2 * static_cast<uint32_t>(std::reduce(lanes[i].max_depths.cbegin(), lanes[i].max_depths.cend(), 0)));
            if (reach < target)
            {
                depths[i].push_back(0);
                done = false;
            }
        }
        if (done)
        {
            break;
        }
    }

    // fill the meanders in order, each up to its largest depth
    for (std::size_t i = 0; i < lanes.size(); ++i)
    {
        auto missing = static_cast<int32_t>((target - loop_length(lanes[i])) / 2);
        for (std::size_t m = 0; m < depths[i].size(); ++m)
        {
            depths[i][m] = std::min(missing, lanes[i].max_depths[m]);
            missing -= depths[i][m];
        }
    }
    route();

    for (std::size_t i = 0; i < lanes.size(); ++i)
    {
        if (loop_length(lanes[i]) != target)
        {
            throw std::logic_error(fmt::format("the loop of register '{}' is {} instead of {} phases long",
                                               registers[i].pi_name, loop_length(lanes[i]), target));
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
