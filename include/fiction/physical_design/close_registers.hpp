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
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iterator>
#include <limits>
#include <numeric>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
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
     * Tile of the former register output pin, now the wire where the loop re-enters the layout.
     */
    layouts::layout_base::coordinate output_tile;
    /**
     * Tiles of the return wire from `input_tile` to `output_tile`, both excluded, in signal order.
     */
    std::vector<layouts::layout_base::coordinate> return_wire;
    /**
     * Number of tiles in the loop, which equals its delay in clock phases. The loop holds `loop_length / num_clocks()`
     * values at once, and the next inputs of a computation are due that many clock cycles after the previous ones.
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
    /**
     * Number of steps along the row below and above the placed logic. Each of them can take a detour.
     */
    std::array<int32_t, 2> level_steps{};
};
/**
 * How the part of a return wire below or above the placed logic runs from its pin to the rising column: diagonally, and
 * straight along a row once it has reached `column` and `row`.
 */
struct sideways_run
{
    /**
     * Column the diagonal has to reach.
     */
    int32_t column{0};
    /**
     * Row the diagonal has to reach.
     */
    int32_t row{0};
    /**
     * Whether the row beyond the straight part is kept free for detours.
     */
    bool detour_row{false};
    /**
     * Number of steps along the row that take a detour through the row beyond, which adds one tile each.
     */
    int32_t detours{0};
};
/**
 * Routes one return wire in a pointy-top hexagonal frame: south-east from the register input and east to `column`, up,
 * west, and south-west into the register output.
 *
 * The loop length can be raised in two ways. A detour adds one tile. Each meander takes two more columns beside
 * `column`; a meander of depth `d` adds `2 * d + 4` tiles. Without meanders, the descent goes deeper if the detours
 * cannot raise the loop length to the next multiple of `period`.
 *
 * @param frame Geometry to route in.
 * @param input Register input pin, in the bottom row of the placed logic.
 * @param output Register output pin, in the top row of the placed logic.
 * @param column Column in which the wire rises.
 * @param below The part below the placed logic.
 * @param above The part above the placed logic, walked from the register output.
 * @param period Even multiple of the number of clock phases.
 * @param depths Depth of each meander, at most the lane's `max_depths`, which do not depend on `depths`.
 * @return The return wire.
 * @throws std::logic_error If the wire does not fit into `frame`.
 */
[[nodiscard]] inline return_lane route_return_lane(const layouts::hexagonal_layout&        frame,
                                                   const layouts::layout_base::coordinate& input,
                                                   const layouts::layout_base::coordinate& output, const int32_t column,
                                                   sideways_run below, const sideways_run& above, const int32_t period,
                                                   const std::vector<int32_t>& depths)
{
    using coordinate = layouts::layout_base::coordinate;

    // a part below or above the placed logic
    struct part
    {
        std::vector<coordinate> tiles;
        // the row of the straight part, if there is one
        int32_t level_row{0};
        int32_t level_steps{0};
        int32_t detours{0};
    };
    // the tiles from `current`, excluded, until the wire can turn into the column `target`
    const auto walk_to_column = [&frame](auto current, const int32_t target, const sideways_run& run, const bool up)
    {
        const auto away = [&frame, up](const coordinate& c)
        { return neighbor(up ? frame.north_east(c) : frame.south_east(c)); };
        const auto back = [&frame, up](const coordinate& c)
        { return neighbor(up ? frame.south_east(c) : frame.north_east(c)); };

        part p{};
        while (p.tiles.empty() || back(current).x < target)
        {
            if (p.tiles.empty() || current.x < run.column || (up ? current.y > run.row : current.y < run.row))
            {
                current = away(current);
            }
            else
            {
                if (p.detours < run.detours)
                {
                    p.tiles.push_back(away(current));
                    ++p.detours;
                }
                current     = neighbor(frame.east(current));
                p.level_row = current.y;
                ++p.level_steps;
            }
            p.tiles.push_back(current);
        }
        return p;
    };

    const auto meanders = static_cast<int32_t>(depths.size());

    auto       descent = walk_to_column(input, column, below, false);
    const auto arrival = walk_to_column(output, column + (2 * meanders), above, true);

    if (meanders == 0)
    {
        // tiles missing to a multiple of the period, not counting the detours
        const auto missing = [&]
        {
            const auto loop = (input.y - output.y + 1) + static_cast<int32_t>(descent.tiles.size()) +
                              (descent.tiles.back().y - arrival.tiles.back().y - 1) +
                              static_cast<int32_t>(arrival.tiles.size()) - descent.detours - arrival.detours;
            return (period - (loop % period)) % period;
        };
        // the straight part moves down; without one, the diagonal gets longer
        while (missing() > descent.level_steps + arrival.level_steps)
        {
            if (descent.level_steps == 0)
            {
                descent.tiles.push_back(neighbor(frame.south_east(descent.tiles.back())));
            }
            else
            {
                below.row = descent.level_row + 1;
                descent   = walk_to_column(input, column, below, false);
            }
        }
    }

    return_lane lane{
        .tiles       = descent.tiles,
        .bottom      = std::ranges::max(descent.tiles, {}, &coordinate::y).y,
        .top         = std::ranges::min(arrival.tiles, {}, &coordinate::y).y,
        .max_depths  = {},
        .level_steps = {descent.level_steps, arrival.level_steps},
    };
    if (below.detour_row && descent.level_steps > 0)
    {
        lane.bottom = std::max(lane.bottom, descent.level_row + 1);
    }
    if (above.detour_row && arrival.level_steps > 0)
    {
        lane.top = std::min(lane.top, arrival.level_row - 1);
    }

    // each meander turns around below the arrival in the two columns of its upper turn, and descends at most to the
    // row above the lower turn
    std::vector<int32_t> tops{};
    for (auto i = 0; i < meanders; ++i)
    {
        const auto x   = column + (2 * i);
        auto       low = std::numeric_limits<int32_t>::min();
        for (const auto& t : arrival.tiles)
        {
            if (t.x == x || t.x == x + 1)
            {
                low = std::max(low, t.y);
            }
        }
        // the upper turn passes the tile north-east of the rising column
        auto top = low + 1;
        while (std::ranges::find(arrival.tiles, neighbor(frame.north_east(coordinate{x, top}))) != arrival.tiles.cend())
        {
            ++top;
        }
        tops.push_back(top);
        lane.max_depths.push_back(descent.tiles.back().y - 1 - tops.back());

        if (lane.max_depths.back() < 0)
        {
            throw std::logic_error("a return wire has no room for a meander");
        }
    }

    auto       current = descent.tiles.back();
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
        const auto x = column + (2 * i);

        rise_or_fall(tops[static_cast<std::size_t>(i)], x);
        step(frame.north_east(current));
        step(frame.south_east(current));
        rise_or_fall(tops[static_cast<std::size_t>(i)] + depths[static_cast<std::size_t>(i)], x + 1);
        step(frame.south_east(current));
        step(frame.north_east(current));
    }

    // last rise: to the south-east of the upper turn
    const auto end = neighbor(frame.south_east(arrival.tiles.back()));
    rise_or_fall(end.y, end.x);
    if (current != end)
    {
        throw std::logic_error("a return wire cannot reach its upper turn");
    }

    lane.tiles.insert(lane.tiles.end(), arrival.tiles.crbegin(), arrival.tiles.crend());

    return lane;
}
/**
 * What a wire to the edge of a layout finds on a tile.
 */
enum class edge_tile : uint8_t
{
    /**
     * Nothing.
     */
    EMPTY,
    /**
     * A return wire running straight from north-east to south-west.
     */
    RISING,
    /**
     * A return wire running straight from north-west to south-east.
     */
    FALLING,
    /**
     * Anything else.
     */
    BLOCKED,
};
/**
 * The `edge_tile` of every tile of a layout, row by row.
 */
struct edge_grid
{
    /**
     * Number of columns.
     */
    int32_t width{0};
    /**
     * The tiles, row by row.
     */
    std::vector<edge_tile> tiles;

    /**
     * The tile at `c`.
     *
     * @param c Tile of the layout.
     * @return A reference to the state of `c`.
     */
    [[nodiscard]] edge_tile& operator[](const layouts::layout_base::coordinate& c)
    {
        return tiles[(static_cast<std::size_t>(c.y) * static_cast<std::size_t>(width)) + static_cast<std::size_t>(c.x)];
    }
    /**
     * The tile at `c`.
     *
     * @param c Tile of the layout.
     * @return The state of `c`.
     */
    [[nodiscard]] edge_tile operator[](const layouts::layout_base::coordinate& c) const
    {
        return tiles[(static_cast<std::size_t>(c.y) * static_cast<std::size_t>(width)) + static_cast<std::size_t>(c.x)];
    }
};
/**
 * Routes the wire of a primary input up to the top row, or of a primary output down to the bottom row, as close to the
 * column of `start` as possible. The wire uses empty tiles and crosses return wires that run straight along the other
 * diagonal.
 *
 * @param lyt Geometry of the layout.
 * @param grid The tiles of the layout.
 * @param start Tile of the pin.
 * @param upward `true` to route to the top row, `false` to the bottom row.
 * @param window Largest distance from the column of `start`.
 * @return The tiles from `start`, excluded, to the edge, or no value if there is no such wire within `window`.
 */
[[nodiscard]] inline std::optional<std::vector<layouts::layout_base::coordinate>>
route_to_edge(const layouts::hexagonal_layout& lyt, const edge_grid& grid,
              const layouts::layout_base::coordinate& start, const bool upward, const int32_t window)
{
    using coordinate = layouts::layout_base::coordinate;

    const auto rows  = upward ? static_cast<int32_t>(start.y) : static_cast<int32_t>(lyt.height()) - 1 - start.y;
    const auto first = std::max(0, static_cast<int32_t>(start.x) - window);
    const auto last  = std::min(static_cast<int32_t>(lyt.width()) - 1, static_cast<int32_t>(start.x) + window);
    const auto span  = static_cast<std::size_t>(last - first) + 1;

    // the step in direction 0 goes west, the step in direction 1 east
    const auto step = [&lyt, upward](const coordinate& c, const uint8_t direction)
    {
        if (upward)
        {
            return direction == 0 ? lyt.north_west(c) : lyt.north_east(c);
        }
        return direction == 0 ? lyt.south_west(c) : lyt.south_east(c);
    };
    // whether the step into `c` in `direction` finds an empty tile, or a return wire to cross if `crossing` is `true`
    const auto passable = [&grid, upward](const coordinate& c, const uint8_t direction, const bool crossing)
    {
        const auto t = grid[c];
        if (t == edge_tile::EMPTY)
        {
            return true;
        }
        // the wire runs from north-west to south-east if it steps north-west or south-east
        const auto north_west_to_south_east = upward == (direction == 0);
        return crossing && t == (north_west_to_south_east ? edge_tile::RISING : edge_tile::FALLING);
    };

    constexpr auto unreachable = std::numeric_limits<int64_t>::max();
    // per row and column, the smallest sum of distances from the column of `start`, and the column of the row before
    std::vector<std::vector<std::pair<int64_t, int32_t>>> table(
        static_cast<std::size_t>(rows) + 1, std::vector<std::pair<int64_t, int32_t>>(span, {unreachable, 0}));
    const auto at               = [first](const int32_t x) { return static_cast<std::size_t>(x - first); };
    table[0][at(start.x)].first = 0;

    for (int32_t row = 0; row < rows; ++row)
    {
        const auto y = upward ? start.y - row : start.y + row;
        for (auto x = first; x <= last; ++x)
        {
            const auto cost = table[static_cast<std::size_t>(row)][at(x)].first;
            if (cost == unreachable)
            {
                continue;
            }
            for (uint8_t direction = 0; direction < 2; ++direction)
            {
                const auto next = step(coordinate{x, y}, direction);
                if (!next || next->x < first || next->x > last || !passable(*next, direction, row + 1 < rows))
                {
                    continue;
                }
                auto&      n         = table[static_cast<std::size_t>(row) + 1][at(next->x)];
                const auto next_cost = cost + std::abs(static_cast<int64_t>(next->x) - start.x);
                if (next_cost < n.first)
                {
                    n = {next_cost, x};
                }
            }
        }
    }

    const auto& edge = table[static_cast<std::size_t>(rows)];
    const auto  best = std::ranges::min_element(edge, {}, [](const auto& e) { return e.first; });
    if (best->first == unreachable)
    {
        return std::nullopt;
    }

    std::vector<coordinate> tiles(static_cast<std::size_t>(rows));
    auto                    x = first + static_cast<int32_t>(std::distance(edge.cbegin(), best));
    for (auto row = rows; row > 0; --row)
    {
        tiles[static_cast<std::size_t>(row) - 1] = coordinate{x, upward ? start.y - row : start.y + row};
        x                                        = table[static_cast<std::size_t>(row)][at(x)].second;
    }

    return tiles;
}

}  // namespace detail

/**
 * Closes the feedback loops of a layout whose network was opened by `open_registers`. The pins of each register become
 * wires that a return wire connects around the left or the right side of the layout; the sides follow from a search for
 * the shortest loops. All loops are equally long, a multiple of the clocking scheme's period, and inner return wires
 * get meanders and detours. Return wires run straight along a row where no other wire crosses them. The remaining
 * primary inputs and outputs move to the top and the bottom row and cross the return wires.
 *
 * The return wires need tiles that the Bestagon library lacks: wires that carry signals sideways and northwards, turns
 * with both ports on one side, and individual clock numbers.
 *
 * @param lyt Row-clocked hexagonal layout with pointy-top tiles, e.g., from `hexagonalization` with extended input and
 * output pins. Every register output pin must lie in the top row and every register input pin in the bottom row.
 * @param registers The register pairs that `open_registers` returned for the layout's network.
 * @param ps Parameters.
 * @return The layout with closed loops and one entry per register.
 * @throws std::invalid_argument If `ps.spacing` is 0, the layout is not row-clocked with pointy-top tiles, a register
 * pin is missing or not in its outer row, a primary output is not driven, or the register input and output pins do not
 * lie in the same order from left to right, so that the return wires would cross.
 * @throws std::logic_error If a return wire collides with another object or misses its length, which the construction
 * rules out, or if the wire of a primary input or output finds no way to the edge of the layout.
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

    // nested return wires do not cross if the register inputs and outputs lie in the same order from left to right
    std::vector<std::size_t> by_input(registers.size());
    std::iota(by_input.begin(), by_input.end(), std::size_t{0});
    std::ranges::sort(by_input,
                      [&pins](const auto a, const auto b) { return pins[a].input_tile.x < pins[b].input_tile.x; });
    for (std::size_t k = 1; k < by_input.size(); ++k)
    {
        if (pins[by_input[k]].output_tile.x <= pins[by_input[k - 1]].output_tile.x)
        {
            throw std::invalid_argument(fmt::format("the return wires of registers '{}' and '{}' would cross",
                                                    registers[by_input[k - 1]].pi_name,
                                                    registers[by_input[k]].pi_name));
        }
    }

    // the columns of the other primary inputs in the top row and outputs in the bottom row, whose wires cross the
    // return wires, which only their diagonal parts allow
    std::vector<int32_t> top_pins{};
    std::vector<int32_t> bottom_pins{};
    const auto           is_register_pin = [&pins](const layouts::layout_object_id id)
    { return std::ranges::any_of(pins, [id](const auto& p) { return p.input == id || p.output == id; }); };
    lyt.foreach_pi(
        [&](const auto& id)
        {
            if (lyt.get_tile(id).y == 0 && !is_register_pin(id))
            {
                top_pins.push_back(static_cast<int32_t>(lyt.get_tile(id).x));
            }
        });
    lyt.foreach_po(
        [&](const auto& id)
        {
            if (lyt.get_tile(id).y == height - 1 && !is_register_pin(id))
            {
                bottom_pins.push_back(static_cast<int32_t>(lyt.get_tile(id).x));
            }
        });

    const int32_t period = phases % 2 == 0 ? phases : 2 * phases;

    const auto loop_length = [height](const detail::return_lane& lane)
    { return static_cast<uint32_t>(height + static_cast<int32_t>(lane.tiles.size())); };

    /**
     * The return wires of one split into sides, padded to equal lengths.
     */
    struct routing
    {
        /**
         * One lane per register, in coordinates of the layout moved down by `margin` rows; tiles left of the layout
         * have negative x-coordinates.
         */
        std::vector<detail::return_lane> lanes;
        /**
         * Common loop length.
         */
        uint32_t target{0};
        /**
         * Rows above the layout in the routing frame.
         */
        int32_t margin{0};
        /**
         * Longest loop on the left and on the right side before the padding, or 0 for an empty side.
         */
        uint32_t longest_left{0};
        uint32_t longest_right{0};
        /**
         * Whether the loops are padded to `target`; otherwise, `lanes` holds the return wires without padding.
         */
        bool padded{false};
    };

    // the multiple of the period that is at least `length`
    const auto round_up = [period](const uint32_t length)
    {
        return ((length + static_cast<uint32_t>(period) - 1) / static_cast<uint32_t>(period)) *
               static_cast<uint32_t>(period);
    };

    // padding only lengthens loops, so the longest loop before the padding, rounded up, bounds the common length
    const auto bound = [&round_up](const routing& r) { return round_up(std::max(r.longest_left, r.longest_right)); };

    // routes the `k` registers with the leftmost pins around the left side and the others around the right side, and
    // pads the loops unless their bound exceeds `limit`; the left side is routed in a mirrored frame
    const auto split = [&](const std::size_t k, const uint32_t limit)
    {
        // the lanes of each side from the inside out
        const std::vector<std::size_t> left(by_input.cbegin(), by_input.cbegin() + static_cast<std::ptrdiff_t>(k));
        const std::vector<std::size_t> right(by_input.crbegin(), by_input.crend() - static_cast<std::ptrdiff_t>(k));
        std::vector<bool>              mirrored(registers.size(), false);
        for (const auto i : left)
        {
            mirrored[i] = true;
        }

        // how each lane is lengthened; index 0 of the arrays stands for the part below the layout, 1 for the part above
        struct padding
        {
            std::vector<int32_t>   depths;
            std::array<bool, 2>    detour_rows{};
            std::array<int32_t, 2> detours{};
        };
        std::vector<padding> paddings(registers.size());
        routing              r{.lanes = std::vector<detail::return_lane>(registers.size())};

        const auto route = [&]
        {
            // the rising column of each lane, from the inside out; each meander widens its lane by two columns
            std::vector<int32_t> columns(registers.size());
            int32_t              outermost = width;
            for (const auto* side : {&right, &left})
            {
                auto column = width + static_cast<int32_t>(ps.gap);
                for (const auto i : *side)
                {
                    columns[i] = column;
                    column += static_cast<int32_t>(ps.spacing + (2 * paddings[i].depths.size()));
                }
                if (!side->empty())
                {
                    outermost = std::max(outermost, columns[side->back()] +
                                                        static_cast<int32_t>(2 * paddings[side->back()].depths.size()));
                }
            }

            // a frame that is large enough in every direction; rows move by multiples of the period, which keeps the
            // row clocking and the offset of the shifted rows
            r.margin = (((2 * (outermost + period + 2)) / period) + 1) * period;
            const layouts::hexagonal_layout frame{lyt.get_arrangement(),
                                                  {outermost + period + 4, height + (2 * r.margin) + 1, 1}};

            for (const auto* side : {&right, &left})
            {
                // the rows that the straight parts of the next lane outwards have to reach, in frame coordinates
                std::optional<int32_t> above{};
                std::optional<int32_t> below{};
                for (const auto i : *side)
                {
                    // mirroring x around the layout and moving one row down maps the grid onto itself
                    const auto shift    = mirrored[i] ? 1 : 0;
                    const auto to_frame = [&](const coordinate& c)
                    { return coordinate{mirrored[i] ? width - 1 - c.x : c.x, c.y + r.margin + shift}; };
                    // the first column clear of the pins between `from` and the side of the lane
                    const auto clear = [&](const std::vector<int32_t>& xs, const int32_t from)
                    {
                        auto column = from;
                        for (const auto x : xs)
                        {
                            if (const auto f = mirrored[i] ? width - 1 - x : x; f > from)
                            {
                                column = std::max(column, f + 1);
                            }
                        }
                        return column;
                    };

                    const auto& pad    = paddings[i];
                    const auto  input  = to_frame(pins[i].input_tile);
                    const auto  output = to_frame(pins[i].output_tile);
                    auto        lane   = detail::route_return_lane(frame, input, output, columns[i],
                                                                   {
                                                                       .column     = clear(bottom_pins, input.x),
                                                                       .row        = below.value_or(input.y + 1),
                                                                       .detour_row = pad.detour_rows[0],
                                                                       .detours    = pad.detours[0],
                                                                   },
                                                                   {
                                                                       .column     = clear(top_pins, output.x),
                                                                       .row        = above.value_or(output.y - 1),
                                                                       .detour_row = pad.detour_rows[1],
                                                                       .detours    = pad.detours[1],
                                                                   },
                                                                   period, pad.depths);
                    above              = lane.top - static_cast<int32_t>(ps.spacing);
                    below              = lane.bottom + static_cast<int32_t>(ps.spacing);

                    if (mirrored[i])
                    {
                        for (auto& t : lane.tiles)
                        {
                            t = coordinate{width - 1 - t.x, t.y - shift};
                        }
                        lane.top -= shift;
                        lane.bottom -= shift;
                    }
                    r.lanes[i] = std::move(lane);
                }
            }
        };

        // chooses the meander depths and detours that lengthen lane `i` by `missing` tiles, if its padding allows
        const auto pad = [&](const std::size_t i, int32_t missing)
        {
            const auto& lane = r.lanes[i];
            auto&       p    = paddings[i];
            for (std::size_t m = 0; m < p.depths.size(); ++m)
            {
                p.depths[m] = std::min(missing / 2, lane.max_depths[m]);
                missing -= 2 * p.depths[m];
            }
            const auto detours = [&missing](const bool row, const int32_t steps)
            {
                const auto n = row ? std::min(missing, steps) : 0;
                missing -= n;
                return n;
            };
            p.detours = {
                detours(p.detour_rows[0], lane.level_steps[0]),
                detours(p.detour_rows[1], lane.level_steps[1]),
            };
            return missing == 0;
        };

        // meanders and detour rows lengthen the outer lanes, so they are added until every lane can reach the longest
        // loop
        route();
        for (std::size_t i = 0; i < r.lanes.size(); ++i)
        {
            auto& longest = mirrored[i] ? r.longest_left : r.longest_right;
            longest       = std::max(longest, loop_length(r.lanes[i]));
        }
        if (bound(r) > limit)
        {
            return r;
        }

        constexpr uint32_t max_rounds = 1000;
        for (uint32_t round = 0;; ++round)
        {
            if (round == max_rounds)
            {
                throw std::logic_error("the loops cannot be padded to equal lengths");
            }

            // the first round uses the return wires without padding
            if (round > 0)
            {
                for (auto& p : paddings)
                {
                    std::ranges::fill(p.depths, 0);
                    p.detours = {};
                }
                route();
            }

            r.target = 0;
            for (const auto& lane : r.lanes)
            {
                r.target = std::max(r.target, loop_length(lane));
            }
            r.target = round_up(r.target);

            bool done = true;
            for (std::size_t i = 0; i < r.lanes.size(); ++i)
            {
                if (pad(i, static_cast<int32_t>(r.target - loop_length(r.lanes[i]))))
                {
                    continue;
                }
                done = false;

                // a detour row costs the outer lanes less than a meander
                auto&       p     = paddings[i];
                const auto& steps = r.lanes[i].level_steps;
                if (!p.detour_rows[0] && steps[0] > 0)
                {
                    p.detour_rows[0] = true;
                }
                else if (!p.detour_rows[1] && steps[1] > 0)
                {
                    p.detour_rows[1] = true;
                }
                else
                {
                    p.depths.push_back(0);
                }
            }
            if (done)
            {
                break;
            }
        }
        route();

        for (std::size_t i = 0; i < r.lanes.size(); ++i)
        {
            if (loop_length(r.lanes[i]) != r.target)
            {
                throw std::logic_error(fmt::format("the loop of register '{}' is {} instead of {} phases long",
                                                   registers[i].pi_name, loop_length(r.lanes[i]), r.target));
            }
        }

        r.padded = true;
        return r;
    };

    // the extent of a routing: leftmost and rightmost column, and the rows from the first row kept to the bottom
    struct extent
    {
        int32_t left;
        int32_t right;
        int32_t drop;
        int32_t bottom;

        [[nodiscard]] int64_t area() const noexcept
        {
            return static_cast<int64_t>(right - left + 1) * static_cast<int64_t>(bottom - drop + 1);
        }
    };
    const auto measure = [width](const routing& r)
    {
        extent e{.left = 0, .right = width - 1, .drop = 0, .bottom = 0};
        auto   top = std::numeric_limits<int32_t>::max();
        for (const auto& lane : r.lanes)
        {
            for (const auto& t : lane.tiles)
            {
                top      = std::min(top, static_cast<int32_t>(t.y));
                e.bottom = std::max(e.bottom, static_cast<int32_t>(t.y));
                e.left   = std::min(e.left, static_cast<int32_t>(t.x));
                e.right  = std::max(e.right, static_cast<int32_t>(t.x));
            }
        }
        // drop the unused rows above the highest return wire; an even number keeps the offset of the shifted rows
        e.drop = top - (top % 2);
        return e;
    };

    // before the padding, the longest left loop grows with `k` and the longest right loop shrinks, so a binary search
    // finds the first split whose left side is longer
    std::size_t first = 0;
    std::size_t last  = registers.size();
    while (first < last)
    {
        const auto k = first + ((last - first) / 2);
        const auto r = split(k, 0);
        if (r.longest_left >= r.longest_right)
        {
            last = k;
        }
        else
        {
            first = k + 1;
        }
    }

    std::size_t best_k      = first;
    auto        best        = split(best_k, std::numeric_limits<uint32_t>::max());
    auto        best_extent = measure(best);
    // tries the split `k`; returns false if its loops are longer than the best so far, which ends the walk; this
    // assumes that the loop length falls and then rises across the splits, which is not proven; trying every split is
    // exact
    const auto try_split = [&](const std::size_t k)
    {
        auto candidate = split(k, best.target);
        if (!candidate.padded || candidate.target > best.target)
        {
            return false;
        }
        const auto e = measure(candidate);
        if (candidate.target < best.target ||
            (candidate.target == best.target &&
             (e.area() < best_extent.area() || (e.area() == best_extent.area() && k < best_k))))
        {
            best        = std::move(candidate);
            best_extent = e;
            best_k      = k;
        }
        return true;
    };
    for (auto k = first; k > 0 && try_split(k - 1); --k)
    {}
    for (auto k = first + 1; k <= registers.size() && try_split(k); ++k)
    {}

    auto&      lanes   = best.lanes;
    const auto shift_x = -best_extent.left;
    const auto shift_y = best.margin - best_extent.drop;
    for (auto& lane : lanes)
    {
        for (auto& t : lane.tiles)
        {
            t = coordinate{t.x + shift_x, t.y - best_extent.drop};
        }
    }

    auto& out = result.layout;
    out.resize({best_extent.right + shift_x + 1, best_extent.bottom - best_extent.drop + 1, lyt.layers()});

    // the contents move down, so starting at the bottom row leaves every target free; ground tiles move before the
    // crossings above them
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
        out.move_object(id, {t.x + shift_x, t.y + shift_y, t.z});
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

    // the remaining primary inputs in the top row and outputs in the bottom row of `lyt` get wires to the edge, which
    // cross the return wires around them
    detail::edge_grid grid{
        .width = static_cast<int32_t>(out.width()),
        .tiles = std::vector<detail::edge_tile>(static_cast<std::size_t>(out.width()) * out.height(),
                                                detail::edge_tile::EMPTY),
    };
    out.foreach_object([&grid, &out](const auto& id) { grid[out.get_tile(id)] = detail::edge_tile::BLOCKED; });
    for (const auto& r : result.registers)
    {
        for (std::size_t j = 0; j < r.return_wire.size(); ++j)
        {
            const auto& t    = r.return_wire[j];
            const auto  from = j == 0 ? r.input_tile : r.return_wire[j - 1];
            const auto  to   = j + 1 == r.return_wire.size() ? r.output_tile : r.return_wire[j + 1];
            if (out.north_east(t) == from && out.south_west(t) == to)
            {
                grid[t] = detail::edge_tile::RISING;
            }
            else if (out.north_west(t) == from && out.south_east(t) == to)
            {
                grid[t] = detail::edge_tile::FALLING;
            }
        }
    }

    // the search window grows with the number of return wires a pin wire crosses, so the wires can take time cubic in
    // the number of registers; a straight walk that searches only where it is blocked would take quadratic time
    const auto extend = [&](const layouts::layout_object_id id, const bool upward)
    {
        const auto start = out.get_tile(id);

        std::optional<std::vector<coordinate>> path{};
        for (int32_t window = 8; !path; window *= 2)
        {
            path = detail::route_to_edge(out, grid, start, upward, window);
            if (!path && std::cmp_greater(window, out.width()))
            {
                throw std::logic_error(fmt::format("the primary {} '{}' has no wire to the edge of the layout",
                                                   upward ? "input" : "output", out.get_name(id)));
            }
        }
        if (path->empty())
        {
            return;
        }
        // a wire on a return wire lies on the crossing layer
        const auto place = [&grid](const coordinate& c)
        { return coordinate{c.x, c.y, grid[c] == detail::edge_tile::EMPTY ? 0 : 1}; };

        auto       clock       = out.get_clock_number(start);
        const auto check_clock = [&](const coordinate& c, const bool towards_start)
        {
            const auto expected =
                static_cast<decltype(clock)>(towards_start ? (clock + 1) % phases : (clock + phases - 1) % phases);
            if (out.get_clock_number(c) != expected)
            {
                throw std::logic_error(fmt::format("the wire of the primary {} '{}' is out of phase at ({},{})",
                                                   upward ? "input" : "output", out.get_name(id), c.x, c.y));
            }
            clock = expected;
        };

        if (upward)
        {
            std::vector<layouts::layout_input_port> sinks{};
            out.foreach_sink(id, [&sinks](const auto& port) { sinks.push_back(port); });

            for (const auto& c : *path)
            {
                check_clock(c, false);
            }
            out.move_object(id, path->back());
            auto previous = id;
            for (auto it = std::next(path->crbegin()); it != path->crend(); ++it)
            {
                previous = out.create_buf(previous, place(*it));
            }
            previous = out.create_buf(previous, start);
            for (const auto& port : sinks)
            {
                out.connect(previous, port);
            }
        }
        else
        {
            const auto driver = out.source({.object = id, .index = 0});
            if (!driver)
            {
                throw std::invalid_argument(fmt::format("the primary output '{}' is not driven", out.get_name(id)));
            }

            for (const auto& c : *path)
            {
                check_clock(c, true);
            }
            out.move_object(id, path->back());
            auto previous = out.create_buf(*driver, start);
            for (auto it = path->cbegin(); it != std::prev(path->cend()); ++it)
            {
                previous = out.create_buf(previous, place(*it));
            }
            out.connect(previous, {.object = id, .index = 0});
        }

        for (const auto& c : *path)
        {
            grid[c] = detail::edge_tile::BLOCKED;
        }
    };

    // crossing a return wire moves a wire towards the middle between the pins of the left and the right return wires,
    // so the pins furthest from that middle route first, and each wire finds room on the side towards which it moves
    const auto in_row = [&](const bool inputs, const int32_t row)
    {
        const auto pin_x = [&](const std::size_t i)
        {
            const auto& r = result.registers[by_input[i]];
            return static_cast<int64_t>(inputs ? r.output_tile.x : r.input_tile.x);
        };
        const auto span  = 2 * static_cast<int64_t>(out.width());
        const auto right = best_k < registers.size() ? pin_x(best_k) : pin_x(best_k - 1) + span;
        const auto left  = best_k > 0 ? pin_x(best_k - 1) : right - span;
        // twice the distance from the middle
        const auto distance = [&](const layouts::layout_object_id id)
        { return std::abs((2 * static_cast<int64_t>(out.get_tile(id).x)) - left - right); };

        std::vector<layouts::layout_object_id> found{};
        const auto                             count = inputs ? out.num_pis() : out.num_pos();
        for (auto i = 0u; i < count; ++i)
        {
            const auto id = inputs ? out.pi_at(i) : out.po_at(i);
            if (out.get_tile(id).y == row)
            {
                found.push_back(id);
            }
        }
        std::ranges::sort(found,
                          [&](const auto& a, const auto& b)
                          {
                              const auto da = distance(a);
                              const auto db = distance(b);
                              return da != db ? da > db : out.get_tile(a).x < out.get_tile(b).x;
                          });
        return found;
    };
    for (const auto& id : in_row(true, shift_y))
    {
        extend(id, true);
    }
    for (const auto& id : in_row(false, shift_y + height - 1))
    {
        extend(id, false);
    }

    return result;
}

}  // namespace fiction::physical_design
