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
 * @brief Tests for `fiction/physical_design/close_registers.hpp`.
 * @author Jan Hampe (janhampe)
 */

#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "utils/blueprints/network_blueprints.hpp"
#include "utils/clocked_simulation.hpp"

#include <fiction/layouts/arrangement.hpp>
#include <fiction/layouts/cartesian_layout.hpp>
#include <fiction/layouts/clocking_scheme.hpp>
#include <fiction/layouts/gate_layout.hpp>
#include <fiction/layouts/hexagonal_layout.hpp>
#include <fiction/layouts/io/read_fgl_layout.hpp>
#include <fiction/layouts/layout_base.hpp>
#include <fiction/networks/technology_network.hpp>
#include <fiction/physical_design/close_registers.hpp>
#include <fiction/physical_design/graph_oriented_layout_design.hpp>
#include <fiction/physical_design/hexagonalization.hpp>
#include <fiction/physical_design/orthogonal.hpp>
#include <fiction/synthesis/open_registers.hpp>
#include <fiction/types.hpp>
#include <fiction/verification/critical_path_length_and_throughput.hpp>
#include <fiction/verification/design_rule_violations.hpp>

#include <fmt/format.h>
#include <mockturtle/algorithms/simulation_sequential.hpp>
#include <mockturtle/networks/sequential.hpp>
#include <mockturtle/traits.hpp>
#include <mockturtle/views/names_view.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <random>
#include <ranges>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace fiction;
using namespace fiction::layouts;
using namespace fiction::networks;
using namespace fiction::physical_design;

namespace
{

// the placement and routing algorithm of `open_layout`
enum class placer : std::uint8_t
{
    ORTHOGONAL,
    GOLD,
};

// the flow up to the hexagonal layout: open the loops, place and route, and move all pins to the outer rows
template <typename Ntk>
std::pair<hexagonal_gate_layout, std::vector<synthesis::opened_register>>
open_layout(const Ntk& ntk, const placer algorithm = placer::ORTHOGONAL)
{
    const auto opened = synthesis::open_registers<named_technology_network>(ntk);

    hexagonalization_params ps{};
    ps.input_pin_extension  = hexagonalization_params::io_pin_extension_mode::EXTEND;
    ps.output_pin_extension = hexagonalization_params::io_pin_extension_mode::EXTEND;

    if (algorithm == placer::GOLD)
    {
        graph_oriented_layout_design_params gps{};
        gps.mode          = graph_oriented_layout_design_params::effort_mode::HIGH_EFFICIENCY;
        const auto placed = graph_oriented_layout_design(opened.network, gps);
        REQUIRE(placed.has_value());
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): REQUIRE checks presence.
        return {hexagonalization(*placed, ps), opened.registers};
    }

    return {hexagonalization(orthogonal<cartesian_layout>(opened.network), ps), opened.registers};
}

uint64_t drvs(const hexagonal_gate_layout& lyt)
{
    std::ostringstream                  report{};
    verification::gate_level_drv_params ps{};
    ps.out = &report;
    verification::gate_level_drv_stats st{};
    verification::gate_level_drvs(lyt, ps, &st);

    return st.drvs;
}

uint64_t drv_warnings(const hexagonal_gate_layout& lyt)
{
    std::ostringstream                  report{};
    verification::gate_level_drv_params ps{};
    ps.out = &report;
    verification::gate_level_drv_stats st{};
    verification::gate_level_drvs(lyt, ps, &st);

    return st.warnings;
}

// both wires of every crossing on a return wire run straight through it along opposite diagonals
void check_return_wire_crossings(const closed_layout& closed)
{
    using coordinate = layout_base::coordinate;

    const auto&          lyt = closed.layout;
    std::set<coordinate> return_wires{};
    for (const auto& r : closed.registers)
    {
        return_wires.insert(r.return_wire.cbegin(), r.return_wire.cend());
    }

    // the tiles before and after a wire, without layers
    const auto ends = [&lyt](const layout_object_id id)
    {
        const auto src = lyt.source({.object = id, .index = 0});
        REQUIRE(src.has_value());
        std::vector<layout_input_port> sinks{};
        lyt.foreach_sink(id, [&sinks](const auto& port) { sinks.push_back(port); });
        REQUIRE(sinks.size() == 1u);
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): REQUIRE checks presence.
        const auto from = lyt.get_tile(*src);
        const auto to   = lyt.get_tile(sinks[0].object);
        return std::pair{coordinate{from.x, from.y}, coordinate{to.x, to.y}};
    };

    lyt.foreach_object(
        [&](const auto& id)
        {
            const auto t = lyt.get_tile(id);
            if (t.z == 0 || !return_wires.contains(coordinate{t.x, t.y}))
            {
                return;
            }
            CAPTURE(t.x, t.y);
            const auto ground = lyt.find_object({t.x, t.y, 0});
            REQUIRE(ground.has_value());
            REQUIRE(lyt.is_wire(id));
            REQUIRE(lyt.is_wire(*ground));  // NOLINT(bugprone-unchecked-optional-access): REQUIRE checks presence.

            const coordinate c{t.x, t.y};
            const auto       falling  = std::pair{lyt.north_west(c), lyt.south_east(c)};
            const auto       rising   = std::pair{lyt.north_east(c), lyt.south_west(c)};
            const auto       straight = [&](const std::pair<coordinate, coordinate>& e, const auto& diagonal)
            { return e.first == diagonal.first && e.second == diagonal.second; };

            const auto upper = ends(id);
            const auto lower = ends(*ground);  // NOLINT(bugprone-unchecked-optional-access): REQUIRE checks presence.
            CHECK(((straight(upper, falling) && straight(lower, rising)) ||
                   (straight(upper, rising) && straight(lower, falling))));
        });
}

// every primary input lies in the top row and every primary output in the bottom row
void check_pins_at_edge(const hexagonal_gate_layout& lyt)
{
    lyt.foreach_pi(
        [&lyt](const auto& id)
        {
            CAPTURE(lyt.get_name(id));
            CHECK(lyt.get_tile(id).y == 0);
        });
    lyt.foreach_po(
        [&lyt](const auto& id)
        {
            CAPTURE(lyt.get_name(id));
            CHECK(lyt.get_tile(id).y == static_cast<int32_t>(lyt.height()) - 1);
        });
}

// a shift register a -> r0 -> ... -> r<stages - 1> -> out, whose return wires nest
mockturtle::names_view<mockturtle::sequential<technology_network>> shift_register(const uint32_t stages)
{
    mockturtle::names_view<mockturtle::sequential<technology_network>> ntk{};

    const auto a = ntk.create_pi("a");

    std::vector<mockturtle::signal<technology_network>> outputs{};
    for (auto i = 0u; i < stages; ++i)
    {
        outputs.push_back(ntk.create_ro());
        ntk.set_name(outputs.back(), fmt::format("r{}", i));
    }
    ntk.create_po(outputs.back(), "out");

    ntk.create_ri(a);
    for (auto i = 1u; i < stages; ++i)
    {
        ntk.create_ri(outputs[i - 1]);
    }

    return ntk;
}

// a word of delay-line cells: q<i>' = load ? in<i> : q<i>, out<i> = q<i>
mockturtle::names_view<mockturtle::sequential<technology_network>> delay_line_word(const uint32_t bits)
{
    mockturtle::names_view<mockturtle::sequential<technology_network>> ntk{};

    const auto                                          load = ntk.create_pi("load");
    std::vector<mockturtle::signal<technology_network>> inputs{};
    inputs.reserve(bits);
    for (auto i = 0u; i < bits; ++i)
    {
        inputs.push_back(ntk.create_pi(fmt::format("in{}", i)));
    }

    std::vector<mockturtle::signal<technology_network>> outputs{};
    for (auto i = 0u; i < bits; ++i)
    {
        outputs.push_back(ntk.create_ro());
        ntk.set_name(outputs.back(), fmt::format("q{}", i));
    }
    for (auto i = 0u; i < bits; ++i)
    {
        ntk.create_po(outputs[i], fmt::format("out{}", i));
    }

    for (auto i = 0u; i < bits; ++i)
    {
        ntk.create_ri(ntk.create_or(ntk.create_and(load, inputs[i]), ntk.create_and(ntk.create_not(load), outputs[i])));
    }

    return ntk;
}

// adds `columns` empty columns on the left of the layout
void move_right(hexagonal_gate_layout& lyt, const int32_t columns)
{
    lyt.resize({static_cast<int32_t>(lyt.width()) + columns, static_cast<int32_t>(lyt.height()),
                static_cast<int32_t>(lyt.layers())});

    // starting at the rightmost column leaves every target free; ground tiles move before the crossings above them
    std::vector<layout_object_id> objects{};
    lyt.foreach_object([&objects](const auto& id) { objects.push_back(id); });
    std::ranges::sort(objects,
                      [&lyt](const auto& a, const auto& b)
                      {
                          const auto ta = lyt.get_tile(a);
                          const auto tb = lyt.get_tile(b);
                          return ta.x != tb.x ? ta.x > tb.x : ta.z < tb.z;
                      });
    for (const auto& id : objects)
    {
        const auto t = lyt.get_tile(id);
        lyt.move_object(id, {t.x + columns, t.y, t.z});
    }
}

// walking back from each register output through its return wire reaches the register input
void check_return_wires(const closed_layout& closed)
{
    const auto& lyt = closed.layout;

    // no two unused rows lie above the highest return wire
    auto top = static_cast<int32_t>(lyt.height());
    for (const auto& r : closed.registers)
    {
        for (const auto& t : r.return_wire)
        {
            top = std::min(top, static_cast<int32_t>(t.y));
        }
    }
    CHECK(top <= 1);

    for (const auto& r : closed.registers)
    {
        CAPTURE(r.name);
        CHECK(r.loop_length % lyt.num_clocks() == 0u);

        const auto output = lyt.find_object(r.output_tile);
        REQUIRE(output.has_value());
        auto current = *output;  // NOLINT(bugprone-unchecked-optional-access): REQUIRE checks presence.
        for (const auto& t : std::views::reverse(r.return_wire))
        {
            const auto src = lyt.source({.object = current, .index = 0});
            REQUIRE(src.has_value());
            current = *src;  // NOLINT(bugprone-unchecked-optional-access): REQUIRE checks presence.
            CHECK(lyt.get_tile(current) == t);
            CHECK(lyt.is_wire(current));
        }
        const auto src = lyt.source({.object = current, .index = 0});
        REQUIRE(src.has_value());
        const auto input = *src;  // NOLINT(bugprone-unchecked-optional-access): REQUIRE checks presence.
        CHECK(lyt.get_tile(input) == r.input_tile);
    }
}

// the layout computes the sequential function of `source`; all loops hold the same number of values, so the layout
// runs that many independent streams, each starting from the reset values, and wave w belongs to stream w % values,
// cycle w / values
template <typename Ntk>
void check_sequential_function(const Ntk& source, const closed_layout& closed)
{
    const auto& lyt = closed.layout;

    REQUIRE(!closed.registers.empty());
    const auto values = closed.registers[0].loop_length / lyt.num_clocks();
    CHECK(verification::critical_path_length_and_throughput(lyt, closed.registers).throughput == values);

    std::vector<test::loop_entry> loops{};
    for (const auto& r : closed.registers)
    {
        REQUIRE(r.loop_length == closed.registers[0].loop_length);

        // the primary inputs start in the top row, so the initial value starts as many tiles before the output tile
        const auto lead = static_cast<std::size_t>(r.output_tile.y);
        REQUIRE(lead > 0u);
        REQUIRE(lead <= r.return_wire.size());
        const auto entry = lyt.find_object(r.return_wire[r.return_wire.size() - lead]);
        REQUIRE(entry.has_value());
        loops.push_back({
            .object = *entry,  // NOLINT(bugprone-unchecked-optional-access): REQUIRE checks presence.
            .init   = r.info.init == mockturtle::register_init::one,
            .values = static_cast<uint32_t>(values),
        });
    }

    // the layout's primary inputs in the order of the network's
    std::vector<uint32_t> network_index(lyt.num_pis());
    for (auto i = 0u; i < lyt.num_pis(); ++i)
    {
        const auto name = lyt.get_name(lyt.pi_at(i));
        source.foreach_pi(
            [&source, &network_index, &name, i](const auto& pi, const auto j)
            {
                if (source.get_name(source.make_signal(pi)) == name)
                {
                    network_index[i] = j;
                }
            });
    }

    constexpr uint32_t cycles = 6;
    // NOLINTNEXTLINE(cert-msc32-c,cert-msc51-cpp,bugprone-random-generator-seed): reproducible stimulus.
    std::mt19937 rng{42};

    std::vector<std::vector<bool>> waves(static_cast<std::size_t>(values) * cycles, std::vector<bool>(lyt.num_pis()));
    for (auto& wave : waves)
    {
        for (auto&& bit : wave)
        {
            bit = (rng() & 1u) != 0u;
        }
    }

    const auto simulated = test::simulate_clocked(lyt, waves, loops);
    CHECK(simulated.desynchronized == 0u);

    for (auto stream = 0u; stream < values; ++stream)
    {
        std::vector<std::vector<bool>> stimulus(cycles, std::vector<bool>(source.num_pis()));
        for (auto c = 0u; c < cycles; ++c)
        {
            for (auto i = 0u; i < lyt.num_pis(); ++i)
            {
                stimulus[c][network_index[i]] = waves[(c * values) + stream][i];
            }
        }

        const auto expected =
            mockturtle::simulate_sequential<bool>(source, cycles, mockturtle::stimulus_simulator{stimulus}).outputs;

        for (auto c = 0u; c < cycles; ++c)
        {
            CHECK(simulated.outputs[(c * values) + stream] == expected[c]);
        }
    }
}

}  // namespace

TEST_CASE("Closing registers routes a return wire for each register", "[close-registers]")
{
    // q' = load ? in : q, out = q, reset value 1
    const auto source = blueprints::delay_line_memory_network<mockturtle::sequential<technology_network>>();

    auto [open, registers] = open_layout(source);
    REQUIRE(registers.size() == 1u);

    // the loop length has to become a multiple of the period, which takes different detours for different distances
    const auto phases = GENERATE(clocking::num_clks::FOUR, clocking::num_clks::THREE);
    open.replace_clocking_scheme(clocking::row(phases));

    // the distance to the layout changes the length of the return wire
    close_registers_params ps{};
    ps.gap = GENERATE(0u, 1u, 2u, 3u);
    CAPTURE(ps.gap, static_cast<int>(phases));

    const auto  closed = close_registers(open, registers, ps);
    const auto& lyt    = closed.layout;

    SECTION("the register pins are gone")
    {
        CHECK(lyt.num_pis() == 2u);
        CHECK(lyt.num_pos() == 1u);
        for (auto i = 0u; i < lyt.num_pis(); ++i)
        {
            CHECK(lyt.get_name(lyt.pi_at(i)) != registers[0].pi_name);
        }
        CHECK(lyt.get_name(lyt.po_at(0)) != registers[0].po_name);
    }
    SECTION("the return wire closes the loop")
    {
        REQUIRE(closed.registers.size() == 1u);
        CHECK(closed.registers[0].name == registers[0].pi_name);
        CHECK(closed.registers[0].info.init == mockturtle::register_init::one);
        check_return_wires(closed);
        check_pins_at_edge(closed.layout);
    }
    SECTION("all connections are adjacent and clocked")
    {
        CHECK(drvs(lyt) == 0u);
    }
    SECTION("the layout computes the sequential function")
    {
        check_sequential_function(source, closed);
    }
}

TEST_CASE("Closing registers pads nested return wires to equal loop lengths", "[close-registers]")
{
    // the return wires of a shift register nest, so the inner ones need detours or meanders
    const auto stages = GENERATE(2u, 3u);
    const auto source = shift_register(stages);

    auto [open, registers] = open_layout(source);
    REQUIRE(registers.size() == stages);

    const auto phases = GENERATE(clocking::num_clks::FOUR, clocking::num_clks::THREE);
    open.replace_clocking_scheme(clocking::row(phases));

    close_registers_params ps{};
    ps.gap     = GENERATE(0u, 1u, 2u, 3u);
    ps.spacing = GENERATE(1u, 3u);
    CAPTURE(stages, ps.gap, ps.spacing, static_cast<int>(phases));

    const auto  closed = close_registers(open, registers, ps);
    const auto& lyt    = closed.layout;

    REQUIRE(closed.registers.size() == stages);
    for (const auto& r : closed.registers)
    {
        CHECK(r.loop_length == closed.registers[0].loop_length);
    }

    CHECK(lyt.num_pis() == 1u);
    CHECK(lyt.num_pos() == 1u);
    check_return_wires(closed);
    check_pins_at_edge(closed.layout);
    CHECK(drvs(lyt) == 0u);
    check_sequential_function(source, closed);
}

TEST_CASE("Closing registers routes the return wire around the side nearer to the register pins", "[close-registers]")
{
    // q' = load ? in : q, out = q; orthogonal places the register pins at the left edge, gold at the right edge
    const auto source = blueprints::delay_line_memory_network<mockturtle::sequential<technology_network>>();

    const auto algorithm = GENERATE(placer::ORTHOGONAL, placer::GOLD);
    CAPTURE(static_cast<int>(algorithm));

    const auto [open, registers] = open_layout(source, algorithm);
    const auto  closed           = close_registers(open, registers);
    const auto& lyt              = closed.layout;

    REQUIRE(closed.registers.size() == 1u);
    const auto& r = closed.registers[0];

    // the wire leaves and enters diagonally towards its side, so it never passes the pins on the other side
    for (const auto& t : r.return_wire)
    {
        CAPTURE(t.x, t.y);
        if (algorithm == placer::ORTHOGONAL)
        {
            CHECK(t.x <= std::max(r.input_tile.x, r.output_tile.x));
        }
        else
        {
            CHECK(t.x >= std::min(r.input_tile.x, r.output_tile.x));
        }
    }

    check_return_wires(closed);
    check_pins_at_edge(closed.layout);
    CHECK(drvs(lyt) == 0u);
    check_sequential_function(source, closed);
}

TEST_CASE("Closing registers finds the split with the shortest loops", "[close-registers]")
{
    // expected: the best of all splits; the cases cover walks down and up, and a tie that the area decides
    using sequential_network = mockturtle::names_view<mockturtle::sequential<technology_network>>;
    const auto [name, source, columns, area, loop_length] =
        GENERATE(table<std::string, sequential_network, int32_t, uint64_t, uint32_t>({
            {"1-bit word", delay_line_word(1), 0, 5 * 18, 32},
            {"3-stage shift register", shift_register(3), 0, 15 * 17, 40},
            {"4-stage shift register moved right", shift_register(4), 6, 22 * 21, 52},
            {"5-stage shift register moved right", shift_register(5), 13, 34 * 26, 72},
            {"9-stage shift register", shift_register(9), 0, 41 * 42, 108},
            {"16-stage shift register", shift_register(16), 0, 66 * 70, 176},
            {"7-bit word moved right", delay_line_word(7), 14, 52 * 122, 256},
        }));
    CAPTURE(name);

    auto [open, registers] = open_layout(source);
    move_right(open, columns);
    const auto closed = close_registers(open, registers);

    CHECK(closed.layout.area() == area);
    for (const auto& r : closed.registers)
    {
        CHECK(r.loop_length == loop_length);
    }
    check_return_wires(closed);
    check_pins_at_edge(closed.layout);
    CHECK(drvs(closed.layout) == 0u);
}

TEST_CASE("Closing registers runs return wires straight along a row", "[close-registers]")
{
    // no other wire is in the way on the left side, so the only sideways steps that change the row enter or leave the
    // straight parts or are detours, which pad the loop by less than a period
    const auto source = shift_register(1);

    const auto gap = GENERATE(4u, 5u, 6u, 7u);
    CAPTURE(gap);

    auto [open, registers] = open_layout(source);
    move_right(open, 1);
    const auto  closed = close_registers(open, registers, {.gap = gap});
    const auto& lyt    = closed.layout;

    REQUIRE(closed.registers.size() == 1u);
    const auto& wire = closed.registers[0].return_wire;

    uint32_t level = 0;
    for (std::size_t i = 1; i < wire.size(); ++i)
    {
        level += static_cast<uint32_t>(wire[i].y == wire[i - 1].y);
    }
    // two straight parts of at least `gap` steps, minus up to three detours
    CHECK(level + 3u >= 2u * gap);

    check_return_wires(closed);
    check_pins_at_edge(lyt);
    CHECK(drvs(lyt) == 0u);
    check_sequential_function(source, closed);
}

TEST_CASE("Closing registers lengthens return wires without a straight part", "[close-registers]")
{
    // the pins are next to the rising wire, which leaves no room for a straight part or detours
    const auto height = GENERATE(3, 4, 5, 6);
    CAPTURE(height);

    hexagonal_gate_layout open{arrangement::EVEN_ROW, {1, height}, clocking::row()};
    auto                  signal = open.create_pi("r", {0, 0});
    for (int32_t y = 1; y < height - 1; ++y)
    {
        signal = open.create_buf(signal, {0, y});
    }
    open.create_po(signal, "r_next", {0, height - 1});

    const auto closed = close_registers(open, {{.pi_name = "r", .po_name = "r_next", .info = {}}});

    // the return wire is at least two tiles longer than the straight wire, and the loop fills whole clock cycles
    const auto shortest = static_cast<uint32_t>((2 * height) + 2);
    CHECK(closed.registers[0].loop_length == ((shortest + 3u) / 4u) * 4u);
    check_return_wires(closed);
}

TEST_CASE("Closing registers extends the primary inputs and outputs to the edge", "[close-registers]")
{
    // the return wires enclose primary inputs and outputs, whose wires cross them
    using sequential_network           = mockturtle::names_view<mockturtle::sequential<technology_network>>;
    const auto [name, source, columns] = GENERATE(table<std::string, sequential_network, int32_t>({
        {"2-bit word", delay_line_word(2), 0},
        {"7-bit word moved right", delay_line_word(7), 14},
        {"9-stage shift register", shift_register(9), 0},
    }));
    CAPTURE(name);

    auto [open, registers] = open_layout(source);
    move_right(open, columns);
    const auto  closed = close_registers(open, registers);
    const auto& lyt    = closed.layout;

    CHECK(lyt.num_pis() == source.num_pis());
    CHECK(lyt.num_pos() == source.num_pos());
    check_pins_at_edge(lyt);
    check_return_wires(closed);
    check_return_wire_crossings(closed);
    CHECK(drvs(lyt) == 0u);
    CHECK(drv_warnings(lyt) == 0u);
    check_sequential_function(source, closed);
}

TEST_CASE("Closing registers extends neighboring pins under one return wire to the edge", "[close-registers]")
{
    // the 2-bit word placed by gold: both primary outputs lie under one return wire, next to its rising part
    const auto open = layouts::io::read_fgl_layout<hexagonal_layout>(
        fmt::format("{}/resources/close_registers/delay_line_word_gold.fgl", TEST_PATH));
    const std::vector<synthesis::opened_register> registers{
        {.pi_name = "register0", .po_name = "register0_next", .info = {}},
        {.pi_name = "register1", .po_name = "register1_next", .info = {}},
    };

    const auto  closed = close_registers(open, registers);
    const auto& lyt    = closed.layout;

    CHECK(lyt.num_pis() == 3u);
    CHECK(lyt.num_pos() == 2u);
    check_pins_at_edge(lyt);
    check_return_wires(closed);
    check_return_wire_crossings(closed);
    CHECK(drvs(lyt) == 0u);
    CHECK(drv_warnings(lyt) == 0u);
}

TEST_CASE("Closing registers without registers copies the layout", "[close-registers]")
{
    const auto source = blueprints::mux21_network<technology_network>();

    const auto [open, registers] = open_layout(source);
    REQUIRE(registers.empty());

    const auto closed = close_registers(open, registers);

    CHECK(closed.registers.empty());
    CHECK(closed.layout.width() == open.width());
    CHECK(closed.layout.height() == open.height());
    CHECK(closed.layout.size() == open.size());
}

TEST_CASE("Closing registers rejects unsuitable layouts", "[close-registers]")
{
    const auto source = blueprints::delay_line_memory_network<mockturtle::sequential<technology_network>>();

    auto [open, registers] = open_layout(source);

    SECTION("a register pin is missing")
    {
        registers[0].po_name = "missing";
        CHECK_THROWS_AS(close_registers(open, registers), std::invalid_argument);
    }
    SECTION("the layout is not row-clocked")
    {
        open.replace_clocking_scheme(clocking::columnar());
        CHECK_THROWS_AS(close_registers(open, registers), std::invalid_argument);
    }
    SECTION("return wires without spacing would share tiles")
    {
        close_registers_params ps{};
        ps.spacing = 0;
        CHECK_THROWS_AS(close_registers(open, registers, ps), std::invalid_argument);
    }
}
