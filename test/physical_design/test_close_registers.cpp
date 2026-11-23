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
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "utils/blueprints/network_blueprints.hpp"
#include "utils/clocked_simulation.hpp"

#include <fiction/layouts/cartesian_layout.hpp>
#include <fiction/layouts/clocking_scheme.hpp>
#include <fiction/layouts/gate_layout.hpp>
#include <fiction/networks/technology_network.hpp>
#include <fiction/physical_design/close_registers.hpp>
#include <fiction/physical_design/hexagonalization.hpp>
#include <fiction/physical_design/orthogonal.hpp>
#include <fiction/synthesis/open_registers.hpp>
#include <fiction/types.hpp>
#include <fiction/verification/design_rule_violations.hpp>

#include <mockturtle/algorithms/simulation_sequential.hpp>
#include <mockturtle/networks/sequential.hpp>
#include <mockturtle/views/names_view.hpp>

#include <cstddef>
#include <cstdint>
#include <random>
#include <ranges>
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

// the flow up to the hexagonal layout: open the loops, place and route, and move all pins to the outer rows
template <typename Ntk>
std::pair<hexagonal_gate_layout, std::vector<synthesis::opened_register>> open_layout(const Ntk& ntk)
{
    const auto opened = synthesis::open_registers<named_technology_network>(ntk);

    hexagonalization_params ps{};
    ps.input_pin_extension  = hexagonalization_params::io_pin_extension_mode::EXTEND;
    ps.output_pin_extension = hexagonalization_params::io_pin_extension_mode::EXTEND;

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

}  // namespace

TEST_CASE("Closing registers routes a return wire for each register", "[close-registers]")
{
    // q' = load ? in : q, out = q, reset value 1
    const auto source = blueprints::delay_line_memory_network<mockturtle::sequential<technology_network>>();

    auto [open, registers] = open_layout(source);
    REQUIRE(registers.size() == 1u);

    // with four phases, the loop length is always a multiple of the period; with three, the return wire has to be
    // extended for some distances
    const auto phases = GENERATE(clocking::num_clks::FOUR, clocking::num_clks::THREE);
    open.replace_clocking_scheme(clocking::row(phases));

    // the distance to the layout changes the rows the return wire spans, and with them the parity of its length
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
        const auto& r = closed.registers[0];

        CHECK(r.name == registers[0].pi_name);
        CHECK(r.info.init == mockturtle::register_init::one);
        CHECK(r.loop_length % lyt.num_clocks() == 0u);

        // walking back from the register output through the return wire reaches the register input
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
    SECTION("all connections are adjacent and clocked")
    {
        CHECK(drvs(lyt) == 0u);
    }
    SECTION("the layout computes the sequential function")
    {
        REQUIRE(closed.registers.size() == 1u);
        const auto& r      = closed.registers[0];
        const auto  values = r.loop_length / lyt.num_clocks();

        const auto entry = lyt.find_object(r.output_tile);
        REQUIRE(entry.has_value());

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

        // the loop holds several values at once, so the layout runs `values` independent streams, each starting from
        // the reset value; wave w belongs to stream w % values, cycle w / values
        constexpr uint32_t cycles = 6;
        // NOLINTNEXTLINE(cert-msc32-c,cert-msc51-cpp,bugprone-random-generator-seed): reproducible stimulus.
        std::mt19937 rng{42};

        std::vector<std::vector<bool>> waves(static_cast<std::size_t>(values) * cycles,
                                             std::vector<bool>(lyt.num_pis()));
        for (auto& wave : waves)
        {
            for (auto&& bit : wave)
            {
                bit = (rng() & 1u) != 0u;
            }
        }

        const test::loop_entry loop{
            .object = *entry,  // NOLINT(bugprone-unchecked-optional-access): REQUIRE checks presence.
            .init   = r.info.init == mockturtle::register_init::one,
            .values = static_cast<uint32_t>(values),
        };
        const auto simulated = test::simulate_clocked(lyt, waves, {loop});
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
    SECTION("nested return wires differ in length")
    {
        // a two-stage shift register: both loops nest, so the outer one is longer
        mockturtle::names_view<mockturtle::sequential<technology_network>> shift{};

        const auto a  = shift.create_pi("a");
        const auto r0 = shift.create_ro();
        shift.set_name(r0, "r0");
        const auto r1 = shift.create_ro();
        shift.set_name(r1, "r1");
        shift.create_po(r1, "out");
        shift.create_ri(a);
        shift.create_ri(r0);

        const auto [shift_layout, shift_registers] = open_layout(shift);
        REQUIRE(shift_registers.size() == 2u);

        CHECK_THROWS_WITH(close_registers(shift_layout, shift_registers),
                          Catch::Matchers::ContainsSubstring("differ in length"));
    }
    SECTION("the layout is not row-clocked")
    {
        open.replace_clocking_scheme(clocking::columnar());
        CHECK_THROWS_AS(close_registers(open, registers), std::invalid_argument);
    }
}
