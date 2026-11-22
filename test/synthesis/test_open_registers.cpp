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
 * @brief Tests for `fiction/synthesis/open_registers.hpp`.
 * @author Jan Hampe (janhampe)
 */

#include <catch2/catch_test_macros.hpp>

#include "utils/blueprints/network_blueprints.hpp"

#include <fiction/networks/technology_network.hpp>
#include <fiction/synthesis/open_registers.hpp>
#include <fiction/types.hpp>

#include <kitty/constructors.hpp>
#include <kitty/dynamic_truth_table.hpp>
#include <kitty/operators.hpp>
#include <mockturtle/algorithms/simulation.hpp>
#include <mockturtle/networks/aig.hpp>
#include <mockturtle/networks/sequential.hpp>
#include <mockturtle/views/names_view.hpp>

#include <cstdint>
#include <stdexcept>
#include <vector>

using namespace fiction;
using namespace fiction::networks;
using namespace fiction::synthesis;

using seq_tec = mockturtle::names_view<mockturtle::sequential<technology_network>>;

TEST_CASE("Opening registers turns each register into a primary input and output", "[open-registers]")
{
    // q' = load ? in : q, out = q, reset value 1
    const auto source = blueprints::delay_line_memory_network<mockturtle::sequential<technology_network>>();

    const auto  opened = open_registers<named_technology_network>(source);
    const auto& ntk    = opened.network;

    REQUIRE(ntk.num_pis() == 3u);
    REQUIRE(ntk.num_pos() == 2u);

    CHECK(ntk.get_name(ntk.make_signal(ntk.pi_at(0))) == "load");
    CHECK(ntk.get_name(ntk.make_signal(ntk.pi_at(1))) == "in");
    CHECK(ntk.get_name(ntk.make_signal(ntk.pi_at(2))) == "q");
    CHECK(ntk.get_output_name(0) == "out");
    CHECK(ntk.get_output_name(1) == "q_next");

    REQUIRE(opened.registers.size() == 1u);
    CHECK(opened.registers[0].pi_name == "q");
    CHECK(opened.registers[0].po_name == "q_next");
    CHECK(opened.registers[0].info.init == mockturtle::register_init::one);

    // the register output is the last input, the register input the last output
    std::vector<kitty::dynamic_truth_table> vars(3u, kitty::dynamic_truth_table{3u});
    for (uint8_t i = 0u; i < 3u; ++i)
    {
        kitty::create_nth_var(vars[i], i);
    }
    const auto& load = vars[0];
    const auto& in   = vars[1];
    const auto& q    = vars[2];

    const auto outputs = mockturtle::simulate<kitty::dynamic_truth_table>(
        ntk, mockturtle::default_simulator<kitty::dynamic_truth_table>{3u});

    REQUIRE(outputs.size() == 2u);
    CHECK(outputs[0] == q);
    CHECK(outputs[1] == ((load & in) | (~load & q)));
}

TEST_CASE("Opening registers names unnamed registers", "[open-registers]")
{
    mockturtle::sequential<technology_network> source{};

    const auto a = source.create_pi();
    const auto r = source.create_ro();
    source.create_po(r);
    source.create_ri(source.create_xor(a, r));

    const auto  opened = open_registers<named_technology_network>(source);
    const auto& ntk    = opened.network;

    REQUIRE(ntk.num_pis() == 2u);
    REQUIRE(ntk.num_pos() == 2u);
    CHECK(ntk.get_name(ntk.make_signal(ntk.pi_at(1))) == "register0");
    CHECK(ntk.get_output_name(1) == "register0_next");

    REQUIRE(opened.registers.size() == 1u);
    CHECK(opened.registers[0].pi_name == "register0");
    CHECK(opened.registers[0].po_name == "register0_next");
}

TEST_CASE("Opening registers leaves combinational networks unchanged", "[open-registers]")
{
    const auto source = blueprints::maj1_network<mockturtle::names_view<mockturtle::aig_network>>();

    const auto opened = open_registers<named_technology_network>(source);

    CHECK(opened.registers.empty());
    CHECK(opened.network.num_pis() == source.num_pis());
    CHECK(opened.network.num_pos() == source.num_pos());
    CHECK(opened.network.get_output_name(0) == source.get_output_name(0));

    const mockturtle::default_simulator<kitty::dynamic_truth_table> sim{source.num_pis()};
    CHECK(mockturtle::simulate<kitty::dynamic_truth_table>(opened.network, sim) ==
          mockturtle::simulate<kitty::dynamic_truth_table>(source, sim));
}

TEST_CASE("Opening registers rejects names that would break the pairing", "[open-registers]")
{
    SECTION("register output named like a primary input")
    {
        seq_tec    source{};
        const auto a = source.create_pi("q");
        const auto r = source.create_ro();
        source.set_name(r, "q");
        source.create_po(a, "out");
        source.create_ri(r);

        CHECK_THROWS_AS(open_registers<named_technology_network>(source), std::invalid_argument);
    }
    SECTION("derived register input name taken by a primary output")
    {
        seq_tec    source{};
        const auto a = source.create_pi("a");
        const auto r = source.create_ro();
        source.set_name(r, "q");
        source.create_po(a, "q_next");
        source.create_ri(r);

        CHECK_THROWS_AS(open_registers<named_technology_network>(source), std::invalid_argument);
    }
}
