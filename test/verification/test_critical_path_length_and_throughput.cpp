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
 * @brief Tests for `fiction/verification/critical_path_length_and_throughput.hpp`.
 * @author Marcel Walter (marcelwa)
 */

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "utils/blueprints/layout_blueprints.hpp"

#include <fiction/layouts/cartesian_layout.hpp>
#include <fiction/layouts/clocking_scheme.hpp>
#include <fiction/layouts/gate_layout.hpp>
#include <fiction/layouts/layout_base.hpp>
#include <fiction/verification/critical_path_length_and_throughput.hpp>

#include <cstdint>
#include <stdexcept>
#include <vector>

using namespace fiction;
using namespace fiction::layouts;
using namespace fiction::verification;

/**
 * @brief Checks physical path length and throughput against declared expectations.
 * @tparam Lyt Gate layout type.
 * @param lyt Layout to analyze.
 * @param length Expected longest path in objects.
 * @param throughput Expected throughput denominator.
 */
template <typename Lyt>
void check(const Lyt& lyt, const uint64_t length, const uint64_t throughput)
{
    const auto result = critical_path_length_and_throughput(lyt);
    CHECK(result.critical_path_length == length);
    CHECK(result.throughput == throughput);
}

TEST_CASE("Balanced layout", "[throughput]")
{
    SECTION("AND-OR")
    {
        check(blueprints::and_or_gate_layout<cartesian_gate_layout>(), 3, 1);
    }
    SECTION("XOR-MAJ")
    {
        check(blueprints::xor_maj_gate_layout<cartesian_gate_layout>(), 3, 1);
    }
    SECTION("OR-NOT")
    {
        check(blueprints::or_not_gate_layout<cartesian_gate_layout>(), 4, 1);
    }
    SECTION("Fanout")
    {
        check(blueprints::fanout_layout<cartesian_gate_layout>(), 5, 1);
    }
    SECTION("Crossing")
    {
        check(blueprints::crossing_layout<cartesian_gate_layout>(), 4, 1);
    }
    SECTION("Synchronization elements")
    {
        check(blueprints::se_gate_layout<cartesian_gate_layout>(), 4, 1);
    }
}

TEST_CASE("Unbalanced layout", "[throughput]")
{
    check(blueprints::unbalanced_and_layout<cartesian_gate_layout>(), 6, 2);
}

TEST_CASE("Timing uses assigned clock numbers at path sources", "[throughput][placed-objects]")
{
    cartesian_gate_layout lyt{{4, 2}, clocking::twoddwave()};
    const auto            late  = lyt.create_pi("late", {0, 0});
    const auto            early = lyt.create_pi("early", {0, 1});
    const auto            wire  = lyt.create_buf(late, {1, 0});
    const auto            gate  = lyt.create_and(wire, early, {2, 0});
    lyt.create_po(gate, "out", {3, 0});
    lyt.assign_clock_number({0, 0}, 3);
    lyt.assign_clock_number({0, 1}, 0);
    lyt.assign_clock_number({1, 0}, 0);

    check(lyt, 4, 2);
}

TEST_CASE("Timing counts declared wire paths independently of placement", "[throughput][placed-objects]")
{
    gate_layout<cartesian_layout> lyt{{1, 1}};
    const auto                    pi   = lyt.create_pi("a", {10, 0});
    auto                          path = pi;
    for (int64_t x = 11; x < 15; ++x)
    {
        path = lyt.create_buf(path, {x, 0});
    }
    const auto gate = lyt.create_and(pi, path, {15, 0});
    lyt.create_po(gate, "result", {16, 0});
    const auto result = critical_path_length_and_throughput(lyt);
    CHECK(result.critical_path_length == 7);
    CHECK(result.throughput == 2);
}

TEST_CASE("Timing rejects required holes and cycles without rejecting dangling objects", "[throughput][placed-objects]")
{
    gate_layout<cartesian_layout> lyt{{1, 4}};
    const auto                    pi       = lyt.create_pi("a", {0, 0});
    const auto                    wire     = lyt.create_buf(pi, {0, 1});
    const auto                    po       = lyt.create_po(wire, "result", {0, 2});
    const auto                    dangling = lyt.create_buf({0, 3});
    lyt.connect(dangling, {dangling, 0});
    const auto result = critical_path_length_and_throughput(lyt);
    CHECK(result.critical_path_length == 3);
    CHECK(result.throughput == 1);
    lyt.disconnect({wire, 0});
    CHECK_THROWS_AS(critical_path_length_and_throughput(lyt), std::invalid_argument);
    lyt.connect(po, {wire, 0});
    CHECK_THROWS_AS(critical_path_length_and_throughput(lyt), std::invalid_argument);
}

/**
 * @brief A register for the analysis of layouts with feedback loops.
 */
struct test_register
{
    /** @brief Tile where the register's value enters the logic. */
    layout_base::coordinate output_tile;
    /** @brief Number of tiles in the loop. */
    uint32_t loop_length{0};
};

/**
 * @brief Appends wires in one row.
 * @param lyt Layout to extend.
 * @param signal Driver of the first wire.
 * @param start Tile of the first wire.
 * @param count Number of wires.
 * @return The last wire.
 */
layout_object_id append_wires(gate_layout<cartesian_layout>& lyt, layout_object_id signal,
                              const layout_base::coordinate& start, const int32_t count)
{
    for (auto i = 0; i < count; ++i)
    {
        signal = lyt.create_buf(signal, {start.x + i, start.y});
    }
    return signal;
}

TEST_CASE("Throughput of a feedback loop is the reciprocal of its delay", "[throughput][registers]")
{
    // q' = in OR q in a loop of eight tiles: the register output, the gate, and six wires
    gate_layout<cartesian_layout> lyt{{1, 1}};
    const auto                    pi     = lyt.create_pi("in", {0, 0});
    const auto                    output = lyt.create_buf({0, 1});
    const auto                    gate   = lyt.create_or(pi, output, {1, 0});
    lyt.create_po(gate, "out", {2, 0});
    lyt.connect(append_wires(lyt, gate, {1, 1}, 6), {.object = output, .index = 0});

    // without the register, the loop is a combinational cycle
    CHECK_THROWS_AS(critical_path_length_and_throughput(lyt), std::invalid_argument);

    const auto result =
        critical_path_length_and_throughput(lyt, std::vector<test_register>{{.output_tile = {0, 1}, .loop_length = 8}});
    CHECK(result.critical_path_length == 8);
    CHECK(result.throughput == 2);

    SECTION("unsuitable registers")
    {
        const auto tile = GENERATE(layout_base::coordinate{5, 5},   // no object
                                   layout_base::coordinate{0, 0});  // not a wire
        CHECK_THROWS_AS(critical_path_length_and_throughput(
                            lyt, std::vector<test_register>{{.output_tile = tile, .loop_length = 8}}),
                        std::invalid_argument);
    }

    SECTION("wrong loop length")
    {
        const auto length = GENERATE(0u, 4u, 12u);
        CHECK_THROWS_AS(critical_path_length_and_throughput(
                            lyt, std::vector<test_register>{{.output_tile = {0, 1}, .loop_length = length}}),
                        std::invalid_argument);
    }

    SECTION("loops of different lengths")
    {
        // a second register, which shares no gate with the first
        const auto second = append_wires(lyt, lyt.create_pi("in2", {0, 2}), {1, 2}, 4);
        lyt.create_po(second, "out2", {5, 2});

        const auto                       length = GENERATE(4u, 8u);
        const std::vector<test_register> registers{
            {.output_tile = {0, 1}, .loop_length = 8},
            {.output_tile = {4, 2}, .loop_length = length},
        };
        if (length == 8u)
        {
            CHECK(critical_path_length_and_throughput(lyt, registers).throughput == 2);
        }
        else
        {
            CHECK_THROWS_AS(critical_path_length_and_throughput(lyt, registers), std::invalid_argument);
        }
    }
}

TEST_CASE("Throughput rejects feedback loops of partial clock cycles", "[throughput][registers]")
{
    // q' = NOT q in a loop of six tiles
    gate_layout<cartesian_layout> lyt{{1, 1}};
    const auto                    output = lyt.create_buf({0, 1});
    const auto                    gate   = lyt.create_not(output, {1, 0});
    lyt.create_po(output, "out", {2, 0});
    lyt.connect(append_wires(lyt, gate, {1, 1}, 4), {.object = output, .index = 0});

    CHECK_THROWS_AS(
        critical_path_length_and_throughput(lyt, std::vector<test_register>{{.output_tile = {0, 1}, .loop_length = 6}}),
        std::invalid_argument);
}

TEST_CASE("Throughput accounts for registers without a cycle", "[throughput][registers]")
{
    // out = in AND q, q' = in, with `wires` tiles between the primary input and the register output
    const auto wires = GENERATE(7, 6);

    gate_layout<cartesian_layout> lyt{{1, 1}};
    const auto                    pi     = lyt.create_pi("in", {0, 0});
    const auto                    output = append_wires(lyt, pi, {0, 1}, wires + 1);
    lyt.create_po(lyt.create_and(pi, output, {1, 0}), "out", {2, 0});

    const std::vector<test_register> registers{{.output_tile = {wires, 1}, .loop_length = 8}};

    if (wires == 7)
    {
        // both inputs of the gate belong to one step, although they were applied two clock cycles apart
        CHECK(critical_path_length_and_throughput(lyt, registers).throughput == 2);
        CHECK(critical_path_length_and_throughput(lyt).throughput == 3);
    }
    else
    {
        CHECK_THROWS_AS(critical_path_length_and_throughput(lyt, registers), std::invalid_argument);
    }
}

TEST_CASE("Throughput without registers equals the combinational one", "[throughput][registers]")
{
    const auto lyt    = blueprints::unbalanced_and_layout<cartesian_gate_layout>();
    const auto result = critical_path_length_and_throughput(lyt, std::vector<test_register>{});

    CHECK(result.critical_path_length == 6);
    CHECK(result.throughput == 2);
}

TEST_CASE("Critical path analysis handles long routes", "[throughput]")
{
    constexpr int64_t     length{1'000'000};
    cartesian_gate_layout layout{{length + 1, 2}, clocking::twoddwave()};
    auto                  signal = layout.create_pi("in", {0, 0});
    auto                  branch = signal;
    for (int64_t x = 1; x < length; ++x)
    {
        signal = x == length / 2 ? layout.create_not(signal, {x, 0}) : layout.create_buf(signal, {x, 0});
        if (x == length / 2)
        {
            branch = signal;
        }
    }
    layout.create_po(signal, "out", {length, 0});
    layout.create_po(branch, "branch", {length / 2, 1});

    const auto result = critical_path_length_and_throughput(layout);
    CHECK(result.critical_path_length == static_cast<uint64_t>(length + 1));
    CHECK(result.throughput == 1);
}
