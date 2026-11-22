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
 * @brief Opens the feedback loops of a sequential network by turning its registers into primary inputs and outputs.
 * @author Jan Hampe (janhampe)
 */

#pragma once

#include "fiction/networks/name_utils.hpp"

#include <fmt/format.h>
#include <mockturtle/algorithms/cleanup.hpp>
#include <mockturtle/networks/sequential.hpp>
#include <mockturtle/traits.hpp>

#include <cstdint>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace fiction::synthesis
{

/**
 * A register that `open_registers` replaced by a primary input and a primary output. Both carry a name, so the pair
 * can be found again after placement and routing, which keeps the names of primary inputs and outputs but not their
 * order.
 */
struct opened_register
{
    /**
     * Name of the primary input that carries the register output.
     */
    std::string pi_name;
    /**
     * Name of the primary output that receives the register input.
     */
    std::string po_name;
    /**
     * The register's information, including its reset value.
     */
    mockturtle::register_t info;
};

/**
 * Result of `open_registers`.
 *
 * @tparam Ntk Logic network type.
 */
template <typename Ntk>
struct opened_network
{
    /**
     * The network without registers.
     */
    Ntk network;
    /**
     * One entry per register of the source network, in register order.
     */
    std::vector<opened_register> registers;
};

namespace detail
{

/**
 * Name of the primary input that replaces a register output.
 *
 * @tparam Ntk Logic network type.
 * @param ntk Network that holds the register.
 * @param ro The register output.
 * @param index The register's position among all registers of `ntk`.
 * @return The name of `ro`, or `register<index>` if `ro` has no name.
 */
template <typename Ntk>
[[nodiscard]] std::string register_name([[maybe_unused]] const Ntk&                   ntk,
                                        [[maybe_unused]] const mockturtle::node<Ntk>& ro, const uint32_t index)
{
    if constexpr (mockturtle::has_has_name_v<Ntk> && mockturtle::has_get_name_v<Ntk>)
    {
        if (const auto s = ntk.make_signal(ro); ntk.has_name(s))
        {
            return ntk.get_name(s);
        }
    }

    return fmt::format("register{}", index);
}
/**
 * Checks that every register pair can be found by name, i.e., that no other primary input or output of `ntk` shares a
 * name with a register's input or output.
 *
 * @tparam Ntk Logic network type.
 * @param ntk Network returned by `open_registers`.
 * @param registers The register pairs in `ntk`.
 * @throws std::invalid_argument If a register's input or output name occurs more than once.
 */
template <typename Ntk>
void check_unique_register_names(const Ntk& ntk, const std::vector<opened_register>& registers)
{
    std::map<std::string, uint32_t> input_names{};
    std::map<std::string, uint32_t> output_names{};

    ntk.foreach_pi(
        [&ntk, &input_names](const auto& pi)
        {
            if (const auto s = ntk.make_signal(pi); ntk.has_name(s))
            {
                ++input_names[ntk.get_name(s)];
            }
        });
    ntk.foreach_po(
        [&ntk, &output_names]([[maybe_unused]] const auto& po, const auto i)
        {
            if (ntk.has_output_name(i))
            {
                ++output_names[ntk.get_output_name(i)];
            }
        });

    for (const auto& r : registers)
    {
        for (const auto& [names, name] : {std::pair{&input_names, &r.pi_name}, std::pair{&output_names, &r.po_name}})
        {
            if (names->at(*name) > 1u)
            {
                throw std::invalid_argument(
                    fmt::format("opening the registers requires unique names, but '{}' occurs more than once", *name));
            }
        }
    }
}

}  // namespace detail

/**
 * Opens every feedback loop of a sequential network. Each register output becomes a primary input and each register
 * input a primary output, so the result has no registers and can be placed and routed like any combinational network.
 * The returned pairs say which primary input and output belong to the same register. Closing the loop again, e.g., by
 * a return wire in a layout, restores the sequential behavior.
 *
 * The primary inputs of the result are those of `ntk` followed by one per register, in register order. The primary
 * outputs are those of `ntk` followed by one per register. Input and output names of `ntk` are kept. The primary input
 * of register `i` carries the name of the register output, or `register<i>` if the register output has no name. The
 * primary output of register `i` carries the same name with the suffix `_next`.
 *
 * A combinational `ntk` is copied without changes to its interface.
 *
 * @tparam NtkDest Logic network type of the result. It must store names, which identify the register pairs.
 * @tparam NtkSrc Logic network type of the source, usually a `mockturtle::sequential` network.
 * @param ntk The source network.
 * @return The network without registers and the register pairs.
 * @throws std::invalid_argument If another primary input or output of the result has the name of a register's primary
 * input or output.
 */
template <typename NtkDest, typename NtkSrc>
    requires mockturtle::is_network_type_v<NtkSrc> && mockturtle::is_network_type_v<NtkDest> &&
             mockturtle::has_foreach_pi_v<NtkSrc> && mockturtle::has_foreach_po_v<NtkSrc> &&
             mockturtle::has_create_pi_v<NtkDest> && mockturtle::has_create_po_v<NtkDest> &&
             mockturtle::has_has_name_v<NtkDest> && mockturtle::has_get_name_v<NtkDest> &&
             mockturtle::has_set_name_v<NtkDest> && mockturtle::has_has_output_name_v<NtkDest> &&
             mockturtle::has_get_output_name_v<NtkDest> && mockturtle::has_set_output_name_v<NtkDest>
[[nodiscard]] opened_network<NtkDest> open_registers(const NtkSrc& ntk)
{
    opened_network<NtkDest> result{NtkDest{}, {}};
    auto&                   dest = result.network;

    std::vector<mockturtle::signal<NtkDest>> inputs{};

    ntk.foreach_pi([&dest, &inputs](const auto&) { inputs.push_back(dest.create_pi()); });

    if constexpr (mockturtle::has_foreach_ro_v<NtkSrc>)
    {
        ntk.foreach_ro(
            [&ntk, &dest, &inputs, &result](const auto& ro, const auto i)
            {
                auto name = detail::register_name(ntk, ro, i);

                const auto pi = dest.create_pi();
                dest.set_name(pi, name);
                inputs.push_back(pi);

                auto next_name = fmt::format("{}_next", name);
                result.registers.push_back({std::move(name), std::move(next_name), ntk.register_at(i)});
            });
    }

    // the logic between the inputs and outputs, with the register outputs as leaves; returns the signals of the
    // primary outputs followed by those of the register inputs
    const auto outputs = mockturtle::cleanup_dangling(ntk, dest, inputs.cbegin(), inputs.cend());

    for (const auto& f : outputs)
    {
        dest.create_po(f);
    }

    const auto num_pos = static_cast<uint32_t>(outputs.size() - result.registers.size());
    for (auto i = 0u; i < result.registers.size(); ++i)
    {
        dest.set_output_name(num_pos + i, result.registers[i].po_name);
    }

    networks::restore_network_name(ntk, dest);
    networks::restore_input_names(ntk, dest);
    networks::restore_output_names(ntk, dest);

    detail::check_unique_register_names(dest, result.registers);

    return result;
}

}  // namespace fiction::synthesis
