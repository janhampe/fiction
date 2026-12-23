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
 * @brief Critical path length and throughput of a gate-level layout.
 * @author Marcel Walter (marcelwa)
 */

#pragma once

#include "fiction/layouts/gate_layout.hpp"
#include "fiction/layouts/layout_base.hpp"

#include <phmap.h>

#include <algorithm>
#include <concepts>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace fiction::verification
{

/**
 * Critical path length and throughput storage struct.
 */
struct cp_and_tp
{
    /**
     * Length of the critical path in tiles.
     */
    uint64_t critical_path_length{0ull};
    /**
     * Throughput of the layout in clock cycles as \f$\frac{1}{x}\f$ where only \f$x\f$ is stored.
     */
    uint64_t throughput{0ull};
};

namespace detail
{

/**
 * @brief Evaluates declared output dependencies with an explicit traversal stack.
 * @tparam Lyt Placed object layout type.
 */
template <typename Lyt>
class critical_path_length_and_throughput_impl
{
  public:
    /** @brief Stores the layout without copying it. @param src Layout to analyze. */
    explicit critical_path_length_and_throughput_impl(const Lyt& src) : lyt{src} {}
    /**
     * @brief Stores the layout without copying it.
     * @param src Layout to analyze.
     * @param outputs Objects where the registers' values enter the logic, with the number of tiles in each loop.
     */
    critical_path_length_and_throughput_impl(const Lyt&                                              src,
                                             phmap::flat_hash_map<typename Lyt::object_id, uint32_t> outputs) :
            lyt{src},
            register_outputs{std::move(outputs)}
    {}

    /** @brief Computes physical path length and throughput. @return Path length and throughput denominator. */
    cp_and_tp run()
    {
        cp_and_tp  result{};
        uint64_t   max_diff{};
        const auto analyze = [&](const auto po)
        {
            if (!cache.contains(po))
            {
                cache.emplace(po, std::nullopt);
                pending.push_back({po, 0});
            }
            while (!pending.empty())
            {
                auto& current = pending.back();
                if (current.input < num_inputs(current.object))
                {
                    const auto source = lyt.source({current.object, current.input++});
                    if (!source)
                    {
                        throw std::invalid_argument("A primary output dependency has a disconnected input");
                    }
                    const auto [entry, inserted] = cache.try_emplace(*source, std::nullopt);
                    if (inserted)
                    {
                        pending.push_back({*source, 0});
                    }
                    else if (!entry->second)
                    {
                        throw std::invalid_argument("A primary output dependency contains a cycle");
                    }
                    continue;
                }
                path_info path{};
                if (num_inputs(current.object) != 0)
                {
                    uint64_t shortest_delay = std::numeric_limits<uint64_t>::max();
                    for (uint32_t input{}; input < num_inputs(current.object); ++input)
                    {
                        const auto child = *cache.at(*lyt.source({current.object, input}));
                        path.length      = std::max(path.length, child.length);
                        path.delay       = std::max(path.delay, child.delay);
                        shortest_delay   = std::min(shortest_delay, child.delay);
                    }
                    max_diff = std::max(max_diff, path.delay - shortest_delay);
                    ++path.length;
                    ++path.delay;
                }
                else
                {
                    path = {1, lyt.get_clock_number(lyt.get_tile(current.object))};
                }
                cache.at(current.object) = path;
                pending.pop_back();
            }
            result.critical_path_length = std::max(result.critical_path_length, cache.at(po)->length);
        };
        lyt.foreach_po(analyze);
        for (const auto& [output, length] : register_outputs)
        {
            const auto source = lyt.source({output, 0});
            if (!source)
            {
                throw std::invalid_argument("A register output has a disconnected input");
            }
            analyze(*source);
        }
        result.throughput = register_outputs.empty() ? (max_diff / lyt.num_clocks()) + 1 : cycles_per_computation();
        return result;
    }

  private:
    /** @brief Counts the inputs to follow. @param object Placed object. @return `0` for a register output. */
    [[nodiscard]] uint32_t num_inputs(const Lyt::object_id& object) const
    {
        return register_outputs.contains(object) ? 0 : lyt.input_count(object);
    }
    /**
     * @brief Computes the delay of the feedback loops after checking that all analyzed paths are balanced.
     * @return Delay of each loop in clock cycles.
     * @throws std::invalid_argument If the loops differ in length, take no whole number of clock cycles, or if the
     * inputs of an object belong to different steps of the computation.
     */
    [[nodiscard]] uint64_t cycles_per_computation() const
    {
        const auto length = static_cast<int64_t>(register_outputs.cbegin()->second);
        if (length == 0 || length % lyt.num_clocks() != 0 ||
            std::ranges::any_of(register_outputs, [length](const auto& r) { return r.second != length; }))
        {
            throw std::invalid_argument("The register loops do not share a delay of whole clock cycles");
        }

        // each connection fixes the difference in arrival phase between two objects; a register output passes on the
        // value of the previous step, which arrived one loop delay earlier
        phmap::flat_hash_map<typename Lyt::object_id, std::vector<std::pair<typename Lyt::object_id, int64_t>>>
            neighbors{};
        for (const auto& [object, path] : cache)
        {
            const auto delay = register_outputs.contains(object) ? 1 - length : 1;
            for (uint32_t input{}; input < lyt.input_count(object); ++input)
            {
                // NOLINTNEXTLINE(bugprone-unchecked-optional-access): the traversal rejects disconnected inputs.
                const auto source = *lyt.source({object, input});
                neighbors[source].emplace_back(object, delay);
                neighbors[object].emplace_back(source, -delay);
            }
        }

        phmap::flat_hash_map<typename Lyt::object_id, int64_t> phase{};
        std::vector<typename Lyt::object_id>                   open{};
        const auto                                             visit = [&](const auto& object, const int64_t p)
        {
            const auto [entry, inserted] = phase.try_emplace(object, p);
            if (inserted)
            {
                open.push_back(object);
            }
            else if (entry->second != p)
            {
                throw std::invalid_argument("The paths between the registers are not balanced");
            }
        };
        const auto propagate = [&]
        {
            while (!open.empty())
            {
                const auto object = open.back();
                open.pop_back();
                for (const auto& [neighbor, delay] : neighbors[object])
                {
                    visit(neighbor, phase.at(object) + delay);
                }
            }
        };

        // all primary inputs of a step are applied in the same clock cycle
        lyt.foreach_pi(
            [&](const auto pi)
            {
                if (cache.contains(pi))
                {
                    visit(pi, lyt.get_clock_number(lyt.get_tile(pi)));
                }
            });
        propagate();
        // registers that no primary input reaches
        for (const auto& [output, _] : register_outputs)
        {
            if (!phase.contains(output))
            {
                visit(output, 0);
                propagate();
            }
        }

        return static_cast<uint64_t>(length) / lyt.num_clocks();
    }

    /** @brief Source layout; analysis never mutates layout state. */
    const Lyt& lyt;
    /** @brief Objects where register values enter the logic, with the number of tiles in each loop. */
    phmap::flat_hash_map<typename Lyt::object_id, uint32_t> register_outputs{};
    /** @brief Completed path length and arrival phase. */
    struct path_info
    {
        /** @brief Number of placed objects on the longest path. */
        uint64_t length{};
        /** @brief Latest arrival phase, including the source's clock number. */
        uint64_t delay{};
    };
    /** @brief Suspended traversal of an object's ordered inputs. */
    struct frame
    {
        /** @brief Object under traversal. */
        typename Lyt::object_id object{};
        /** @brief Next input index to visit. */
        uint32_t input{};
    };
    /** @brief An empty entry marks an active dependency; a value marks a completed dependency. */
    phmap::flat_hash_map<typename Lyt::object_id, std::optional<path_info>> cache{};
    /** @brief Explicit traversal stack independent of native call stack size. */
    std::vector<frame> pending{};
};

}  // namespace detail

/**
 * Computes the critical path length (CP) length and the throughput (TP) of a gate-level layout.
 *
 * The critical path length counts every placed object on the longest path to any PO, including wires and terminals.
 * Traversal follows declared input ports, independent of physical adjacency and clocking legality.
 * Only output dependencies enter the analysis. Explicit placed zero-input functions act as path sources.
 *
 * The throughput is \f$\frac{1}{x}\f$, where \f$x = \lfloor d / c \rfloor + 1\f$, \f$c = \text{lyt.num_clocks()}\f$,
 * and \f$d\f$ is the maximum difference between input arrival phases at any analyzed gate. Each source starts at
 * its clock number; each following object adds one phase to its latest input arrival. Differences smaller than
 * one clock cycle do not reduce throughput.
 *
 * This function returns the denominator \f$x\f$ in full clock cycles. All PIs must remain constant for \f$x\f$
 * clock cycles to ensure proper computation.
 *
 * For more information on the concept of throughput and delay see \"Synchronization of Clocked Field-Coupled Circuits\"
 * by F. Sill Torres, M. Walter, R. Wille, D. Große, and R. Drechsler in IEEE NANO 2018; or \"Design Automation for
 * Field-coupled Nanotechnologies\" by M. Walter, R. Wille, F. Sill Torres, and R. Drechsler published by Springer
 * Nature in 2022.
 *
 * The complexity is \f$\mathcal{O}(|V| + |E|)\f$ for objects and connections in the output dependency cones.
 *
 * @tparam Geometry Coordinate geometry of the gate-level layout.
 * @param lyt The gate-level layout whose CP and TP are desired.
 * @return A struct containing the CP and TP.
 * @throws std::invalid_argument If an output dependency has a disconnected input or a cycle.
 */
template <typename Geometry>
cp_and_tp critical_path_length_and_throughput(const fiction::layouts::gate_layout<Geometry>& lyt)
{

    detail::critical_path_length_and_throughput_impl p{lyt};

    return p.run();
}

/**
 * Computes the critical path length (CP) and the throughput (TP) of a gate-level layout whose registers are feedback
 * loops, such as the result of `physical_design::close_registers`.
 *
 * The critical path starts at a PI or a register output and ends at a PO or where a loop returns to a register output,
 * which is not counted again.
 *
 * The throughput is \f$\frac{1}{x}\f$, where \f$x\f$ is the delay of a loop in clock cycles. The next inputs of a
 * computation are due exactly \f$x\f$ clock cycles after the previous ones. The layout accepts new inputs in every
 * clock cycle and thus runs \f$x\f$ independent computations in turns. Keeping all PIs constant for \f$x\f$ clock
 * cycles runs a single one.
 *
 * @tparam Geometry Coordinate geometry of the gate-level layout.
 * @tparam Register Register type, such as `physical_design::closed_register`.
 * @param lyt The gate-level layout whose CP and TP are desired.
 * @param registers The registers of `lyt`. Without any, the layout is analyzed as combinational.
 * @return A struct containing the CP and TP.
 * @throws std::invalid_argument If a register output is missing, a dependency has a disconnected input or forms a cycle
 * without a register, the loops do not share a delay of whole clock cycles, or paths are not balanced.
 */
template <typename Geometry, typename Register>
    requires requires(const Register& r) {
        { r.output_tile } -> std::convertible_to<layouts::layout_base::coordinate>;
        { r.loop_length } -> std::convertible_to<uint32_t>;
    }
cp_and_tp critical_path_length_and_throughput(const fiction::layouts::gate_layout<Geometry>& lyt,
                                              const std::vector<Register>&                   registers)
{
    phmap::flat_hash_map<layouts::layout_object_id, uint32_t> outputs{};
    for (const auto& r : registers)
    {
        const auto output = lyt.find_object(r.output_tile);
        if (!output || lyt.input_count(*output) != 1)
        {
            throw std::invalid_argument("A register output is not a wire of the layout");
        }
        outputs.emplace(*output, r.loop_length);
    }

    detail::critical_path_length_and_throughput_impl p{lyt, std::move(outputs)};

    return p.run();
}

}  // namespace fiction::verification
