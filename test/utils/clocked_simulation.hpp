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
 * @brief Phase-by-phase simulation of clocked gate-level layouts, including layouts with feedback loops.
 * @author Jan Hampe (janhampe)
 */

#pragma once

#include <fiction/layouts/gate_layout.hpp>

#include <kitty/dynamic_truth_table.hpp>
#include <kitty/operations.hpp>

#include <cstdint>
#include <unordered_map>
#include <utility>
#include <vector>

namespace fiction::test
{

/**
 * An object where a feedback loop re-enters the layout, e.g., the wire that replaced a register output. Before the
 * first value has gone once around the loop, the object emits the loop's initial value.
 */
struct loop_entry
{
    /**
     * The re-entry object.
     */
    layouts::layout_object_id object{};
    /**
     * Initial value of the loop.
     */
    bool init{false};
    /**
     * Number of values the loop holds, i.e., its length in clock phases divided by the number of clock phases.
     */
    uint32_t values{1};
};

/**
 * Result of `simulate_clocked`.
 */
struct clocked_simulation_result
{
    /**
     * Output values per wave, in primary output order. Waves that no output received stay `false`.
     */
    std::vector<std::vector<bool>> outputs;
    /**
     * Number of times an object received inputs that belong to different waves.
     */
    uint32_t desynchronized{0};
};

/**
 * Simulates a clocked gate-level layout phase by phase. In clock phase `p`, every object with clock number
 * `p % num_clocks()` computes its function from the values its sources computed one phase earlier. Primary inputs
 * read wave `p / num_clocks()` of `waves`. Each value carries the wave it belongs to, so an object whose inputs belong
 * to different waves counts as desynchronized. A loop entry passes on the value that returns through its loop, labeled
 * as the wave `values` later, and emits its initial value for the first `values` waves.
 *
 * Synchronization elements are not modeled.
 *
 * @tparam Lyt Gate-level layout type.
 * @param lyt The layout.
 * @param waves Primary input values per wave, in primary input order.
 * @param entries The objects where feedback loops re-enter the layout.
 * @return The output values per wave and the number of desynchronized evaluations.
 */
template <typename Lyt>
[[nodiscard]] clocked_simulation_result simulate_clocked(const Lyt& lyt, const std::vector<std::vector<bool>>& waves,
                                                         const std::vector<loop_entry>& entries)
{
    using object_id = Lyt::object_id;

    struct value
    {
        bool    bit{false};
        int64_t wave{-1};
    };

    std::vector<object_id>                    objects{};
    std::unordered_map<object_id, value>      state{};
    std::unordered_map<object_id, uint32_t>   pi_index{};
    std::unordered_map<object_id, uint32_t>   po_index{};
    std::unordered_map<object_id, loop_entry> entry_of{};

    lyt.foreach_object(
        [&objects, &state](const auto& id)
        {
            objects.push_back(id);
            state[id] = {};
        });
    for (auto i = 0u; i < lyt.num_pis(); ++i)
    {
        pi_index[lyt.pi_at(i)] = i;
    }
    for (auto i = 0u; i < lyt.num_pos(); ++i)
    {
        po_index[lyt.po_at(i)] = i;
    }
    for (const auto& e : entries)
    {
        entry_of[e.object] = e;
    }

    const auto num_waves = static_cast<int64_t>(waves.size());
    const auto phases    = static_cast<uint64_t>(lyt.num_clocks());

    clocked_simulation_result result{
        .outputs        = std::vector<std::vector<bool>>(waves.size(), std::vector<bool>(lyt.num_pos())),
        .desynchronized = 0,
    };

    std::vector<std::vector<bool>> recorded(waves.size(), std::vector<bool>(lyt.num_pos()));

    auto       missing   = waves.size() * lyt.num_pos();
    const auto max_steps = phases * (waves.size() + objects.size() + 1);

    for (uint64_t step = 0; step < max_steps && missing > 0; ++step)
    {
        const auto clock = step % phases;
        const auto wave  = static_cast<int64_t>(step / phases);

        std::vector<std::pair<object_id, value>> updates{};

        for (const auto& id : objects)
        {
            if (lyt.get_clock_number(lyt.get_tile(id)) != clock)
            {
                continue;
            }

            value next{};

            if (const auto pi = pi_index.find(id); pi != pi_index.cend())
            {
                if (wave < num_waves)
                {
                    next = {waves[static_cast<std::size_t>(wave)][pi->second], wave};
                }
            }
            else
            {
                std::vector<value> inputs{};
                for (auto i = 0u; i < lyt.input_count(id); ++i)
                {
                    const auto src = lyt.source({id, i});
                    inputs.push_back(src ? state.at(*src) : value{});
                }

                if (const auto e = entry_of.find(id); e != entry_of.cend())
                {
                    if (inputs.at(0).wave >= 0)
                    {
                        next = {inputs[0].bit, inputs[0].wave + e->second.values};
                    }
                    else if (wave < static_cast<int64_t>(e->second.values))
                    {
                        next = {e->second.init, wave};
                    }
                }
                else if (!inputs.empty())
                {
                    bool     valid = true;
                    uint64_t index = 0;
                    for (auto i = 0u; i < inputs.size(); ++i)
                    {
                        valid = valid && inputs[i].wave >= 0;
                        if (inputs[i].wave != inputs[0].wave && inputs[i].wave >= 0 && inputs[0].wave >= 0)
                        {
                            ++result.desynchronized;
                            valid = false;
                        }
                        index |= static_cast<uint64_t>(inputs[i].bit) << i;
                    }
                    if (valid)
                    {
                        next = {kitty::get_bit(lyt.object_function(id), index) != 0u, inputs[0].wave};
                    }
                }
            }

            updates.emplace_back(id, next);
        }

        for (const auto& [id, v] : updates)
        {
            state[id] = v;

            if (const auto po = po_index.find(id); po != po_index.cend() && v.wave >= 0 && v.wave < num_waves)
            {
                const auto w = static_cast<std::size_t>(v.wave);
                if (!recorded[w][po->second])
                {
                    recorded[w][po->second]       = true;
                    result.outputs[w][po->second] = v.bit;
                    --missing;
                }
            }
        }
    }

    return result;
}

}  // namespace fiction::test
