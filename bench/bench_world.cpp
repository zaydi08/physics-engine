#include <cstddef>

#include <benchmark/benchmark.h>

#include "phys/world.hpp"

// Measures one World::step for N bodies. Run with the `release` preset;
// debug/sanitizer numbers are meaningless.
static void BM_WorldStep(benchmark::State& state) {
    phys::World world;
    const auto count = static_cast<std::size_t>(state.range(0));
    for (std::size_t i = 0; i < count; ++i) {
        phys::Body b = phys::make_body(phys::Box{}, 1);
        b.position = {static_cast<phys::Real>(i % 100), 10, static_cast<phys::Real>(i / 100)};
        world.add_body(b);
    }

    for ([[maybe_unused]] auto _ : state) {
        world.step(phys::Real(1) / 120);
        benchmark::ClobberMemory();
    }
    state.SetItemsProcessed(state.iterations() * state.range(0));
}
BENCHMARK(BM_WorldStep)->RangeMultiplier(10)->Range(100, 100'000);
