#include <cmath>
#include <cstddef>
#include <memory>

#include <benchmark/benchmark.h>

#include "phys/world.hpp"

// Measures one World::step for N boxes resting in a grid on a static floor: every box has
// live floor contacts, so this exercises detection AND the solver. Run with the `release`
// preset; debug/sanitizer numbers are meaningless.
//
// Results and their history: docs/BENCHMARKS.md.
static void BM_WorldStep_RestingGrid(benchmark::State& state) {
    phys::World world;
    world.settings().threads = static_cast<unsigned>(state.range(1));  // 0 = all cores
    // sleep 0 = worst case (everything simulated every step); 1 = the boxes fall asleep, which
    // is what a real scene at rest costs.
    world.settings().sleep.enabled = state.range(2) != 0;
    world.add_body(
        phys::make_body(phys::Box{{1000, phys::Real(0.5), 1000}}, 0, {0, phys::Real(-0.5), 0}));

    const auto count = static_cast<std::size_t>(state.range(0));
    const auto side = static_cast<std::size_t>(std::ceil(std::sqrt(static_cast<double>(count))));
    for (std::size_t i = 0; i < count; ++i) {
        // 1.5 m apart, so boxes touch the floor but not each other.
        const auto x = static_cast<phys::Real>(i % side) * phys::Real(1.5);
        const auto z = static_cast<phys::Real>(i / side) * phys::Real(1.5);
        world.add_body(phys::make_body(phys::Box{}, 1, {x, phys::Real(0.5), z}));
    }

    // Let everything settle first so we time steady-state resting contact, not the drop
    // (1 s, long enough for sleeping bodies to fall asleep).
    for (int i = 0; i < 120; ++i) world.step(phys::Real(1) / 120);

    for ([[maybe_unused]] auto _ : state) {
        world.step(phys::Real(1) / 120);
        benchmark::ClobberMemory();
    }
    state.SetItemsProcessed(state.iterations() * state.range(0));
}
// Args: {bodies, threads, sleep}. threads 1 = single-threaded, 0 = one per core.
BENCHMARK(BM_WorldStep_RestingGrid)
    ->ArgNames({"bodies", "threads", "sleep"})
    ->ArgsProduct({{64, 256, 1024, 2048, 8192}, {1, 0}, {0, 1}})
    ->Unit(benchmark::kMicrosecond);

// A busier scene: N boxes dropped from above into a pile, timed during the first second of
// falling and colliding. Unlike the resting grid this is ONE big connected island with lots
// of motion, so sleeping can't help and threading only helps detection, not the solver.
// The world is rebuilt (untimed) every 120 steps so every measurement is "mid-collapse".
static void BM_WorldStep_Pile(benchmark::State& state) {
    const auto count = static_cast<int>(state.range(0));
    const auto threads = static_cast<unsigned>(state.range(1));
    const auto make_world = [&] {
        auto world = std::make_unique<phys::World>();
        world->settings().threads = threads;
        world->add_body(
            phys::make_body(phys::Box{{50, phys::Real(0.5), 50}}, 0, {0, phys::Real(-0.5), 0}));
        // A column 8 x 8 boxes wide, stacked with gaps, slightly offset each layer so it
        // collapses into a pile instead of settling as neat towers.
        for (int i = 0; i < count; ++i) {
            const int layer = i / 64;
            const auto x = static_cast<phys::Real>(i % 8) * phys::Real(1.1) +
                           static_cast<phys::Real>(layer % 2) * phys::Real(0.4);
            const auto z = static_cast<phys::Real>((i / 8) % 8) * phys::Real(1.1);
            const auto y = phys::Real(0.5) + static_cast<phys::Real>(layer) * phys::Real(1.2);
            world->add_body(phys::make_body(phys::Box{}, 1, {x, y, z}));
        }
        return world;
    };

    auto world = make_world();
    int steps = 0;
    for ([[maybe_unused]] auto _ : state) {
        if (steps == 120) {
            state.PauseTiming();
            world = make_world();
            steps = 0;
            state.ResumeTiming();
        }
        world->step(phys::Real(1) / 120);
        ++steps;
        benchmark::ClobberMemory();
    }
    state.SetItemsProcessed(state.iterations() * state.range(0));
}
// Args: {bodies, threads}.
BENCHMARK(BM_WorldStep_Pile)
    ->ArgNames({"bodies", "threads"})
    ->ArgsProduct({{256, 1024}, {1, 0}})
    ->Unit(benchmark::kMicrosecond);
