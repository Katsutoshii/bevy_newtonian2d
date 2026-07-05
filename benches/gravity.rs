//! Benchmark many objects affected by gravity.
//! `cargo bench --bench gravity`
use std::hint::black_box;

use bevy::{
    MinimalPlugins,
    app::{App, FixedUpdate},
    ecs::{schedule::IntoScheduleConfigs, system::Query},
    state::app::{AppExtStates, StatesPlugin},
    time::{Time, TimeUpdateStrategy},
};
use bevy_newtonian2d::{
    Force2, PhysicsMaterial, PhysicsPlugin, PhysicsSimulationState, PhysicsSystem, Position2,
};

use criterion::{Bencher, Criterion, criterion_group, criterion_main};
use itertools::Itertools;

fn fixed_update_forces(mut forces: Query<&mut Force2>) {
    for mut force in forces.iter_mut() {
        *force += Force2::new(0.0, -1.0);
    }
}

fn gravity_bench(bencher: &mut Bencher<'_>) {
    let mut app = App::new();
    app.add_plugins((MinimalPlugins, StatesPlugin, PhysicsPlugin))
        .insert_state(PhysicsSimulationState::Running)
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1))
        .add_systems(
            FixedUpdate,
            fixed_update_forces.before(PhysicsSystem::ApplyForces),
        );
    app.update();

    let step_size = 1.0;
    app.world_mut()
        .spawn_batch((0..128).cartesian_product(0..128).map(|(x, y)| {
            (
                PhysicsMaterial::default(),
                Position2::new(x as f32 * step_size, y as f32 * step_size),
            )
        }));

    bencher.iter(|| {
        app.update();
        black_box(app.world().resource::<Time>().elapsed());
    })
}

fn gravity_bench_group(c: &mut Criterion) {
    // Group name or individual benchmark id
    c.bench_function("neighbor_bench", gravity_bench);
}

// Macro to set up the benchmark group and main function
criterion_group!(benches, gravity_bench_group);
criterion_main!(benches);
