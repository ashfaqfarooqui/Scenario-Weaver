//! Corpus sweep over `examples/*.yaml`.
//!
//! The example set is discovered by reading the directory, never from a
//! hand-maintained list, and every example carries a committed expectation in
//! `common::EXAMPLE_EXPECTATIONS`. Adding an example without an expectation
//! fails `test_expectations_cover_every_example`.
//!
//! `test_every_example_meets_its_expectation_and_every_invariant` is the one
//! test here that solves each example once. `cargo nextest` runs each test in
//! its own process, so a second corpus test would solve the whole corpus again.

mod common;

use common::{check_scenario_invariants, Invariant};
use scenario_weaver::dsl::types::{ActorRole, ScenarioSpec, ValueOrRange};
use scenario_weaver::scenario::model::Scenario;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::mpsc;
use std::time::Duration;

/// Time that one example may take to solve once. Measured on 2026-12-16 in a debug build,
/// in the parallel run of this test binary (9 tests): the slowest healthy example is
/// `cut_in_left_optimize_min_ttc.yaml` at 4.7 s. 30 s is about 6 times that. A solver that
/// no longer ends (the speed-limit mutation takes 153 s on
/// `crossing_left_turn_after_straight_min_pet.yaml`) is then reported by name before the
/// 120 s kill time of `.config/nextest.toml` hides the message.
const EXAMPLE_BUDGET: Duration = Duration::from_secs(30);

/// Time that one `-n 5` batch may take. Measured in the same run: the slowest healthy
/// example is `cut_in_left_optimize_min_ttc.yaml` at 43.6 s. 120 s is about 2.7 times that,
/// and half of the 240 s kill time of the shard tests.
const BATCH_BUDGET: Duration = Duration::from_secs(120);

/// Run `work` in a thread and wait at most `budget` for its result. `None` means that the
/// budget ran out. The thread cannot be stopped; it ends with the test process.
fn solve_within<T: Send + 'static>(
    budget: Duration,
    work: impl FnOnce() -> T + Send + 'static,
) -> Option<T> {
    let (tx, rx) = mpsc::channel();
    std::thread::spawn(move || {
        // The receiver is gone after a timeout, so a late send is allowed to fail.
        let _ = tx.send(work());
    });
    match rx.recv_timeout(budget) {
        Ok(value) => Some(value),
        Err(mpsc::RecvTimeoutError::Timeout) => None,
        // The thread panicked and dropped the sender: show its panic, not a timeout.
        Err(mpsc::RecvTimeoutError::Disconnected) => {
            panic!("the solver thread panicked, see its message above")
        }
    }
}

/// The expectation table must describe exactly the files on disk — no extras,
/// no omissions.
#[test]
fn test_expectations_cover_every_example() {
    let on_disk: BTreeSet<String> = common::example_names().into_iter().collect();

    let declared: BTreeSet<String> = common::EXAMPLE_EXPECTATIONS
        .iter()
        .map(|(name, _)| (*name).to_string())
        .collect();

    let uncovered: Vec<&String> = on_disk.difference(&declared).collect();
    let stale: Vec<&String> = declared.difference(&on_disk).collect();

    assert!(
        uncovered.is_empty(),
        "examples with no committed expectation: {uncovered:?} \
         — add them to common::EXAMPLE_EXPECTATIONS"
    );
    assert!(
        stale.is_empty(),
        "expectations for examples that no longer exist: {stale:?}"
    );
    assert_eq!(
        on_disk.len(),
        declared.len(),
        "expectation table and examples/ disagree"
    );
}

/// Every example must produce its committed outcome. Every solvable example
/// must have one state per time step for each actor, and must satisfy every
/// invariant in `tests/common/invariants.rs`.
///
/// Each example is solved once, with `generate_single_scenario_from_spec`
/// rather than `common::generate_example`: that helper panics on the first
/// example with a breach, so it cannot say which invariant broke, or where
/// else. This test collects every failure first and then fails once, with the
/// breaches grouped by invariant and, under each invariant, by example.
#[test]
fn test_every_example_meets_its_expectation_and_every_invariant() {
    let mut expectation_failures: Vec<String> = Vec::new();
    let mut breaches: BTreeMap<Invariant, BTreeMap<&str, Vec<String>>> = BTreeMap::new();

    for &(name, expect) in common::EXAMPLE_EXPECTATIONS {
        let spec = common::parse_example(name);
        let checked = {
            let spec = spec.clone();
            solve_within(EXAMPLE_BUDGET, move || {
                common::check_expectation(name, spec, expect)
            })
        };
        let Some(checked) = checked else {
            // A solver that no longer ends would hit the nextest kill time and hide this
            // message. Stop at the first miss and report what was found so far.
            expectation_failures.push(format!(
                "{name}: no result within {EXAMPLE_BUDGET:?}; the solve was stopped, \
                 the remaining examples were not run"
            ));
            break;
        };
        let scenario = match checked {
            Ok(Some(scenario)) => scenario,
            Ok(None) => continue,
            Err(msg) => {
                expectation_failures.push(msg);
                continue;
            }
        };

        // Mirrors ScenarioSpec::num_time_steps: ceil(duration / time_step) intervals,
        // hence one more state than intervals. A scenario with actors but no
        // states would otherwise pass every export test.
        let expected_steps = (scenario.duration / scenario.time_step).ceil() as usize + 1;
        for actor in &scenario.actors {
            if actor.states.len() != expected_steps {
                expectation_failures.push(format!(
                    "{name}: actor {} has {} states, expected {expected_steps} \
                     for duration={} time_step={}",
                    actor.id,
                    actor.states.len(),
                    scenario.duration,
                    scenario.time_step
                ));
            }
        }

        for v in check_scenario_invariants(&scenario, &spec) {
            breaches
                .entry(v.invariant)
                .or_default()
                .entry(name)
                .or_default()
                .push(v.detail);
        }
    }

    let mut sections: Vec<String> = Vec::new();
    if !expectation_failures.is_empty() {
        sections.push(format!(
            "expectation or state count — {} failure(s):\n    {}",
            expectation_failures.len(),
            expectation_failures.join("\n    ")
        ));
    }
    for (invariant, by_example) in &breaches {
        let names: Vec<&str> = by_example.keys().copied().collect();
        // One example can breach an invariant at every step of every actor;
        // the first few carry the diagnosis, the rest are the same story.
        let details: Vec<String> = by_example
            .iter()
            .map(|(name, found)| {
                format!(
                    "{name}: {} breach(es), first 3:\n        {}",
                    found.len(),
                    found
                        .iter()
                        .take(3)
                        .cloned()
                        .collect::<Vec<_>>()
                        .join("\n        ")
                )
            })
            .collect();
        sections.push(format!(
            "{invariant} fails on {} example(s): {}\n    {}",
            names.len(),
            names.join(", "),
            details.join("\n    ")
        ));
    }

    assert!(
        sections.is_empty(),
        "the corpus of {} examples does not meet its contract:\n  {}",
        common::EXAMPLE_EXPECTATIONS.len(),
        sections.join("\n  ")
    );
}

/// `examples/with_import.yaml` documents `cargo run -- -i examples/with_import.yaml`,
/// and `imports:` is resolved relative to the YAML's own directory
/// (`examples/`), not the repo root. The example now declares
/// `imports: ../roads/4_lane_bidirectional.yaml` accordingly (and wired
/// `main.rs` through `parse_yaml_file`, which is what actually resolves
/// `imports:` — see `src/main.rs`), so this now exercises the real path.
#[test]
fn test_with_import_example_loads_from_its_own_directory() {
    let path = common::example_path("with_import.yaml");
    let spec = scenario_weaver::dsl::parse_yaml_file(&path)
        .unwrap_or_else(|e| panic!("with_import.yaml should resolve its own imports: {e}"));

    let road = spec
        .road
        .as_ref()
        .and_then(|r| r.as_straight())
        .expect("import should supply a straight road");
    assert_eq!(road.num_lanes, 4);
    assert_eq!(road.lane_directions, vec![1, 1, -1, -1]);

    let scenario = common::generate_spec_or_fail(spec);
    assert!(!scenario.actors.is_empty());
}

/// Proof the liveness check above can actually fail: perturb the shipped
/// `pedestrian_crossing` trajectory so the pedestrian never leaves the
/// interior of the road, confirm the check goes red, then confirm the
/// unperturbed trajectory it was cloned from is clean.
///
/// A check that has never gone red is indistinguishable from one that
/// cannot — this is that proof, kept as a permanent regression test rather
/// than a one-off manual run.
#[test]
fn test_pedestrian_crossing_liveness_check_fails_on_a_non_crossing_trajectory() {
    use scenario_weaver::dsl::types::ActorRole;

    let (scenario, spec) = common::generate_example_with_spec("pedestrian_crossing.yaml");

    // Sanity: the shipped trajectory actually crosses, so the check is clean
    // on it — otherwise this test would prove nothing about the perturbation.
    let shipped = check_scenario_invariants(&scenario, &spec);
    assert!(
        !shipped.iter().any(|v| v.invariant == Invariant::Liveness),
        "shipped pedestrian_crossing example should cross the road; got: {:?}",
        shipped
            .iter()
            .filter(|v| v.invariant == Invariant::Liveness)
            .collect::<Vec<_>>()
    );

    // Perturb a clone: clamp the pedestrian's py well inside the road
    // surface (road_width = 2 lanes * 3.5 m = 7.0 m here), so it can never
    // reach either sidewalk band. Everything else — including the spec, and
    // the original `scenario` above — is untouched.
    let mut perturbed = scenario.clone();
    for actor in &mut perturbed.actors {
        if actor.role == ActorRole::Pedestrian {
            for s in &mut actor.states {
                s.cartesian.position.y = s.cartesian.position.y.min(3.0);
            }
        }
    }

    let found = check_scenario_invariants(&perturbed, &spec);
    let liveness_breaches: Vec<&common::Violation> = found
        .iter()
        .filter(|v| v.invariant == Invariant::Liveness)
        .collect();
    assert!(
        !liveness_breaches.is_empty(),
        "a pedestrian clamped to the interior of the road should fail the liveness check, \
         but it did not"
    );

    // Restore: re-check the original, unperturbed scenario is still clean —
    // the perturbation above touched only the clone.
    let after = check_scenario_invariants(&scenario, &spec);
    assert!(
        !after.iter().any(|v| v.invariant == Invariant::Liveness),
        "the original scenario should be unaffected by perturbing its clone"
    );
}

/// A change to a scenario (or to its spec) that one invariant checker must
/// catch.
type Perturbation = fn(&mut Scenario, &mut ScenarioSpec);

/// Proof that each of the seven other invariant checkers can fail, and that a
/// breach is attributed to the right one: perturb a clone of one clean
/// `cut_in_left` scenario per row, and require that the set of invariants that
/// fire is exactly the row's set.
///
/// Four rows more change the spec, not the scenario. Three move one declared
/// range (`position`, `initial_speed`, `speed_limits` of the NPC) away from the
/// trajectory, so the start-range check or the speed-limit check of `Envelope`
/// fires alone. One swaps the roles of the two vehicles, so the start-order
/// check of `Envelope` fires alone.
///
/// Each perturbation is chosen so that it touches no input of the other
/// checkers. A row that changes a world field changes the same field of the
/// path frame too, so that `PathFrame` does not fire. One row cannot be
/// isolated. A stationary vehicle has `vx = 0` and
/// `ax = 0`, so its positions and accelerations change, and
/// `scenario.validation` was measured on the moving trajectories. Thus
/// `ForwardProgress` always comes with `ExtractionAgreement`. A speed of 0 is
/// also outside the declared speed ranges, thus `Envelope` fires too; the row
/// says so.
#[test]
fn test_each_invariant_check_fires_alone_on_its_own_perturbation() {
    // `generate_example_with_spec` asserts every invariant on the base, so
    // the base is clean and any breach below comes from the perturbation.
    let (base, base_spec) = common::generate_example_with_spec("cut_in_left.yaml");

    let rows: [(&str, &[Invariant], Perturbation); 12] = [
        (
            // The last state's `d_dot` is the target of the last velocity
            // step; no other checker reads a vehicle's `vy` or `d_dot`.
            "last state of npc: vy += 1, d_dot += 1",
            &[Invariant::Kinematics],
            |s, _| {
                let npc = s.actors.iter_mut().find(|a| a.id == "npc").unwrap();
                let last = npc.states.last_mut().unwrap();
                last.cartesian.velocity.vy += 1.0;
                last.frenet.as_mut().unwrap().d_dot += 1.0;
            },
        ),
        (
            // A shift of every `s` keeps every difference in `s`, so the
            // kinematics do not change. Only the world check compares `s`
            // with `x`.
            "every actor: s += 1",
            &[Invariant::PathFrame],
            |s, _| {
                for actor in &mut s.actors {
                    for st in &mut actor.states {
                        st.frenet.as_mut().unwrap().s += 1.0;
                    }
                }
            },
        ),
        (
            // The last state's `ay` drives no kinematic step, and the
            // extraction check reads only `ax`.
            "last state of npc: ay = d_ddot = max_lateral_acceleration + 1",
            &[Invariant::Envelope],
            |s, spec| {
                let npc = s.actors.iter_mut().find(|a| a.id == "npc").unwrap();
                let last = npc.states.last_mut().unwrap();
                last.cartesian.acceleration.ay = spec.max_lateral_acceleration + 1.0;
                last.frenet.as_mut().unwrap().d_ddot = spec.max_lateral_acceleration + 1.0;
            },
        ),
        (
            // `min_distance: enforce` with a threshold above the measured
            // value. Only the constraint-mode check reads the threshold.
            "spec.min_distance = measured min_distance + 1",
            &[Invariant::ConstraintModes],
            |s, spec| {
                spec.min_distance = Some(s.validation.min_distance.unwrap() + 1.0);
            },
        ),
        (
            // A shift by the road width moves every actor off the road. All
            // differences in `py` and `d` stay the same, so kinematics and the
            // same-lane test of the extraction check do not change.
            "every actor: py += road width, d += road width",
            &[Invariant::Containment],
            |s, spec| {
                let road_width = spec.get_lane_width() * spec.get_num_lanes() as f64;
                for actor in &mut s.actors {
                    for st in &mut actor.states {
                        st.cartesian.position.y += road_width;
                        st.frenet.as_mut().unwrap().d += road_width;
                    }
                }
            },
        ),
        (
            // Every vehicle stays at its initial `px` with `vx = ax = 0`,
            // and the same in `s`, which is kinematically consistent. A speed
            // of 0 is also outside `initial_speed` and the `speed_limits` of the
            // NPC, so `Envelope` fires too.
            "every vehicle: px = s = px[0], vx = s_dot = 0, ax = s_ddot = 0",
            &[
                Invariant::Envelope,
                Invariant::ForwardProgress,
                Invariant::ExtractionAgreement,
            ],
            |s, _| {
                for actor in &mut s.actors {
                    let px0 = actor.states[0].cartesian.position.x;
                    for st in &mut actor.states {
                        st.cartesian.position.x = px0;
                        st.cartesian.velocity.vx = 0.0;
                        st.cartesian.acceleration.ax = 0.0;
                        let frenet = st.frenet.as_mut().unwrap();
                        frenet.s = px0;
                        frenet.s_dot = 0.0;
                        frenet.s_ddot = 0.0;
                    }
                }
            },
        ),
        (
            // A verdict that disagrees with the violation lists beside it.
            "validation.all_constraints_satisfied flipped",
            &[Invariant::ExtractionAgreement],
            |s, _| {
                s.validation.all_constraints_satisfied = !s.validation.all_constraints_satisfied;
            },
        ),
        (
            // The first `x` of the NPC is 1 m below the declared start range.
            // Only the start-range check reads `position`.
            "spec: npc position = [x[0] + 1, x[0] + 2]",
            &[Invariant::Envelope],
            |s, spec| {
                let x0 = s.get_actor("npc").unwrap().states[0].position().x;
                let npc = spec.actors.iter_mut().find(|a| a.id == "npc").unwrap();
                npc.position = ValueOrRange::Range([x0 + 1.0, x0 + 2.0]);
            },
        ),
        (
            // The first speed of the NPC is 1 m/s below the declared start range.
            // Only the start-range check reads the `initial_speed` of an NPC.
            "spec: npc initial_speed = [vx[0] + 1, vx[0] + 2]",
            &[Invariant::Envelope],
            |s, spec| {
                let v0 = s.get_actor("npc").unwrap().states[0].velocity().vx;
                let npc = spec.actors.iter_mut().find(|a| a.id == "npc").unwrap();
                npc.initial_speed = ValueOrRange::Range([v0 + 1.0, v0 + 2.0]);
            },
        ),
        (
            // The floor is 0.5 m/s above the lowest speed of the NPC, so the
            // step with that speed is outside the range. Only the speed-limit
            // check reads the `speed_limits` of an NPC.
            "spec: npc speed_limits = [min vx + 0.5, max vx + 0.5]",
            &[Invariant::Envelope],
            |s, spec| {
                let vx = s
                    .get_actor("npc")
                    .unwrap()
                    .states
                    .iter()
                    .map(|st| st.velocity().vx);
                let (lo, hi) = vx.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
                    (lo.min(v), hi.max(v))
                });
                let npc = spec.actors.iter_mut().find(|a| a.id == "npc").unwrap();
                npc.speed_limits = Some(ValueOrRange::Range([lo + 0.5, hi + 0.5]));
            },
        ),
        (
            // The range is 0.5 m/s² above the lowest `s_ddot` of the NPC, so the step
            // with that value is outside it. The range of the ego stays as it is, thus
            // the widest range of the scene, which the global `validation` values are
            // read against, does not change. Only the per-actor acceleration check
            // reads the `acceleration` of an NPC.
            "spec: npc acceleration = [min s_ddot + 0.5, max s_ddot + 0.5]",
            &[Invariant::Envelope],
            |s, spec| {
                let s_ddot = s
                    .get_actor("npc")
                    .unwrap()
                    .states
                    .iter()
                    .map(|st| st.frenet.as_ref().unwrap().s_ddot);
                let (lo, hi) = s_ddot.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), a| {
                    (lo.min(a), hi.max(a))
                });
                let npc = spec.actors.iter_mut().find(|a| a.id == "npc").unwrap();
                npc.acceleration = ValueOrRange::Range([lo + 0.5, hi + 0.5]);
            },
        ),
        (
            // The spec names the NPC as the ego and the ego as the NPC, so the new NPC
            // starts behind the new ego. No other check reads the roles of two vehicles
            // on this spec.
            "spec: roles of ego and npc swapped",
            &[Invariant::Envelope],
            |_, spec| {
                for actor in &mut spec.actors {
                    actor.role = match actor.role {
                        ActorRole::Ego => ActorRole::Npc,
                        _ => ActorRole::Ego,
                    };
                }
            },
        ),
    ];

    let count = rows.len();
    let mut wrong: Vec<String> = Vec::new();
    for (what, expected, perturb) in rows {
        let (mut scenario, mut spec) = (base.clone(), base_spec.clone());
        perturb(&mut scenario, &mut spec);

        let found = check_scenario_invariants(&scenario, &spec);
        let fired: BTreeSet<Invariant> = found.iter().map(|v| v.invariant).collect();
        let expected: BTreeSet<Invariant> = expected.iter().copied().collect();
        if fired != expected {
            wrong.push(format!(
                "{what}: expected exactly {expected:?} to fire, got {fired:?}; first breaches: {:?}",
                found.iter().take(3).map(ToString::to_string).collect::<Vec<_>>()
            ));
        }
    }

    assert!(
        wrong.is_empty(),
        "{} of {} perturbations did not fire exactly their invariant:\n  {}",
        wrong.len(),
        count,
        wrong.join("\n  ")
    );
}

/// `-n 5` must return five scenarios on every solvable example.
///
/// The regression guard of the fallback ladder. Diversity now comes from stratified
/// sampling: each scenario is confined to its own cell of the declared
/// initial-condition ranges. A cell can be genuinely empty — `cut_in_left` requires the
/// NPC ahead of the ego, so pairing the ego's top position stratum with the NPC's
/// bottom one has no model — and the raw `Unsat` that comes back means "this cell is
/// empty", never "no more scenarios exist". `solve_with_ladder` relaxes one dimension's
/// stratum at a time, and finally all of them, before reporting `Unsat` upward. Get that
/// wrong and `-n 5` silently returns 1 with nothing but a `warn!` to show for it, which
/// is exactly what this checks.
///
/// Five, not two: cells only start colliding once the batch is large enough to fill
/// them, so a smaller `N` never reaches the ladder.
///
/// Sharded because of the nextest budget, not for taste: the full sweep is ~117 s of
/// solving in a debug build, at the 120 s kill time of the default budget in
/// `.config/nextest.toml`. Four shards by position in the (directory-derived, so still
/// not hand-maintained) example list put the two most expensive specs in different
/// shards. Measured on 2026-12-16: shard 0 takes 52 s alone and about 70 s in the
/// parallel full run, thus `.config/nextest.toml` gives the shards a kill time of 240 s.
fn assert_full_batch_over_shard(shard: usize, shards: usize) {
    let mut shortfalls: Vec<String> = Vec::new();

    for (name, spec) in common::solvable_examples()
        .into_iter()
        .enumerate()
        .filter(|(i, _)| i % shards == shard)
        .map(|(_, e)| e)
    {
        let started = std::time::Instant::now();
        let scenarios = solve_within(BATCH_BUDGET, move || {
            scenario_weaver::generate_multiple_scenarios_from_spec(
                spec,
                5,
                &scenario_weaver::GenerateOptions::default(),
                None::<
                    fn(
                        usize,
                        &scenario_weaver::scenario::model::Scenario,
                    ) -> scenario_weaver::error::Result<()>,
                >,
            )
        });
        println!("{name}: -n 5 in {:?}", started.elapsed());
        let Some(scenarios) = scenarios else {
            shortfalls.push(format!(
                "{name}: no result within {BATCH_BUDGET:?}; the solve was stopped, \
                 the remaining examples of this shard were not run"
            ));
            break;
        };

        match scenarios {
            Ok(s) if s.len() == 5 => {}
            Ok(s) => shortfalls.push(format!("{name}: returned {} of 5", s.len())),
            Err(e) => shortfalls.push(format!("{name}: failed outright: {e}")),
        }
    }

    assert!(
        shortfalls.is_empty(),
        "`-n 5` must yield 5 scenarios on every solvable example; the fallback ladder \
         did not recover for:\n  {}",
        shortfalls.join("\n  ")
    );
}

#[test]
fn test_five_scenarios_are_returned_for_every_solvable_example_shard_0() {
    assert_full_batch_over_shard(0, 4);
}

#[test]
fn test_five_scenarios_are_returned_for_every_solvable_example_shard_1() {
    assert_full_batch_over_shard(1, 4);
}

#[test]
fn test_five_scenarios_are_returned_for_every_solvable_example_shard_2() {
    assert_full_batch_over_shard(2, 4);
}

#[test]
fn test_five_scenarios_are_returned_for_every_solvable_example_shard_3() {
    assert_full_batch_over_shard(3, 4);
}
