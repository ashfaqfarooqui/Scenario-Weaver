mod common;

#[test]
fn test_velocity_ratio_during_lane_change() {
    let scenario = common::generate_example("cut_in_left.yaml");

    let npc = scenario
        .actors
        .iter()
        .find(|a| a.id == "npc")
        .expect("Should have NPC");

    // Find lane change period (when vy != 0)
    // The encoder bound is `LATERAL_VELOCITY_RATIO` in `src/solver/encoders/mod.rs`.
    // It is `pub(crate)`, so the test keeps its own copy of the value.
    let max_ratio = 0.15;
    let tolerance = 0.01; // Allow small numerical error

    let mut found_lane_change = false;

    for state in &npc.states {
        let vx = state.velocity().vx.abs();
        let vy = state.velocity().vy.abs();

        if vy > 0.01 {
            // During lane change (vy non-zero)
            found_lane_change = true;
            let ratio = vy / vx;
            assert!(
                ratio <= max_ratio + tolerance,
                "At t={:.1}s: vy/vx = {:.4} exceeds max ratio {:.4} (vx={:.2}, vy={:.2})",
                state.time,
                ratio,
                max_ratio,
                vx,
                vy
            );
        }
    }

    assert!(
        found_lane_change,
        "Should have detected lane change with vy != 0"
    );
}
