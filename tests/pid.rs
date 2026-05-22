#[path = "../src/pid.rs"]
mod pid_app;

use pid_app::PID_1DoF;

fn approx_eq(lhs: f32, rhs: f32) -> bool {
    (lhs - rhs).abs() < 1e-6
}

#[test]
fn proportional_term_matches_error() {
    let mut pid = PID_1DoF::new(2.0, 0.0, 0.0);

    let output = pid.update(10.0, 7.5, 0.1);

    assert!(approx_eq(output, 5.0));
    assert!(approx_eq(pid.get_result(), 5.0));
}

#[test]
fn integral_term_accumulates_over_time() {
    let mut pid = PID_1DoF::new(0.0, 1.0, 0.0);

    let first = pid.update(1.0, 0.0, 0.5);
    let second = pid.update(1.0, 0.0, 0.5);

    assert!(approx_eq(first, 0.5));
    assert!(approx_eq(second, 1.0));
}

#[test]
fn derivative_term_reacts_to_error_change() {
    let mut pid = PID_1DoF::new(0.0, 0.0, 1.0);

    let _ = pid.update(1.0, 0.0, 0.5);
    let output = pid.update(0.0, 0.0, 0.5);

    assert!(output < 0.0);
}

#[test]
fn reset_clears_state() {
    let mut pid = PID_1DoF::new(0.0, 0.0, 0.0);
    pid.set_gains(1.0, 1.0, 1.0);

    let _ = pid.update(1.0, 0.0, 0.5);
    pid.reset();

    assert!(approx_eq(pid.get_result(), 0.0));
    assert!(approx_eq(pid.elapsed_time(), 0.0));
}