mod pid;

use pid::PID_1DoF;

fn main() {
	let mut controller = PID_1DoF::new(0.0, 0.0, 0.0);
	controller.set_gains(1.0, 0.2, 0.01);

	let setpoint = 1.0;
	let dt = 0.1;
	let mut measurement = 0.0;

	println!("PID 1DoF demo");
	println!("step,setpoint,measurement,output");

	for step in 1..=10 {
		let output = controller.update(setpoint, measurement, dt);
		measurement += output * 0.1;

		println!("{step},{setpoint:.2},{measurement:.3},{output:.3}");
	}

	println!(
		"elapsed_time={:.2}, last_output={:.3}",
		controller.elapsed_time(),
		controller.get_result()
	);

	controller.reset();
	println!(
		"after_reset: elapsed_time={:.2}, output={:.3}",
		controller.elapsed_time(),
		controller.get_result()
	);
}
