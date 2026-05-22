#[allow(non_camel_case_types)]
#[derive(Debug, Clone)]
pub struct PID_1DoF {
    kp: f32,
    ki: f32,
    kd: f32,
    pre_error: f32,
    integral: f32,
    time: f32,
    result: f32,
}

impl PID_1DoF {
    pub fn new(kp: f32, ki: f32, kd: f32) -> Self {
        Self {
            kp,
            ki,
            kd,
            pre_error: 0.0,
            integral: 0.0,
            time: 0.0,
            result: 0.0,
        }
    }

    pub fn set_gains(&mut self, kp: f32, ki: f32, kd: f32) {
        self.kp = kp;
        self.ki = ki;
        self.kd = kd;
    }

    pub fn update(&mut self, setpoint: f32, measurement: f32, dt: f32) -> f32 {
        let error = setpoint - measurement;
        let safe_dt = dt.max(0.0);

        self.integral += error * safe_dt;

        let derivative = if safe_dt > 0.0 {
            (error - self.pre_error) / safe_dt
        } else {
            0.0
        };

        self.result = self.kp * error + self.ki * self.integral + self.kd * derivative;
        self.pre_error = error;
        self.time += safe_dt;

        self.result
    }

    pub fn get_result(&self) -> f32 {
        self.result
    }

    pub fn elapsed_time(&self) -> f32 {
        self.time
    }

    pub fn reset(&mut self) {
        self.pre_error = 0.0;
        self.integral = 0.0;
        self.time = 0.0;
        self.result = 0.0;
    }
}