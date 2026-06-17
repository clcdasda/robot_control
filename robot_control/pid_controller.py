class PIDController:
    def __init__(self, Kp=1.0, Ki=0.0, Kd=0.0):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        
        self.last_error = 0.0
        self.integral = 0.0
    
    def set_parameters(self, Kp, Ki, Kd):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
    
    def reset(self):
        self.last_error = 0.0
        self.integral = 0.0
    
    def compute(self, error, dt):
        self.integral += error * dt
        derivative = (error - self.last_error) / dt if dt > 0 else 0.0
        self.last_error = error
        
        output = self.Kp * error + self.Ki * self.integral + self.Kd * derivative
        return output
