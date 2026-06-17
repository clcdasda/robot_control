import numpy as np

class RobotSimulator:
    def __init__(self, mass=1.0, damping=0.5):
        self.mass = mass
        self.damping = damping
        self.position = 0.0
        self.velocity = 0.0
    
    def set_state(self, position, velocity):
        self.position = position
        self.velocity = velocity
    
    def reset(self):
        self.position = 0.0
        self.velocity = 0.0
    
    def step(self, force, dt):
        acceleration = (force - self.damping * self.velocity) / self.mass
        self.velocity += acceleration * dt
        self.position += self.velocity * dt
        return self.position, self.velocity
