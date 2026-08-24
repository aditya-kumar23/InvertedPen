import numpy as np
import matplotlib
matplotlib.use('TKAgg')
import matplotlib.pyplot as pp
import scipy.integrate as integrate
from itertools import product
from math import pi
from numpy import sin, cos

# Physical constants
g = 9.8
L = 1.0
m = 0.5
M = 0.5
b = m / (m + M)
d = 0.05  # Damping coefficient

# Simulation time
dt = 0.05
Tmax = 20
t = np.arange(0.0, Tmax, dt)

# Initial conditions
initial_th = pi / 15  # Initial pendulum angle
initial_Y = 0.0  # Initial pendulum angular velocity
initial_x = 0.0  # Initial cart position
initial_Z = 0.0  # Initial cart velocity

def derivatives(state, t, Kp, Kd, Ki):
    th, Y, x, Z = state
    integral_error = 0

    # PD controller for cart acceleration
    error = th  # Angle error
    derror = Y  # Angular velocity error
    integral_error += error * dt  # Integral of error
    control = Kp * error + Kd * derror + Ki * integral_error

    ds = np.zeros_like(state)
    ds[0] = Y
    ds[1] = (g * sin(th) - control * cos(th) - d * Y) / L

    ds[2] = Z
    ds[3] = control

    return ds

def simulate_cart_pendulum(Kp, Kd, Ki):
    state = np.array([initial_th, initial_Y, initial_x, initial_Z])

    # Integrate the ODE using scipy.integrate
    solution = integrate.odeint(derivatives, state, t, args=(Kp, Kd, Ki))
    
    ths = solution[:, 0]
    xs = solution[:, 2]
    
    # Calculate a performance metric (e.g., sum of squared errors)
    performance = np.sum(ths**2) + np.sum(xs**2)
    
    return performance, ths, xs

# Define ranges for Kp, Kd, and Ki
Kp_values = np.linspace(50, 150, 5)
Kd_values = np.linspace(10, 30, 5)
Ki_values = np.linspace(0, 10, 3)

best_performance = float('inf')
best_params = None
best_ths = None
best_xs = None

# Grid search over all combinations of Kp, Kd, Ki
for Kp, Kd, Ki in product(Kp_values, Kd_values, Ki_values):
    performance, ths, xs = simulate_cart_pendulum(Kp, Kd, Ki)
    if performance < best_performance:
        best_performance = performance
        best_params = (Kp, Kd, Ki)
        best_ths = ths
        best_xs = xs

print(f"Best PID parameters: Kp={best_params[0]}, Kd={best_params[1]}, Ki={best_params[2]}")
print(f"Best performance: {best_performance}")

# Plotting the best results
t = np.arange(0.0, Tmax, dt)
fig0 = pp.figure(figsize=(10, 6))
graph = fig0.add_subplot(111)
graph.plot(t, best_ths, label='Pendulum Angle (th)')
graph.set_xlabel('Time (s)')
graph.set_ylabel('Angle (rad)')
graph.set_title('Pendulum Angle Over Time (Best PID)')
graph.legend()
graph.grid(True)

fig1 = pp.figure(figsize=(10, 6))
graph = fig1.add_subplot(111)
graph.plot(t, best_xs, label='Cart Position')
graph.set_xlabel('Time (s)')
graph.set_ylabel('Position')
graph.set_title('Cart Position Over Time (Best PID)')
graph.legend()
graph.grid(True)

pp.show()
