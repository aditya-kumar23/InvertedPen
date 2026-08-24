import numpy as np
import matplotlib
matplotlib.use('TKAgg')
import matplotlib.pyplot as pp
import scipy.integrate as integrate
import matplotlib.animation as animation
from matplotlib.patches import Rectangle
from math import pi
from numpy import sin, cos

# Physical constants
g = 9.8
L = 1.0
m = 0.5
M = 0.5
b = m / (m + M)
d = 0.05  # Damping coefficient

# PD controller gains
Kp = 150.  # Proportional gain
Kd = 10.   # Derivative gain
Ki = 10.   # Integral gain (not implemented yet)

# Simulation time
dt = 0.05
Tmax = 20
t = np.arange(0.0, Tmax, dt)

# Initial conditions
Y = 0.0  # Pendulum angular velocity
th = pi / 15  # Initial pendulum angle
x = 0.0  # Cart position
Z = 0.0  # Cart velocity

state = np.array([th, Y, x, Z])
integral_error = 0

def derivatives(state, t):
    global integral_error
    th, Y, x, Z = state

    # PD controller for cart acceleration
    error = th  # Angle error
    derror = Y  # Angular velocity error
    integral_error += error * dt  # Integral of error
    control = Kp * error + Kd * derror + Ki * integral_error

    ds = np.zeros_like(state)
    ds[0] = Y
    ds[1] = (g * sin(th) - control * cos(th)- d * state[1]) / L

    ds[2] = Z
    ds[3] = control

    return ds

print("Integrating...")
# Integrate the ODE using scipy.integrate
solution = integrate.odeint(derivatives, state, t)
print("Done")

ths = solution[:, 0]
xs = solution[:, 2]

# Angle over time
fig0 = pp.figure(figsize=(10, 6))
graph = fig0.add_subplot(111)
graph.plot(t, ths, label='Pendulum Angle (th)')
graph.set_xlabel('Time (s)')
graph.set_ylabel('Angle (rad)')
graph.set_title('Pendulum Angle Over Time')
graph.legend()
graph.grid(True)

# Position over time
fig1 = pp.figure(figsize=(10, 6))
graph = fig1.add_subplot(111)
graph.plot(t, xs, label='Cart Position')
graph.set_xlabel('Time (s)')
graph.set_ylabel('Position')
graph.set_title('Cart Position Over Time')
graph.legend()
graph.grid(True)

# Pendulum end positions
pxs = L * sin(ths) + xs
pys = L * cos(ths)

# Animation setup
fig = pp.figure()
ax = fig.add_subplot(111, autoscale_on=False, xlim=(-1.3, 1.3), ylim=(-1.2, 1.0))
ax.set_aspect('equal')
ax.grid()

patch = ax.add_patch(Rectangle((0, 0), 0, 0, linewidth=1, edgecolor='k', facecolor='g'))
line, = ax.plot([], [], 'o-', lw=2)
time_template = 'time = %.1fs'
time_text = ax.text(0.05, 0.9, '', transform=ax.transAxes)

cart_width = 0.3
cart_height = 0.2

def init():
    line.set_data([], [])
    time_text.set_text('')
    patch.set_xy((-cart_width / 2, -cart_height / 2))
    patch.set_width(cart_width)
    patch.set_height(cart_height)
    return line, time_text, patch

def animate(i):
    thisx = [xs[i], pxs[i]]
    thisy = [0, pys[i]]
    line.set_data(thisx, thisy)
    time_text.set_text(time_template % (i * dt))
    patch.set_x(xs[i] - cart_width / 2)
    return line, time_text, patch

ani = animation.FuncAnimation(fig, animate, np.arange(1, len(solution)),
                              interval=25, blit=True, init_func=init)

pp.show()

# Save animation as a GIF file
try:
    print("Writing video...")
    Writer = animation.writers['imagemagick']
    writer = Writer(fps=25, metadata=dict(artist='Sergey Royz'), bitrate=1800)
    ani.save('controlled-cart-pendulum.gif', writer=writer)
    print("Animation saved successfully.")
except Exception as e:
    print(f"Error saving animation: {e}")
