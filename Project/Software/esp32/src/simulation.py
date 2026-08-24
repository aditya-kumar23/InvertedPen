import numpy as np
import matplotlib
#import sizeof

matplotlib.use('TKAgg')
import matplotlib.pyplot as pp
import scipy.integrate as integrate
import matplotlib.animation as animation
from matplotlib.patches import Rectangle
from math import pi
from numpy import sin, cos
from scipy.signal import bode, lti, StateSpace

# physical constants
g = 9.8
L = 1.0
m = 0.5
M = 0.5
b = m / (m + M)
d = 0.05  # damping coefficient

# PD controller gains
Kp = 100.  # proportional gain
Kd = 20.   # derivative gain
Ki = 0.0 # not implemented yet


# simulation time
dt = 0.05
Tmax = 20
t = np.arange(0.0, Tmax, dt)

# initial conditions
Y = 0.0  # pendulum angular velocity
th = pi / 15  # initial pendulum angle
x = 0.0  # cart position
Z = 0.0  # cart velocity

state = np.array([th, Y, x, Z])
integral_error = 0

def derivatives(state, t):
    global integral_error
    th, Y, x, Z = state

    # PD controller for cart acceleration
    error = th  # angle error
    derror = Y  # angular velocity error
    integral_error += error * dt  # integral of error
    control = Kp * error + Kd * derror + Ki * integral_error

    ds = np.zeros_like(state)
    ds[0] = Y
    ds[1] = (g * sin(th) - control * cos(th)- d * state[1]) / L

    ds[2] = Z
    ds[3] = control #(0-v)/t always strat from 0



    return ds

print("Integrating...")
# integrate your ODE using scipy.integrate.
solution = integrate.odeint(derivatives, state, t)
print("Done")

ths = solution[:, 0]
xs = solution[:, 2]
print(solution[:, 3])
print(solution[:, 2])
#print(solution.shape)
#print(xs.shape)


# angle over time
fig0 = pp.figure(figsize=(10, 6))
graph = fig0.add_subplot(111)
graph.plot(t, ths, label='Pendulum Angle (th)')
graph.set_xlabel('Time (s)')
graph.set_ylabel('Angle (rad)')
graph.set_title('Pendulum Angle Over Time')
graph.legend()
graph.grid(True)

# position over time
fig1 = pp.figure(figsize=(10, 6))
graph = fig1.add_subplot(111)
graph.plot(t, xs, label='cart position')
graph.set_xlabel('Time (s)')
graph.set_ylabel('position')
graph.set_title('Cart position Over Time')
graph.legend()
graph.grid(True)
#pp.show()

pxs = L * sin(ths) + xs
pys = L * cos(ths)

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

# Set up formatting for the movie files
print("Writing video...")
Writer = animation.writers['imagemagick']
writer = Writer(fps=25, metadata=dict(artist='Sergey Royz'), bitrate=1800)
ani.save('controlled-cart-pendulum.gif', writer=writer)
