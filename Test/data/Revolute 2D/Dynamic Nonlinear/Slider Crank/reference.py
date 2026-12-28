import numpy as np
from scipy.integrate import solve_ivp

#data
T, Q, R, L, J, M1, M2 = 5.00, 1.00, 0.50, 1.20, 0.10, 0.50, 1.00

#slider: position and derivatives with respect to the crank angle
def slider(q):
	s, c = R * np.sin(q), R * np.cos(q)
	h = np.sqrt(L * L - s * s)
	return c + h, -s - s * c / h, -c - (c * c - s * s) / h - s * s * c * c / h**3

#equation of motion: I(q) * q'' + I'(q) * q'^2 / 2 = Q
def system(t, y):
	_, x1, x2 = slider(y[0])
	return [y[1], (Q - M2 * x1 * x2 * y[1]**2) / (J + M1 * R * R + M2 * x1 * x1)]

#solve
t = np.linspace(0, T, 101)
q = solve_ivp(system, (0, T), [0, 0], method = 'DOP853', t_eval = t, rtol = 1e-12, atol = 1e-12).y[0]

#save
np.savetxt('Test/data/Revolute 2D/Dynamic Nonlinear/Slider Crank/reference.dat', np.c_[t, q, -np.arcsin(R * np.sin(q) / L), slider(q)[0] - R - L], fmt = '%+.6e')
