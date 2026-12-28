import numpy as np
from scipy.integrate import solve_ivp

#data
T, g, w, R, L, M1, M2 = 5.00, 9.81, 2.00, 0.50, 1.00, 1.00, 1.00

#a: angle of the arm, b: angle of the pendulum from the vertical
#x = R * er + L * sin(b) * et - L * cos(b) * ez
#Lagrange equations:
#(I + M2 L^2 sin(b)^2) a'' + M2 R L cos(b) b'' = M2 R L sin(b) b'^2 - 2 M2 L^2 sin(b) cos(b) a' b'
#M2 R L cos(b) a'' + M2 L^2 b'' = M2 L^2 sin(b) cos(b) a'^2 - M2 g L sin(b)
def system(t, y):
	a, b, da, db = y
	s, c = np.sin(b), np.cos(b)
	M = [[(M1 + M2) * R * R + M2 * L * L * s * s, M2 * R * L * c], [M2 * R * L * c, M2 * L * L]]
	f = [M2 * R * L * s * db * db - 2 * M2 * L * L * s * c * da * db, M2 * L * L * s * c * da * da - M2 * g * L * s]
	return [da, db, *np.linalg.solve(M, f)]

#solve
t = np.linspace(0, T, 251)
a, b, _, _ = solve_ivp(system, (0, T), [0, np.pi / 2, w, 0], method = 'DOP853', t_eval = t, rtol = 1e-12, atol = 1e-12).y

#save
x1 = R * np.cos(a) - L * np.sin(b) * np.sin(a)
x2 = R * np.sin(a) + L * np.sin(b) * np.cos(a)
np.savetxt('Test/data/Revolute 3D/Dynamic Nonlinear/Furuta Pendulum/reference.dat', np.c_[t, x1 - R, x2 - L, -L * np.cos(b)], fmt = '%+.6e')
