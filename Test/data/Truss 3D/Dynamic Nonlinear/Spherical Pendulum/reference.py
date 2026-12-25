#spherical pendulum with a uniform bar (rigid bar equations for its direction), integrated with scipy dop853 at tight tolerances
#output: t u1 u2 u3 (tip displacements) over five seconds
import numpy as np
from scipy.integrate import solve_ivp
L, g, v, q = 1.0, 9.81, 2.0, np.pi / 3
w2 = 3 * g / L / 2
e = np.array([0, 0, -1])
n0 = np.array([np.sin(q), 0, -np.cos(q)])
def system(t, y):
	n, dn = y[:3], y[3:]
	return np.r_[dn, w2 * (e - e.dot(n) * n) - dn.dot(dn) * n]
t = np.linspace(0, 5, 2001)
n = solve_ivp(system, (0, 5), np.r_[n0, 0, v / L, 0], method='DOP853', t_eval=t, rtol=1e-12, atol=1e-12).y[:3]
np.savetxt('Test/data/Truss 3D/Dynamic Nonlinear/Spherical Pendulum/reference.dat', np.c_[t, L * (n.T - n0)], fmt='%+.6e')