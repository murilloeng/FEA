#inverted uniform bar on a vertically shaken support (rigid bar equation), integrated with scipy dop853 at tight tolerances
#output: t u1 u2 (tip displacements) for a fast (stable) and a slow (unstable) support motion
import numpy as np
from scipy.integrate import solve_ivp
L, a, g, q0 = 1.0, 5e-2, 9.81, 1e-1
def solve(w, T, name):
	t = np.linspace(0, T, 10001)
	system = lambda t, s: [s[1], 3 / (2 * L) * (g + a * w * w * np.cos(w * t)) * np.sin(s[0])]
	q = solve_ivp(system, (0, T), [q0, 0], method='DOP853', t_eval=t, rtol=1e-12, atol=1e-12).y[0]
	u1 = L * (np.sin(q) - np.sin(q0))
	u2 = L * (np.cos(q) - np.cos(q0)) + a * (1 - np.cos(w * t))
	np.savetxt('Test/data/Truss 2D/Dynamic Nonlinear/Kapitza Pendulum/reference-%s.dat' % name, np.c_[t, u1, u2][::5], fmt='%+.6e')
solve(150, 3.0, 'stable')
solve(50, 1.5, 'unstable')