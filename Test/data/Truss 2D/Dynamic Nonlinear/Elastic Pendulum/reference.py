#elastic pendulum in 2:1 resonance (point mass on a linear spring), integrated with scipy dop853 at tight tolerances
#output: t u1 u2 (displacements of the mass from the unstretched position) over twenty seconds
import numpy as np
from scipy.integrate import solve_ivp
L, M, g = 1.0, 1.0, 9.81
K = 3 * M * g / L
def system(t, s):
	x, v = s[:2], s[2:]
	n = np.hypot(*x)
	return np.r_[v, -K / M * (n - L) * x / n + [0, -g]]
t = np.linspace(0, 20, 2001)
x = solve_ivp(system, (0, 20), [0.05, -L - L / 3 - 0.3, 0, 0], method='DOP853', t_eval=t, rtol=1e-12, atol=1e-12).y[:2]
np.savetxt('Test/data/Truss 2D/Dynamic Nonlinear/Elastic Pendulum/reference.dat', np.c_[t, x[0], x[1] + L], fmt='%+.6e')