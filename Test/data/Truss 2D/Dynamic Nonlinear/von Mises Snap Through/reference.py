#von mises truss (quadratic strain) under a sudden constant load p * Pc, integrated with scipy dop853 at tight tolerances
#the section area cancels out: r * (2 * L / 3) * u'' = -E * (p * 8 * (H / L)^3 / 27 + y * (y^2 - H^2) / L^3), y = H + u
#output: t u(p = 0.95) u(p = 1.05) (apex displacements)
import numpy as np
from scipy.integrate import solve_ivp
H, R, E, r, T = 1e-1, 1.0, 2.1e11, 7.85e3, 5e-2
L = np.hypot(H, R)
t = np.linspace(0, T, 5001)
def solve(p):
	def system(t, s):
		y = H + s[0]
		return [s[1], -3 * E / (2 * r * L) * (p * 8 * (H / L)**3 / 27 + y * (y * y - H * H) / L**3)]
	return solve_ivp(system, (0, T), [0, 0], method='DOP853', t_eval=t, rtol=1e-12, atol=1e-14).y[0]
np.savetxt('Test/data/Truss 2D/Dynamic Nonlinear/von Mises Snap Through/reference.dat', np.c_[t, solve(0.95), solve(1.05)], fmt='%+.6e')