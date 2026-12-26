#mathieu equation q'' + (2 * pi)^2 * (1 - p * sin(2 * pi * s * t)) * q = 0 with q'(0) = 2 * pi, integrated with scipy dop853 at tight tolerances
#output: t q(s = 1.5) q(s = 2) over ten periods (t in periods, q relative to the initial amplitude)
import numpy as np
from scipy.integrate import solve_ivp
p, w = 0.3, 2 * np.pi
t = np.linspace(0, 10, 2001)
def solve(s):
	system = lambda t, y: [y[1], -w * w * (1 - p * np.sin(s * w * t)) * y[0]]
	return solve_ivp(system, (0, 10), [0, w], method='DOP853', t_eval=t, rtol=1e-12, atol=1e-12).y[0]
np.savetxt('Test/data/Beam 2D/Dynamic Nonlinear/Parametric Resonance/reference.dat', np.c_[t, solve(1.5), solve(2.0)], fmt='%+.6e')