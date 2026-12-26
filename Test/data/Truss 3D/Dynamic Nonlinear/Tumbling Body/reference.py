#free rigid box made of 24 uniform bars (euler equations and rotation matrix), integrated with scipy dop853 at tight tolerances
#the mass per unit length cancels out
#output: t u1 u2 u3 (displacements of the corner with positive coordinates)
import numpy as np
from scipy.integrate import solve_ivp
L, w0, T = np.array([0.6, 0.4, 0.2]), np.array([0.1, 10.0, 0.0]), 6.0
x = np.array([[+l / 2 if i >> k & 1 else -l / 2 for k, l in enumerate(L)] for i in range(8)])
J = np.zeros((3, 3))
for i in range(8):
	for j in range(i + 1, 8):
		if i ^ j != 7:
			a, b, m = x[i], x[j], np.linalg.norm(x[j] - x[i])
			C = m / 6 * (2 * np.outer(a, a) + 2 * np.outer(b, b) + np.outer(a, b) + np.outer(b, a))
			J += np.trace(C) * np.eye(3) - C
def system(t, y):
	R, w = y[:9].reshape(3, 3), y[9:]
	W = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
	return np.r_[(R @ W).ravel(), np.linalg.solve(J, np.cross(J @ w, w))]
t = np.linspace(0, T, 3001)
y = solve_ivp(system, (0, T), np.r_[np.eye(3).ravel(), w0], method='DOP853', t_eval=t, rtol=1e-12, atol=1e-12).y
u = np.einsum('ijt,j->ti', y[:9].reshape(3, 3, -1), x[7]) - x[7]
np.savetxt('Test/data/Truss 3D/Dynamic Nonlinear/Tumbling Body/reference.dat', np.c_[t, u], fmt='%+.6e')