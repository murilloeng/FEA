#24 bar star dome (quadratic strain, consistent mass) under a sudden crown load, integrated with scipy dop853 at tight tolerances
#output: t u3(crown) u1(ring) u3(ring) for the loads 230 and 260
import numpy as np
from scipy.integrate import solve_ivp
R1, R2, H1, H2, E, A, r, T = 25.0, 50.0, 8.216, 6.216, 1e6, 1.0, 1.0, 6.0
#mesh
q = np.pi / 3 * np.arange(6)
z = np.vstack([[0, 0, H1], np.c_[R1 * np.cos(q), R1 * np.sin(q), H2 + 0 * q], np.c_[R2 * np.cos(q + np.pi / 6), R2 * np.sin(q + np.pi / 6), 0 * q]])
bars = np.array([b for i in range(6) for b in ((0, i + 1), (i + 1, (i + 1) % 6 + 1), (i + 1, i + 7), (i + 1, (i + 5) % 6 + 7))])
L = np.linalg.norm(z[bars[:, 1]] - z[bars[:, 0]], axis=1)
#mass
M = np.zeros((13, 13))
for (i, j), l in zip(bars, L):
	M[np.ix_([i, j], [i, j])] += r * A * l / 6 * np.array([[2, 1], [1, 2]])
M = M[:7, :7]
def system(t, y, P):
	x = z.copy()
	x[:7] += y[:21].reshape(7, 3)
	d = x[bars[:, 1]] - x[bars[:, 0]]
	n = (E * A * ((d**2).sum(axis=1) / L**2 - 1) / 2 / L)[:, None] * d
	f = np.zeros((13, 3))
	np.add.at(f, bars[:, 0], +n)
	np.add.at(f, bars[:, 1], -n)
	f[0, 2] -= P
	return np.r_[y[21:], np.linalg.solve(M, f[:7]).ravel()]
t = np.linspace(0, T, 3001)
for P in (230, 260):
	y = solve_ivp(system, (0, T), np.zeros(42), args=(P,), method='DOP853', t_eval=t, rtol=1e-11, atol=1e-11).y
	np.savetxt('Test/data/Truss 3D/Dynamic Nonlinear/Star Dome Snap Through/reference-%d.dat' % P, np.c_[t, y[2], y[3], y[5]], fmt='%+.6e')