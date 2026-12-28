import numpy as np
from scipy.integrate import solve_ivp

#data
T = 5.00
g = 9.81
M = [2.00, 1.00, 1.00]
w0 = np.array([1.00e+01, 0, 2.00])
Z = np.array([[1.00, 0, 0], [1.00, 0.50, 0], [1.00, 0, 0.30]])

#inertia around the fixed point
J = sum(m * (z @ z * np.eye(3) - np.outer(z, z)) for m, z in zip(M, Z))
s = sum(m * z for m, z in zip(M, Z))

#Euler equations in the axes of the body, with quaternions
def rotation(q):
	a, b, c, d = q / np.linalg.norm(q)
	return np.array([
		[1 - 2 * (c * c + d * d), 2 * (b * c - a * d), 2 * (b * d + a * c)],
		[2 * (b * c + a * d), 1 - 2 * (b * b + d * d), 2 * (c * d - a * b)],
		[2 * (b * d - a * c), 2 * (c * d + a * b), 1 - 2 * (b * b + c * c)]
	])
def system(t, y):
	q, w = y[:4], y[4:]
	m = np.cross(s, rotation(q).T @ [0, 0, -g])
	dq = np.array([-q[1:] @ w, *(q[0] * w + np.cross(q[1:], w))]) / 2
	return [*dq, *np.linalg.solve(J, m - np.cross(w, J @ w))]

#solve
t = np.linspace(0, T, 501)
y = solve_ivp(system, (0, T), [1, 0, 0, 0, *w0], method = 'DOP853', t_eval = t, rtol = 1e-12, atol = 1e-12).y
u = np.array([rotation(q) @ Z[1] - Z[1] for q in y[:4].T])

#save
np.savetxt('reference.dat', np.c_[t, u], fmt = '%+.6e')
