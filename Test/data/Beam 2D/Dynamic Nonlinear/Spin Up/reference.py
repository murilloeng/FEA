#bending of a beam in a frame that turns with angular velocity w(t), with the centrifugal tension N = r * A * w^2 * (L^2 - x^2) / 2:
#r * A * (v'' + w' * x - w^2 * v) + E * I * v,xxxx - (N * v,x),x = 0
#galerkin solution with the polynomials x^2 ... x^9, integrated with scipy at tight tolerances
#output: t u v (tip displacements along and across the turning axis of the beam)
import numpy as np
from numpy.polynomial import Polynomial as poly
from scipy.linalg import eigh
from scipy.integrate import solve_ivp
L, d, E, r, W, Ts, T = 10.0, 0.1, 7e10, 2.7e3, 6.0, 15.0, 20.0
A, I, c = d * d, d**4 / 12, 2 * np.pi / Ts
x = poly([0, 1])
f = [x**k for k in range(2, 10)]
integral = lambda p: p.integ()(1.0) - p.integ()(0.0)
matrix = lambda g: np.array([[integral(g(a, b)) for b in f] for a in f])
M = r * A * L * matrix(lambda a, b: a * b)
K = E * I / L**3 * matrix(lambda a, b: a.deriv(2) * b.deriv(2))
G = r * A * L * matrix(lambda a, b: (1 - x * x) / 2 * a.deriv() * b.deriv())
S = matrix(lambda a, b: a.deriv() * b.deriv()) / L
F = r * A * L * L * np.array([integral(a * x) for a in f])
#modes at rest, for a well conditioned system
w2, V = eigh(K, M)
G, S, F, tip = V.T @ G @ V, V.T @ S @ V, V.T @ F, V.sum(axis=0)
rate = lambda t: W / Ts * (t - np.sin(c * t) / c) if t < Ts else W
spin = lambda t: W / Ts * (1 - np.cos(c * t)) if t < Ts else 0
n = len(f)
def system(t, y):
	q, w = y[:n], rate(t)
	return np.r_[y[n:], -w2 * q - w * w * (G @ q - q) - spin(t) * F]
t = np.linspace(0, T, 2001)
q = solve_ivp(system, (0, T), np.zeros(2 * n), method='Radau', t_eval=t, rtol=1e-8, atol=1e-10).y[:n]
v = tip @ q
u = np.array([r * rate(s)**2 * L**3 / 3 / E for s in t]) - np.einsum('it,ij,jt->t', q, S, q) / 2
np.savetxt('Test/data/Beam 2D/Dynamic Nonlinear/Spin Up/reference.dat', np.c_[t, u, v], fmt='%+.6e')