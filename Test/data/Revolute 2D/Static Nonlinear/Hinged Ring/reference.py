#!/usr/bin/env python3
# Exact large-deflection response of a circular ring with two hinges, pulled apart by P at the hinges;
# inextensible elastica, no shear.
#
# By symmetry a quarter is enough: from the upper hinge A (on the vertical axis, zero moment, vertical
# force P / 2, no horizontal force) to the side point B (on the horizontal axis), whose rotation is
# zero. Going from A to B with tangent angle phi (unit R and EI, lambda = P R^2 / (2 EI), so the
# quarter carries lambda):
# phi' = -1 + lambda x, x' = cos(phi), y' = sin(phi), phi(B) = -pi / 2
# and the unknown slope phi(A) is found by shooting, following the load from zero.
#
# column 1: displacement of the hinge along the load / R
# column 2: inward displacement of the side point / R
# column 3: rotation of the right half at the upper hinge
#
# usage: python3 reference.py (writes reference.dat; columns: lambda, then the three quantities above)

import os
import numpy as np
from scipy.integrate import solve_ivp
from scipy.optimize import newton

here = os.path.dirname(os.path.abspath(__file__))

def quarter(q, phi0):
	rhs = lambda t, z: [-1 + q * z[1], np.cos(z[0]), np.sin(z[0])]
	return solve_ivp(rhs, [0, np.pi / 2], [phi0, 0, 0], rtol=1e-12, atol=1e-14).y[:, -1]

phi = 0.0
with open(os.path.join(here, "reference.dat"), "w") as file:
	for i, q in enumerate(np.linspace(0, 10, 201)):
		phi = newton(lambda p: quarter(q, p)[0] + np.pi / 2, phi, tol=1e-13, maxiter=100)
		_, x, y = quarter(q, phi)
		if i % 5 == 0:
			file.write("%+.8e %+.8e %+.8e %+.8e\n" % (q, -y - 1, 1 - x, phi))
