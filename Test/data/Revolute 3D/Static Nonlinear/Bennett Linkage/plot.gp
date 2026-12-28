L = 1.00
c = 0.10
p = 0.50
q(x) = L * sqrt((L * L - x * x) * c / (x * x + (L * L - x * x) * c))
h(x) = sqrt(L * L - x * x - q(x) * q(x))
f(x) = (q(p) - q(x)) * L**4 * c * x / q(x) / (x * x + (L * L - x * x) * c)**2

set grid
set samples 40
set key above
set xrange [p : L]
set xlabel "p"

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"
set style line 3 linecolor rgb "#ff00ff"

plot\
	[p : 0.98] q(x) with points linestyle 1 pointtype 7 title 'q - Analytic',\
	[p : 0.98] h(x) with points linestyle 2 pointtype 7 title 'h - Analytic',\
	[p : 0.98] f(x) with points linestyle 3 pointtype 7 title 'Force - Analytic',\
	'Test/data/Revolute 3D/Static Nonlinear/Bennett Linkage/data.txt' using (p + $1) : (q(p) + $2) with lines linestyle 1 title 'q - Numeric',\
	'Test/data/Revolute 3D/Static Nonlinear/Bennett Linkage/data.txt' using (p + $1) : (h(p) - $3) with lines linestyle 2 title 'h - Numeric',\
	'Test/data/Revolute 3D/Static Nonlinear/Bennett Linkage/data.txt' using (p + $1) : ($4) with lines linestyle 3 title 'Force - Numeric'