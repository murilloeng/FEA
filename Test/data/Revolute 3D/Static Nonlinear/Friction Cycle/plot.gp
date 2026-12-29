A = 4.00
k = 2.00
my = 1.00
ks = k / (k + 1)
q(t) = A * sin(4 * pi * t)
min(a, b) = a < b ? a : b
max(a, b) = a > b ? a : b
p(t) = 2 * t - floor(2 * t)
m(t) = t < 0.125 ? min(ks * q(t), my) : p(t) > 0.25 && p(t) < 0.75 ? max(my - ks * (A - q(t)), -my) : min(-my + ks * (A + q(t)), my)

set grid
set parametric
set samples 200
set key above
set trange [0 : 1]
set yrange [-1.2 : 1.2]
set xlabel "Rotation"
set ylabel "Moment"

set style line 1 linecolor rgb "#ff0000"

plot\
	q(t), m(t) with points linestyle 1 pointtype 7 title 'Analytic',\
	'Test/data/Revolute 3D/Static Nonlinear/Friction Cycle/data.txt' using (q($3)) : ($1) with lines linestyle 1 title 'Numeric'