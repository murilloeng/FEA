a = pi / 4
q(x) = atan2(cos(a) * sin(x), cos(x))
f(x) = q(x) * cos(a) / (cos(x)**2 + (cos(a) * sin(x))**2)

set grid
set samples 40
set key above
set xrange [0 : pi]
set xlabel "Rotation of the first shaft"

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"

plot\
	f(x) with points linestyle 1 pointtype 7 title 'Torque - Analytic',\
	q(x) with points linestyle 2 pointtype 7 title 'Rotation of the second shaft - Analytic',\
	'Test/data/Revolute 3D/Static Nonlinear/Cardan Joint/data.txt' using ($1) : ($3) with lines linestyle 1 title 'Torque - Numeric',\
	'Test/data/Revolute 3D/Static Nonlinear/Cardan Joint/data.txt' using ($1) : ($2 / cos(a)) with lines linestyle 2 title 'Rotation of the second shaft - Numeric'