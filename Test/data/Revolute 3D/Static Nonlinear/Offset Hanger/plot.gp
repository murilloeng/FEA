b = 0.25
d = 0.50
f(x) = x / (d * cos(x) - b * sin(x))

set grid
set samples 40
set key above
set xrange [0 : 0.8]
set xlabel "Rotation of the shaft"
set ylabel "Force"

set style line 1 linecolor rgb "#ff0000"

plot\
	f(x) with points linestyle 1 pointtype 7 title 'Analytic',\
	'Test/data/Revolute 3D/Static Nonlinear/Offset Hanger/data.txt' using (-$1) : ($4) with lines linestyle 1 title 'Numeric'