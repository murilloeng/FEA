set grid
set key above
set xlabel "t"

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"
set style line 3 linecolor rgb "#ff00ff"

plot\
	'Test/data/Revolute 2D/Dynamic Nonlinear/Slider Crank/reference.dat' using ($1) : ($2 / 10) with points linestyle 1 pointtype 7 title 'Crank rotation / 10 - Analytic',\
	'Test/data/Revolute 2D/Dynamic Nonlinear/Slider Crank/reference.dat' using ($1) : ($3) with points linestyle 2 pointtype 7 title 'Rod rotation - Analytic',\
	'Test/data/Revolute 2D/Dynamic Nonlinear/Slider Crank/reference.dat' using ($1) : ($4) with points linestyle 3 pointtype 7 title 'Slider - Analytic',\
	'Test/data/Revolute 2D/Dynamic Nonlinear/Slider Crank/data.txt' using ($10) : ($1 / 10) with lines linestyle 1 title 'Crank rotation / 10 - Numeric',\
	'Test/data/Revolute 2D/Dynamic Nonlinear/Slider Crank/data.txt' using ($10) : ($4) with lines linestyle 2 title 'Rod rotation - Numeric',\
	'Test/data/Revolute 2D/Dynamic Nonlinear/Slider Crank/data.txt' using ($10) : ($7) with lines linestyle 3 title 'Slider - Numeric'