set grid
set key above
set xlabel "{/Symbol l}"

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"
set style line 3 linecolor rgb "#ff00ff"

plot\
	'Test/data/Revolute 2D/Static Nonlinear/Hinged Ring/reference.dat' using ($1) : ($2) with points linestyle 1 pointtype 7 title 'Hinge - Analytic',\
	'Test/data/Revolute 2D/Static Nonlinear/Hinged Ring/reference.dat' using ($1) : ($3) with points linestyle 2 pointtype 7 title 'Side - Analytic',\
	'Test/data/Revolute 2D/Static Nonlinear/Hinged Ring/reference.dat' using ($1) : ($4) with points linestyle 3 pointtype 7 title 'Rotation - Analytic',\
	'Test/data/Revolute 2D/Static Nonlinear/Hinged Ring/data.txt' using ($4) : ($1) with lines linestyle 1 title 'Hinge - Numeric',\
	'Test/data/Revolute 2D/Static Nonlinear/Hinged Ring/data.txt' using ($4) : ($2) with lines linestyle 2 title 'Side - Numeric',\
	'Test/data/Revolute 2D/Static Nonlinear/Hinged Ring/data.txt' using ($4) : ($3) with lines linestyle 3 title 'Rotation - Numeric'