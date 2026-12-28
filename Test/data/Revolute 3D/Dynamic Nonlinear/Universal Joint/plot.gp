set grid
set key above
set xlabel "t"
set ylabel "u"

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"

plot\
	'Test/data/Revolute 3D/Dynamic Nonlinear/Universal Joint/published.dat' using ($1) : ($2) with points linestyle 1 pointtype 7 title 'u_2 - Jelenic and Crisfield (2001)',\
	'Test/data/Revolute 3D/Dynamic Nonlinear/Universal Joint/published.dat' using ($1) : ($3) with points linestyle 2 pointtype 7 title 'u_3 - Jelenic and Crisfield (2001)',\
	'Test/data/Revolute 3D/Dynamic Nonlinear/Universal Joint/data.txt' using ($7) : ($1) with lines linestyle 1 title 'u_2 - Numeric',\
	'Test/data/Revolute 3D/Dynamic Nonlinear/Universal Joint/data.txt' using ($7) : ($4) with lines linestyle 2 title 'u_3 - Numeric'