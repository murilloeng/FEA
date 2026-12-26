set grid
set key above
set xlabel "t (s)"

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"
set style line 3 linecolor rgb "#008000"

set multiplot layout 3, 1
plot\
	'Test/data/Truss 3D/Dynamic Nonlinear/Tumbling Body/reference.dat' every 10 using ($1) : ($2) with points linestyle 1 pointtype 7 pointsize 0.5 title 'u_1 (m) - Reference',\
	'Test/data/Truss 3D/Dynamic Nonlinear/Tumbling Body/data.txt' using ($10) : ($1) with lines linestyle 1 title 'u_1 (m) - Numeric'
plot\
	'Test/data/Truss 3D/Dynamic Nonlinear/Tumbling Body/reference.dat' every 10 using ($1) : ($3) with points linestyle 2 pointtype 7 pointsize 0.5 title 'u_2 (m) - Reference',\
	'Test/data/Truss 3D/Dynamic Nonlinear/Tumbling Body/data.txt' using ($10) : ($4) with lines linestyle 2 title 'u_2 (m) - Numeric'
plot\
	'Test/data/Truss 3D/Dynamic Nonlinear/Tumbling Body/reference.dat' every 10 using ($1) : ($4) with points linestyle 3 pointtype 7 pointsize 0.5 title 'u_3 (m) - Reference',\
	'Test/data/Truss 3D/Dynamic Nonlinear/Tumbling Body/data.txt' using ($10) : ($7) with lines linestyle 3 title 'u_3 (m) - Numeric'