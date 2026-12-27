set grid
set key above
set xlabel "t"
set ylabel "u"

set style line 1 linecolor rgb "#000000"
set style line 2 linecolor rgb "#0000ff"
set style line 3 linecolor rgb "#ff0000"

plot\
	'Test/data/Beam 3D/Dynamic Nonlinear/Flexible Beam With Disks/published.dat' using ($1) : ($2) with points linestyle 1 pointtype 7 title 'u_1 - Le (2013)',\
	'Test/data/Beam 3D/Dynamic Nonlinear/Flexible Beam With Disks/published.dat' using ($1) : ($3) with points linestyle 2 pointtype 7 title 'u_2 - Le (2013)',\
	'Test/data/Beam 3D/Dynamic Nonlinear/Flexible Beam With Disks/published.dat' using ($1) : ($4) with points linestyle 3 pointtype 7 title 'u_3 - Le (2013)',\
	'Test/data/Beam 3D/Dynamic Nonlinear/Flexible Beam With Disks/data.txt' using ($10) : ($1) with lines linestyle 1 title 'u_1 - Numeric',\
	'Test/data/Beam 3D/Dynamic Nonlinear/Flexible Beam With Disks/data.txt' using ($10) : ($4) with lines linestyle 2 title 'u_2 - Numeric',\
	'Test/data/Beam 3D/Dynamic Nonlinear/Flexible Beam With Disks/data.txt' using ($10) : ($7) with lines linestyle 3 title 'u_3 - Numeric'