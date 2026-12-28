H = 0.30
R = 1.00
L = sqrt(H * H + R * R)
c(u) = sqrt(L * L - (H + u) * (H + u))
f(u) = 4 * (c(u) - R) * (H + u) / c(u) / R

set grid
set samples 60
set key above
set ylabel "P / K / R"
set xlabel "- u_2 / R"

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"

plot\
	'Test/data/Revolute 2D/Static Nonlinear/Three Hinged Arch/data.txt' using (-$1) : ($2) with lines linestyle 1 title 'Numeric',\
	f(-x) with points linestyle 2 pointtype 7 title 'Analytic'