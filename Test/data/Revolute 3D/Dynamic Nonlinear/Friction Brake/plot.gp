k = 200
w = 10.0
my = 2.00
p = sqrt(k)
q1 = my / k
t1 = asin(q1 * p / w) / p
w1 = w * cos(p * t1)
t2 = t1 + w1 / my
q2 = q1 + w1**2 / my / 2
q(t) = t < t1 ? w / p * sin(p * t) : t < t2 ? q2 - my * (t2 - t)**2 / 2 : q2 - q1 + q1 * cos(p * (t - t2))

set grid
set samples 400
set key above
set xrange [0 : 6]
set xlabel "t"
set ylabel "u"

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"

plot\
	cos(q(x)) - 1 with points linestyle 1 pointtype 7 title 'u_1 - Analytic',\
	sin(q(x)) - 0 with points linestyle 2 pointtype 7 title 'u_2 - Analytic',\
	'Test/data/Revolute 3D/Dynamic Nonlinear/Friction Brake/data.txt' using ($7) : ($1) with lines linestyle 1 title 'u_1 - Numeric',\
	'Test/data/Revolute 3D/Dynamic Nonlinear/Friction Brake/data.txt' using ($7) : ($4) with lines linestyle 2 title 'u_2 - Numeric'