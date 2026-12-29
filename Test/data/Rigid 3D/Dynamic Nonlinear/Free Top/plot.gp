H = 2.0
J1 = 0.3
J3 = 0.1
q = pi / 6
p = H / J1
w = H * cos(q) * (1 / J3 - 1 / J1)

#position relative to the center of mass, along and across the axis of the top
x1 = 0.3
x2 = 0.2
x3 = -0.3
s1 = sin(q)
s3 = cos(q)
a = s1 * x1 + s3 * x3
b = s3 * x1 - s1 * x3
y1(t) = s1 * a + s3 * (b * cos(w * t) - x2 * sin(w * t))
y2(t) = b * sin(w * t) + x2 * cos(w * t)
u1(t) = 1.0 * t + cos(p * t) * y1(t) - sin(p * t) * y2(t) - x1
u2(t) = 0.5 * t + sin(p * t) * y1(t) + cos(p * t) * y2(t) - x2
u3(t) = s3 * a - s1 * (b * cos(w * t) - x2 * sin(w * t)) - x3

set grid
set samples 100
set key above
set xrange [0 : 2]
set xlabel "t"
set ylabel "u"

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"
set style line 3 linecolor rgb "#ff00ff"

plot\
	u1(x) with points linestyle 1 pointtype 7 title 'u_1 - Analytic',\
	u2(x) with points linestyle 2 pointtype 7 title 'u_2 - Analytic',\
	u3(x) with points linestyle 3 pointtype 7 title 'u_3 - Analytic',\
	'Test/data/Rigid 3D/Dynamic Nonlinear/Free Top/data.txt' using ($19) : ($10) with lines linestyle 1 title 'u_1 - Numeric',\
	'Test/data/Rigid 3D/Dynamic Nonlinear/Free Top/data.txt' using ($19) : ($13) with lines linestyle 2 title 'u_2 - Numeric',\
	'Test/data/Rigid 3D/Dynamic Nonlinear/Free Top/data.txt' using ($19) : ($16) with lines linestyle 3 title 'u_3 - Numeric'