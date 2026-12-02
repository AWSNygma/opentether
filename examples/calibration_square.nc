%
(calibration_square)
(Machine)
(  vendor: OpenTether)
(  description: Generic grbl)
(T1  D=3.175 CR=0. - ZMIN=-1.5 - flat end mill)
G90 G94
G17
G21
(When using Fusion for Personal Use, the feedrate of rapid moves is reduced.)

(2D Contour1)
T1
S18000 M3
G54
G0 X10. Y20.
Z15.
Z5.
G1 Z1. F300.
Z-0.75
X20. F1200.
X120.
Y120.
X20.
Y20.
G3 X15. Y15. I0 J-5.
G0 Z5.
X10. Y20.
G1 Z1. F300.
Z-1.5
X20. F1200.
X120.
Y120.
X20.
Y20.
G3 X15. Y15. I0 J-5.
G0 Z5.
X10. Y20.

(2D Contour2 - 50 mm circle)
Z15.
X210. Y65.
Z5.
G1 Z1. F300.
Z-0.75
G3 X215. Y70. I0 J5. F1200.
X190. Y95. I-25. J0
X165. Y70. I0 J-25.
X190. Y45. I25. J0
X215. Y70. I0 J25.
X210. Y75. I-5. J0
G0 Z5.
Y65.
G1 Z1. F300.
Z-1.5
G3 X215. Y70. I0 J5. F1200.
X190. Y95. I-25. J0
X165. Y70. I0 J-25.
X190. Y45. I25. J0
X215. Y70. I0 J25.
X210. Y75. I-5. J0
G0 Z5.
Y65.

(Trace1 - scale check: 200 mm lines in X and Y with end ticks)
Z15.
X20. Y150.
Z5.
G1 Z-0.5 F300.
X220. F1200.
G0 Z5.
X20. Y145.
G1 Z-0.5 F300.
Y155. F1200.
G0 Z5.
X220. Y145.
G1 Z-0.5 F300.
Y155. F1200.
G0 Z5.
X250. Y20.
G1 Z-0.5 F300.
Y220. F1200.
G0 Z5.
X245. Y20.
G1 Z-0.5 F300.
X255. F1200.
G0 Z5.
X245. Y220.
G1 Z-0.5 F300.
X255. F1200.
G0 Z5.
Z15.

M5
G28 G91 Z0.
G90
G28 G91 X0. Y0.
G90
M30
%
