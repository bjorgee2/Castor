"""GPS constants (IS-GPS-200)."""
import math

CLIGHT = 299792458.0
F1 = 1575.42e6
F2 = 1227.60e6
LAM1 = CLIGHT / F1
LAM2 = CLIGHT / F2
GAMMA = (F1 / F2) ** 2                 # L1/L2 ionospheric scale
LAM_WL = CLIGHT / (F1 - F2)            # widelane  ~86.2 cm
LAM_NL = CLIGHT / (F1 + F2)            # narrowlane ~10.7 cm
K_WL_IF = CLIGHT * F2 / (F1 ** 2 - F2 ** 2)  # widelane term in the iono-free ambiguity
MU = 3.9860050e14
OMGE = 7.2921151467e-5
PI = 3.1415926535898                   # GPS semicircle constant
RANGE_MS = CLIGHT * 0.001              # metres per millisecond
WEEK = 604800.0
D2R = math.pi / 180.0
