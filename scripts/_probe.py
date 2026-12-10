import sys
print("python", sys.version.split()[0])
try:
    import numpy
    print("numpy", numpy.__version__)
except Exception as e:
    print("numpy MISSING", e)
try:
    import scipy
    print("scipy", scipy.__version__)
    from scipy.spatial import cKDTree
    print("cKDTree OK")
except Exception as e:
    print("scipy MISSING", e)
