"""Local slide-pin load experiment. Force and material values are hypothetical."""
import numpy as np,json,math
from .source import OUT

def bend(force,E=1500.,n=40,diameter=5.,span=(40.52+44.6)/2-(.7+3.48)/2):
    # Default case uses the support lines at the centre of each shin wall.
    assert n>0 and not n%2
    dx=span/n
    inertia=math.pi*diameter**4/64
    K=np.zeros((2*n+2,2*n+2))
    element=E*inertia/dx**3*np.array([[12,6*dx,-12,6*dx],[6*dx,4*dx**2,-6*dx,2*dx**2],
         [-12,-6*dx,12,-6*dx],[6*dx,2*dx**2,-6*dx,4*dx**2]])
    for i in range(n):
        j=slice(2*i,2*i+4)
        K[j,j]+=element
    f=np.zeros(len(K));f[n]=force
    free=np.ones(len(f),bool);free[[0,2*n]]=False
    u=np.zeros(len(f))
    u[free]=np.linalg.solve(K[np.ix_(free,free)],f[free])
    r=K@u-f
    assert np.allclose(r[[0,2*n]],-force/2)
    exact=force*span**3/(48*E*inertia)
    assert abs(u[n]-exact)<1e-7
    moment=(element@u[n-2:n+2])[3]
    assert abs(abs(moment)-force*span/4)<1e-5
    return dict(central_N=force,diameter_mm=diameter,span_mm=span,E_MPa=E,elements=n,
                peak_bending_MPa=abs(moment)*diameter/(2*inertia),
                center_deflection_mm=u[n],analytic_mm=exact)
def cantilever(force,diameter,arm,E=1500.):
    """One transverse point load at an assumed offset from a clamped root."""
    inertia=math.pi*diameter**4/64
    return dict(force_N=force,lever_mm=arm,diameter_mm=diameter,assumed_E_MPa=E,
                root_bending_MPa=force*arm*diameter/(2*inertia),
                tip_deflection_mm=force*arm**3/(3*E*inertia),
                average_shear_MPa=force/(math.pi*diameter**2/4))

def scenarios():
    # Pure PLA+ (E = 3,300 MPa) & stiffened Ø7.4 mm cab ram (with internal M3 steel rod equivalent E_eff = 12,000 MPa).
    return {
            'elbow_cross_pin':[bend(f,E=3300.,diameter=3.64,span=20.3) for f in (2,5,10)],
            'arm_slide':[cantilever(f,10.4,47,E=3300.) for f in (1,2,5)],
            'shin_latch':[cantilever(f,4.8,13.56,E=3300.) for f in (5,10,20)],
            'extended_roof_pla':[cantilever(f,7.40,51,E=3300.) for f in (1,2,5)],
            'extended_roof_m3_core':[cantilever(f,7.40,51,E=12000.) for f in (1,2,5)]}

if __name__=='__main__':
    result=[bend(f) for f in [5.,10.,20.]]
    print(result[1])
    (OUT/'checks'/'pin_load.json').write_text(json.dumps(result,indent=2))
    (OUT/'checks'/'hardware_loads.json').write_text(json.dumps(scenarios(),indent=2))
