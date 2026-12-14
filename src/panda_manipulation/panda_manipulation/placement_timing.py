"""Rest-to-rest time proposals for fixed Panda joint curves; not an execution authorization."""
from math import ceil

import numpy as np
from scipy.integrate import cumulative_trapezoid
from scipy.interpolate import CubicSpline
from scipy.optimize import minimize_scalar
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .carry_time_law import ARM, set_time


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def progress(u,cruise):
    if not cruise:
        return u**3*(10+u*(-15+6*u)),30*u**2*(1-u)**2,60*u*(1-u)*(1-2*u),60-360*u+360*u**2
    e=.15 if cruise is True else float(cruise)
    _require(.015<=e<=.35,'unregistered ramp range')
    w=np.minimum(1.,np.minimum(u,1-u)/e);v=1/(1-e)
    approach=v*e*(w**3-.5*w**4)
    h=np.where(u<e,approach,np.where(u>1-e,1-approach,v*(u-e/2)))
    return (h,v*w**2*(3-2*w),np.sign(.5-u)*v*6*w*(1-w)/e,
            np.where(w<1,v*(6-12*w)/e**2,0.))


def samples(curve,a,b,u,cruise=False):
    h,d,dd,ddd=progress(u,cruise)
    d,dd,ddd=[v*(b-a) for v in (d,dd,ddd)]
    x=a+(b-a)*h;v=curve(x,1);acc=curve(x,2)
    return curve(x),v*d[:,None],acc*d[:,None]**2+v*dd[:,None],(
        curve(x,3)*d[:,None]**3+3*acc*(d*dd)[:,None]+v*ddd[:,None])


def make_stage(curve,a,b,caps,cruise=False):
    caps=np.asarray(caps)
    _require(caps.shape==(7,3) and np.isfinite(caps).all() and caps.min()>0 and np.isfinite([a,b]).all() and a<b,
             'invalid Panda stage limits or interval')
    _,v,acc,jerk=samples(curve,a,b,np.linspace(0,1,1025),cruise)
    scale=max(np.max(abs(v)/caps[:,0]),np.sqrt(np.max(abs(acc)/caps[:,1])),np.cbrt(np.max(abs(jerk)/caps[:,2])))
    # The derivative grid proposes a time law; only the separate native checker can accept the serialized spline.
    _require(np.isfinite(scale),'nonfinite stage demand')
    intervals=ceil(scale*1.02/.04)
    _require(0<intervals<=750,f'proposed time law needs {intervals*.04:.2f} s; stage cap is 30 s')
    duration=intervals*.04;qs,vs,accs,_=samples(curve,a,b,np.linspace(0,1,intervals+1),cruise)
    path=JointTrajectory(joint_names=list(ARM))
    for k,(q,vel,ac) in enumerate(zip(qs,vs/duration,accs/duration**2,strict=True)):
        p=JointTrajectoryPoint(positions=q.tolist(),velocities=vel.tolist(),accelerations=ac.tolist())
        set_time(p,k*40_000_000);path.points.append(p)
    return path,duration


class TravelCoordinate:
    def __init__(self,curve,a,b,velocity):
        x=np.linspace(a,b,257);v=np.asarray(velocity)
        _require(a<b and v.shape==(7,) and np.isfinite(v).all() and v.min()>0,'invalid rate coordinate')
        demand=np.linalg.norm(curve(x,1)/v,ord=8,axis=1)
        _require(np.isfinite(demand).all() and demand.max()>0,'degenerate joint path')
        u=cumulative_trapezoid(np.maximum(demand,.001*demand.max()),x,initial=0);u/=u[-1]
        _require(np.all(np.diff(u)>0),'invalid travel coordinate')
        self.path=curve;self.inv=CubicSpline(u,x)
        # Certify positive progress also between samples, at every quadratic derivative extremum.
        c=self.inv.c;h=np.diff(u)
        t=np.divide(-c[1],3*c[0],out=np.zeros_like(h),where=c[0]!=0)
        m=np.clip(t,0,h)
        _require(all(np.all((3*c[0]*z+2*c[1])*z+c[2]>0) for z in (np.zeros_like(h),h,m)),'nonmonotone inverse')

    def __call__(self,u,order=0):
        x=self.inv(u);f=self.path
        if order==0:return f(x)
        dx=self.inv(u,1)[:,None]
        if order==1:return f(x,1)*dx
        dd=self.inv(u,2)[:,None]
        if order==2:return f(x,2)*dx**2+f(x,1)*dd
        if order==3:return f(x,3)*dx**3+3*f(x,2)*dx*dd+f(x,1)*self.inv(u,3)[:,None]
        raise ValueError('unsupported derivative order')


def rate_stage(curve,a,b,caps):
    mapped=TravelCoordinate(curve,a,b,caps[:,0]);u=np.linspace(0,1,1025)
    def bound(ramp):
        _,v,acc,j=samples(mapped,0.,1.,u,ramp)
        return max(np.max(abs(v)/caps[:,0]),np.sqrt(np.max(abs(acc)/caps[:,1])),np.cbrt(np.max(abs(j)/caps[:,2])))
    opt=minimize_scalar(bound,bounds=(.02,.35),method='bounded',options={'xatol':.001,'maxiter':20})
    ramp=min((.02,.15,.35,float(opt.x)),key=bound)
    path,duration=make_stage(mapped,0.,1.,caps,ramp)
    return path,duration
