"""Explicitly revised paired waypoints, not automatic Cartesian obstacle detours."""
import numpy as np
START=np.array([.3,0.,0.,0.,0.,0.,-2.4,0.,0.,0.,0.,0.])
GOAL=np.array([2.4,0.,0.,0.,0.,0.,-.3,0.,0.,0.,0.,0.])
BEND=np.array([-.2,-.6,-1.,1.,0.])
def lifted(base,fraction=1.):
 q=np.array(base,copy=True);q[1:6]=fraction*BEND;q[7:12]=fraction*BEND;return q
LIFT=[lifted(START,t) for t in [1/3,2/3,1.]]
REVISED=LIFT+[lifted((1-t)*START+t*GOAL) for t in np.linspace(1/6,1.,6)]+[lifted(GOAL,t) for t in [2/3,1/3,0.]]
BLOCKED_ENV=[(1-t)*START+t*GOAL for t in np.linspace(.05,.25,5)]
MID=.5*(START+GOAL)
BLOCKED_ROBOT=LIFT+[lifted((1-t)*START+t*GOAL) for t in [1/6,2/6,.5]]+[lifted(MID,t) for t in [2/3,1/3,0.]]
