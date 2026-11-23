"""Soft EEF-to-torso springs; never alter world hand targets or joint limits."""
import mink
import mujoco
import numpy as np


class EEFRelativeSpring(mink.Task):
    """Cartesian displacement in the torso frame, independent of tool rotation.

    Stiffness is small near the comfortable position and grows smoothly away
    from it. A low hand target can lower the torso; returning the hands then
    pulls the torso up instead of spending all the motion on shoulder/elbow.
    """
    def __init__(self, model, site, torso, cost, softness):
        super().__init__(np.asarray(cost,dtype=float))
        self.site=model.site(site).id
        self.torso=model.body(torso).id
        self.softness=float(softness)
        self.reference=np.zeros(3)

    def relative_position(self, configuration):
        d=configuration.data
        rotation=d.xmat[self.torso].reshape(3,3)
        return rotation.T@(d.site_xpos[self.site]-d.xpos[self.torso])

    def set_reference(self, configuration):
        self.reference=self.relative_position(configuration).copy()

    def raw_error(self, configuration):
        return self.relative_position(configuration)-self.reference

    def compute_error(self, configuration):
        error=self.raw_error(configuration)
        ratio2=(error/self.softness)**2
        return error*ratio2/(1.+ratio2)

    def compute_jacobian(self, configuration):
        m,d=configuration.model,configuration.data
        site_j=np.zeros((3,m.nv));torso_j=np.zeros_like(site_j);rotation_j=np.zeros_like(site_j)
        mujoco.mj_jacSite(m,d,site_j,None,self.site)
        mujoco.mj_jacBody(m,d,torso_j,rotation_j,self.torso)
        offset=d.site_xpos[self.site]-d.xpos[self.torso]
        x,y,z=offset
        skew=np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])
        relative_j=d.xmat[self.torso].reshape(3,3).T@(site_j-torso_j+skew@rotation_j)
        ratio2=(self.raw_error(configuration)/self.softness)**2
        derivative=ratio2/(1.+ratio2)+2.*ratio2/(1.+ratio2)**2
        return derivative[:,None]*relative_j
