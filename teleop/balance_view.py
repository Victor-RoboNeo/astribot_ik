"""Display a labelled, shifted CoM/support diagram, without head tracking."""
import itertools
import json
from pathlib import Path

import mujoco
import numpy as np

from .balance import WHEELS, polygon, relative_com, yaw_frame


class BalanceOverlay:
    def __init__(self, model, config):
        self.model = model
        self.body = model.body('chassis_base').id
        settings = json.loads(Path(config).read_text())
        _, self.A, b = polygon([model.body_pos[model.body(n).id, :2] for n in WHEELS])
        self.b = b-settings['support_margin_m']
        vertices = []
        for i, j in itertools.combinations(range(len(b)), 2):
            pair = self.A[[i,j]]
            if abs(np.linalg.det(pair)) < 1e-10:continue
            p = np.linalg.solve(pair, self.b[[i,j]])
            if np.all(self.A@p <= self.b+1e-9):vertices.append(p)
        self.vertices = polygon(vertices)[0]

    def draw(self, scene, data, reset=True):
        if reset:scene.ngeom = 0
        first = scene.ngeom
        yaw = yaw_frame(self.model, data, self.body)
        center = data.xpos[self.body].copy()
        floor = float(data.geom_xpos[self.model.geom('floor').id, 2])+.012
        vertices = np.c_[self.vertices, np.zeros(len(self.vertices))]@yaw.T+center
        vertices[:,2] = floor
        com = data.subtree_com[self.body].copy()
        projection = com.copy(); projection[2] = floor
        safe = np.min(self.b-self.A@relative_com(self.model, data, self.body)) >= 0
        color = [0.1,.9,.25,1.] if safe else [1.,.15,.1,1.]
        # The chassis shell occludes its own support polygon even with mesh
        # alpha. Shift the entire diagram equally, keeping the physical relative
        # distances unchanged, and label it explicitly as an offset view.
        shift = yaw @ np.array([0.,-.65,0.])
        vertices += shift; com += shift; projection += shift
        def line(a,b,color,radius=.003):
            if scene.ngeom >= scene.maxgeom:return
            g = scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(g,mujoco.mjtGeom.mjGEOM_CAPSULE,np.zeros(3),np.zeros(3),np.eye(3).ravel(),np.array(color,dtype=np.float32))
            mujoco.mjv_connector(g,mujoco.mjtGeom.mjGEOM_CAPSULE,radius,a,b)
            scene.ngeom += 1
        for a,b in zip(vertices,np.roll(vertices,-1,axis=0)):line(a,b,[.1,.8,1.,1.])
        line(com,projection,color,.002)
        for position in (com,projection):
            if scene.ngeom >= scene.maxgeom:break
            mujoco.mjv_initGeom(scene.geoms[scene.ngeom],mujoco.mjtGeom.mjGEOM_SPHERE,
                np.full(3,.013),position,np.eye(3).ravel(),np.array(color,dtype=np.float32))
            if position is com:
                scene.geoms[scene.ngeom].label = 'CoM / support (offset view)'
            scene.ngeom += 1
        for g in scene.geoms[first:scene.ngeom]:
            g.category = mujoco.mjtCatBit.mjCAT_DECOR
