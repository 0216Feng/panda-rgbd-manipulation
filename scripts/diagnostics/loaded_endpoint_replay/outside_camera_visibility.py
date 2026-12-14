"""Rank proposals by camera-to-box rays through robot geometry; never replace measured RGB-D."""
from pathlib import Path
from xml.etree import ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation


def transform(xyz,rpy):
    frame=np.eye(4);frame[:3,:3]=Rotation.from_euler('xyz',rpy).as_matrix();frame[:3,3]=xyz
    return frame


def origin(item):
    e=item.find('origin')
    return transform(*([float(x) for x in e.get(k,'0 0 0').split()] if e is not None else [0.,0.,0.] for k in ('xyz','rpy')))


def box_triangles(dim):
    v=np.asarray([[i,j,k] for i in (-1,1) for j in (-1,1) for k in (-1,1)])*dim/2
    sides=[[0,1,3,2],[4,5,7,6],[0,1,5,4],[2,3,7,6],[0,2,6,4],[1,3,7,5]]
    return v[np.asarray([tri for a,b,c,d in sides for tri in ((a,b,c),(a,c,d))])]


def triangles(c):
    mesh=c.find('geometry/mesh')
    if mesh is None:
        xyz=np.fromstring(c.find('geometry/box').get('size'),sep=' ')
        pts=box_triangles(xyz)
    else:
        if 'scale' in mesh.attrib or not mesh.get('filename').startswith('file:///opt/ros/jazzy/'):
            raise ValueError('unsupported collision mesh')
        raw=Path(mesh.get('filename').removeprefix('file://')).read_bytes()
        n=int.from_bytes(raw[80:84],'little')
        if not 0<n<=100000 or len(raw)!=84+50*n:raise ValueError('invalid binary STL')
        dt=np.dtype([('norm','<f4',3),('vertices','<f4',(3,3)),('attr','<u2')])
        pts=np.frombuffer(raw,offset=84,dtype=dt)['vertices'].astype(float)
    f=origin(c)
    return pts@f[:3,:3].T+f[:3,3]


def ray_hits(camera,ends,faces):
    """Nearest two-sided triangle hit strictly inside each segment, in segment units."""
    near=np.full(len(ends),np.inf)
    low=np.minimum(camera,ends.min(axis=0));high=np.maximum(camera,ends.max(axis=0))
    faces=faces[np.all((faces.max(axis=1)>=low)&(faces.min(axis=1)<=high),axis=1)]
    if not len(faces):return near
    v=faces[:,0];e=faces[:,1]-v;f=faces[:,2]-v;s=camera-v;q=np.cross(s,e)
    numerator=np.einsum('ij,ij->i',f,q)
    for idx,d in enumerate(ends-camera):
        p=np.cross(d,f);det=np.einsum('ij,ij->i',e,p)
        inv=np.divide(1.,det,out=np.zeros_like(det),where=np.abs(det)>1e-12)
        u=np.einsum('ij,ij->i',s,p)*inv;w=np.einsum('j,ij->i',d,q)*inv;t=numerator*inv
        valid=(np.abs(det)>1e-12)&(u>=0)&(w>=0)&(u+w<=1)&(t>0)&(t<1)
        if valid.any():near[idx]=t[valid].min()
    return near


class Visibility:
    def __init__(self,xml,fk,world,admission,center):
        urdf=ET.fromstring(xml);self.fk=fk;self.meshes={}
        model=ET.parse(world).getroot().find("./world/model[@name='overhead_camera']")
        rgb=model.find("./link/sensor[@name='rgb_camera']")
        if rgb is None or model.find('link/pose') is not None or rgb.find('pose') is not None:raise ValueError('unexpected camera mount')
        self.camera=np.asarray(list(map(float,model.findtext('pose').split()))[:3])-admission['expected_geometry']['base_translation_world']
        box,=[r for r in admission['expected_geometry']['boxes'] if r['id']=='target_cube']
        size=np.array(box['size'])
        offsets=(np.arange(17)+.5)/17-.5
        self.ends=np.asarray(center)+np.array([[x*size[0],y*size[1],size[2]/2] for x in offsets for y in offsets])
        self.fingers={}
        for j in urdf.findall('joint'):
            if j.get('name') not in ('panda_finger_joint1','panda_finger_joint2'):continue
            if j.find('parent').get('link')!='panda_hand' or j.get('type')!='prismatic':raise ValueError('unexpected finger mount')
            self.fingers[j.find('child').get('link')]=(origin(j),np.fromstring(j.find('axis').get('xyz'),sep=' '),j.get('name'))
        for link in urdf.findall('link'):
            name=link.get('name');cols=link.findall('collision')
            if cols and (name in self.fingers or name=='panda_hand' or name in [f'panda_link{i}' for i in range(8)]):
                self.meshes[name]=np.concatenate([triangles(c) for c in cols])
        if len(self.fingers)!=2 or len(self.meshes)!=11:raise ValueError('incomplete Panda geometry')

    def estimate(self,q,fingers):
        def link(name):
            if name=='panda_link0':return np.eye(4)
            if name in self.fingers:
                mount,axis,joint=self.fingers[name];motion=np.eye(4);motion[:3,3]=axis*fingers[joint]
                return link('panda_hand')@mount@motion
            f=np.eye(4);f[:3]=np.asarray(self.fk.link_matrix(q,name)).reshape(3,4);return f
        names=list(self.meshes);hits=[]
        for name in names:
            f=link(name);pts=self.meshes[name]@f[:3,:3].T+f[:3,3]
            hits.append(ray_hits(self.camera,self.ends,pts))
        hits=np.asarray(hits);blocked=np.isfinite(hits.min(axis=0));nearest=hits.argmin(axis=0)
        return dict(rays=len(blocked),visible_fraction=float(1-blocked.mean()),
                    first_hits={n:int(((nearest==i)&blocked).sum()) for i,n in enumerate(names) if ((nearest==i)&blocked).any()})
