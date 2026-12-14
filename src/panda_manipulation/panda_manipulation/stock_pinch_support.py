"""Horizontal midpoint of the first two opposed contacts on the stock Panda finger meshes."""
from functools import lru_cache
from hashlib import sha256
from math import isclose,isfinite,pi,sqrt
from pathlib import Path
import struct
from xml.etree import ElementTree as ET

MESH_SHA='2d07a740392f3b9b0816f65d64fff9927d3d57c897870fc4b6ff9c56fff3a0c8'
PALM_SHA='94493e94f30fe940f2c8ca2f155c3bbe67bbff406d3edf5e261670d2f0f6e2ed'


def mesh_vertices(name,digest):
    from ament_index_python.packages import get_package_share_directory
    path=Path(get_package_share_directory('moveit_resources_panda_description'))/'meshes/collision'/name
    b=path.read_bytes()
    if sha256(b).hexdigest()!=digest:raise ValueError('unrecognized stock mesh: '+name)
    n=struct.unpack_from('<I',b,80)[0]
    if len(b)!=84+n*50:raise ValueError('malformed stock STL')
    return {struct.unpack_from('<3f',b,96+i*50+12*j) for i in range(n) for j in range(3)}


@lru_cache(maxsize=1)
def support():
    vertices=mesh_vertices('finger.stl',MESH_SHA)
    # Right finger has the same mesh rotated by pi around Z. Opposed X offsets cancel.
    point,=[v for v in vertices if v[1]==min(p[1] for p in vertices)]
    return dict(mesh_sha256=MESH_SHA,first_contact_finger_xyz_m=point,
                shift_base_x_m=-(.119-.0584-point[2])/sqrt(2))


@lru_cache(maxsize=1)
def palm_clearance():
    """Separating plane in hand Z for the registered 45-degree hand and upright box."""
    from .velocity_limited_descent import MIN_SUFFIX_CLEARANCE
    palm_z=max(v[2] for v in mesh_vertices('hand.stl',PALM_SHA))
    s=support()
    gap=.119+(s['shift_base_x_m']-.025-.040)/sqrt(2)-palm_z
    # Hold X fixed. Each meter of base Z adds cos(45 degrees) to the axial separation.
    dz=max(0.,(MIN_SUFFIX_CLEARANCE+1e-5-gap)*sqrt(2))
    x,_,z=s['first_contact_finger_xyz_m']
    zmid=(.119-.0584-z)/sqrt(2)+dz
    if not (isfinite(dz) and abs(x)/sqrt(2)<.025 and abs(zmid)+abs(x)/sqrt(2)<.040):
        raise ValueError('stock jaw support does not stay on both box faces')
    return dict(mesh_sha256=PALM_SHA,palm_axial_support_m=palm_z,initial_gap_bound_m=gap,
        shift_base_z_m=dz,final_gap_bound_m=gap+dz/sqrt(2),
        finger_support_margin_to_box_top_m=.040-zmid-abs(x)/sqrt(2))


def verify_palm(xml):
    link=ET.fromstring(xml).find("./link[@name='panda_hand']")
    if link is None or len(link.findall('collision'))!=1:raise ValueError('expected one stock hand collision mesh')
    col=link.find('collision');origin=col.find('origin');mesh=col.find('geometry/mesh')
    if (mesh is None or tuple(map(float,mesh.get('scale','1 1 1').split()))!=(1.,1.,1.) or
            origin is not None and any(float(x)!=0. for k in ('xyz','rpy') for x in origin.get(k,'0 0 0').split())):
        raise ValueError('unexpected hand collision origin/scale')
    from ament_index_python.packages import get_package_share_directory
    expected=Path(get_package_share_directory('moveit_resources_panda_description'))/'meshes/collision/hand.stl'
    if mesh.get('filename') not in ('file://'+str(expected),str(expected),
            'package://moveit_resources_panda_description/meshes/collision/hand.stl'):
        raise ValueError('stock palm mesh binding differs')


def verify_mount(xml, *, contact_profile='stock'):
    from .finger_contact_geometry import FLAT, FINGER_LINKS, configure, validate_profile

    root=ET.fromstring(xml)
    if validate_profile(contact_profile)==FLAT:
        original=ET.canonicalize(ET.tostring(root,encoding='unicode'))
        for name in FINGER_LINKS:
            link=root.find(f"./link[@name='{name}']")
            pad=None if link is None else link.find(f"./collision[@name='{name}_diagnostic_flat_pad']")
            if pad is None:raise ValueError('missing declared flat-pad collision')
            link.remove(pad)
        if ET.canonicalize(configure(ET.tostring(root,encoding='unicode'),FLAT))!=original:
            raise ValueError('flat-pad collision geometry differs from the declared profile')
    for i,side in enumerate(('left','right')):
        name=f'panda_{side}finger'
        joint=root.find(f"./joint[@name='panda_finger_joint{i+1}']")
        link=root.find(f"./link[@name='{name}']")
        if joint is None or link is None or len(link.findall('collision'))!=1:raise ValueError('stock finger required')
        zero=lambda s:tuple(float(v) for v in s.split())
        mount=joint.find('origin')
        origin=link.find('collision/origin')
        rotation=zero(origin.get('rpy','0 0 0')) if origin is not None else (0.,0.,0.)
        mesh=link.find('collision/geometry/mesh')
        if (joint.get('type')!='prismatic' or joint.find('parent').get('link')!='panda_hand'
                or joint.find('child').get('link')!=name or zero(mount.get('xyz'))!=(0.,0.,.0584)
                or zero(mount.get('rpy','0 0 0'))!=(0.,0.,0.) or zero(joint.find('axis').get('xyz'))!=(0.,1.-2*i,0.)
                or (origin is not None and zero(origin.get('xyz','0 0 0'))!=(0.,0.,0.))
                or rotation[:2]!=(0.,0.) or not isclose(rotation[2],i*pi,abs_tol=1e-10) or mesh is None
                or not mesh.get('filename','').endswith('/moveit_resources_panda_description/meshes/collision/finger.stl')
                or zero(mesh.get('scale','1 1 1'))!=(1.,1.,1.)):
            raise ValueError('stock pinch mount differs')
