"""Rotate the recorded radial docking path around the pan joint."""
import numpy as np
from scipy.spatial.transform import Rotation

DOCKS = {'tool_flat': -1.78, 'tool_round': 1.78}
PAN = np.array([.0388353, 0., 0.])

def station(yaw, xyz, rotation):
    rz = Rotation.from_euler('z', yaw)
    return PAN + rz.apply(np.asarray(xyz) - PAN), rz * rotation

def parked(yaw):
    # Half a millimetre of radial running clearance at the stop pads.
    return station(yaw, [.2735, 0, .30505], Rotation.from_euler('xyz',[0,-np.pi/2,.000756]))

# Top of the post is 40 mm above the seat. The housing extends 39 mm
# below the coupling. Finish vertical travel before any shoulder pan.
LIFT = .105

def loaded_path(kin, yaw, seed):
    """Seated to clear to forward-facing, reversible for parking."""
    from scipy.optimize import least_squares
    seat, orientation = parked(yaw)
    face = np.array([0., 0., -.0543, 1.])
    q = seed.copy()
    points = []
    for dz in np.linspace(0., LIFT, 43):
        def error(angles):
            t = kin.fk(angles)
            return np.r_[(t @ face)[:3] - seat - [0., 0., dz],
                         .1*t[2,2], .1*t[2,1]]
        q = least_squares(error, q, bounds=(kin.lower, kin.upper), gtol=1e-11).x
        if np.linalg.norm(error(q)) > .00005 or np.dot(kin.fk(q)[:3,2], -orientation.as_matrix()[:,2]) < .99999:
            raise ValueError('Cannot follow the vertical dock corridor')
        points.append(q)
    forward = q.copy()
    forward[0] = 0.
    return np.array(points), forward
