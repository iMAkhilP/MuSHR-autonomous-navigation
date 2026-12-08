"""Draw map-frame trajectories and every point in the current recorded scan."""
import mujoco as mj
import numpy as np


STYLES = {
    "reference": ("Circuit reference", (.95,.92,.82,1.), "dash", .020),
    "odometry": ("Raw odometry", (1.,.49,.16,1.), "solid", .010),
    "ekf": ("EKF estimate", (.12,.94,1.,1.), "solid", .010),
    "route": ("Active plan", (.51,1.,.27,1.), "solid", .023),
    "horizon": ("MPC reference", (1.,.82,.24,1.), "markers", .030),
    "prediction": ("MPC prediction", (1.,.28,.76,1.), "solid", .013),
    "hits": ("LiDAR returns", (1.,.30,.32,1.), "markers", .019),
    "goal": ("Goal", (1.,.95,.25,1.), "circle", .055),
}
HEIGHTS = dict(reference=.025,odometry=.100,ekf=.146,route=.063,
               horizon=.19,prediction=.235,goal=.16)
IDENTITY = np.eye(3).ravel()


def draw_lidar(scene, points):
    """Reserve the whole scan before adding any decorative trajectories."""
    count = len(points)
    first = scene.ngeom
    if first+count>scene.maxgeom:
        raise RuntimeError(f"LiDAR needs {count} scene slots, only {scene.maxgeom-first} are available")
    _,rgba,_,radius = STYLES["hits"]
    size = np.full(3,radius)
    color = np.asarray(rgba,dtype=np.float32)
    for i,position in enumerate(points,first):
        mj.mjv_initGeom(scene.geoms[i],mj.mjtGeom.mjGEOM_SPHERE,size,position,IDENTITY,color)
    scene.ngeom += count
    return scene.ngeom-first


def styled_segments(points, style):
    delta = np.linalg.norm(np.diff(points,axis=0),axis=1)
    keep = np.r_[True,delta>1e-7]
    points = points[keep]
    if len(points)<2:
        return np.empty((0,2,2))
    if style=="solid":
        return np.stack((points[:-1],points[1:]),axis=1)
    stations = np.r_[0.,np.cumsum(np.linalg.norm(np.diff(points,axis=0),axis=1))]
    # Resample by distance so styles stay recognizable across sampling rates.
    period,on = (.29,.145) if style=="dash" else (.22,.035)
    starts = np.arange(0,stations[-1],period)
    locations = np.column_stack((starts,np.minimum(starts+on,stations[-1])))
    return np.stack([np.interp(locations,stations,points[:,i]) for i in range(2)],axis=-1)


def decorations(scene, row, paths, position, view):
    drawn = set()

    def geom(kind, size, pos, key):
        if scene.ngeom>=scene.maxgeom:
            return None
        g = scene.geoms[scene.ngeom]
        mj.mjv_initGeom(g,kind,np.asarray(size),np.asarray(pos),np.eye(3).ravel(),
                        np.asarray(STYLES[key][1],dtype=np.float32))
        scene.ngeom += 1
        drawn.add(key)
        return g

    for key,points in paths.items():
        points = np.asarray(points,dtype=float).reshape(-1,2)
        if view=="follow" and len(points)>1:
            # Keep neighbouring segments connected when the trail leaves the view.
            outside = np.linalg.norm(points-position,axis=1)>4.2
            boundaries = np.flatnonzero(np.diff(outside))+1
            groups = [part for part in np.split(points,boundaries) if len(part) and
                      np.linalg.norm(part[0]-position)<=4.2]
        else:
            groups = [points]
        h = HEIGHTS[key]
        _,_,style,radius = STYLES[key]
        if style=="markers":
            for part in groups:
                for x,y in part:
                    geom(mj.mjtGeom.mjGEOM_SPHERE,[radius]*3,[x,y,h],key)
            continue
        for part in groups:
            if len(part)<2:
                continue
            for a,b in styled_segments(part,style):
                g = geom(mj.mjtGeom.mjGEOM_CAPSULE,[radius]*3,[*a,h],key)
                if g is not None:
                    mj.mjv_connector(g,mj.mjtGeom.mjGEOM_CAPSULE,radius,np.array([*a,h]),np.array([*b,h]))

    if "goal" in row:
        geom(mj.mjtGeom.mjGEOM_SPHERE,[STYLES["goal"][3]]*3,[*row["goal"],HEIGHTS["goal"]],"goal")
    return drawn
