"""2-D virtual laser scanner and local scan-to-prior-map matching (NumPy only).

Raster row j increases with map +y. Cell (j,i) spans x0+i*c to x0+(i+1)*c
and y0+j*c to y0+(j+1)*c. Occupied cells are positive; zero is free.
The map must be known, binary, and have no unknown cells. Pose = x,y,yaw [m,m,rad].
"""
import math

import numpy as np


def _opposite_distance(mask, cap_in_cells):
    """Euclidean distance in cells to nearest True cell, capped, without SciPy."""
    ny, nx = mask.shape
    x = np.arange(nx, dtype=np.int32)[None, :]
    missing = nx + int(math.ceil(cap_in_cells)) + 2
    left = x - np.maximum.accumulate(np.where(mask, x, -missing), axis=1)
    right = np.minimum.accumulate(np.where(mask, x, missing)[:, ::-1], axis=1)[:, ::-1] - x
    row2 = np.minimum(np.minimum(left, right), cap_in_cells).astype(np.float32)**2
    best2 = row2.copy()
    for offset in range(1, min(ny, int(math.ceil(cap_in_cells)) + 1)):
        best2[offset:] = np.minimum(best2[offset:], row2[:-offset] + offset**2)
        best2[:-offset] = np.minimum(best2[:-offset], row2[offset:] + offset**2)
    return np.sqrt(best2)


def _heading(rad):
    return (rad + np.pi) % (2*np.pi) - np.pi


class LidarLocalizer:
    """Generates scans using occupancy only; correct() never receives true pose.

    Default virtual scan: 121 beam directions spanning -90 to +90 degrees,
    0.15–8 m range, 15 mm independent range noise, 0.12 degree beam-direction
    noise, 2% missed returns. These are experiment settings, not hardware specs.
    """

    def __init__(self, occupancy, x0, y0, cell_m, *, sensor_offset_m=(.337, .280),
                 sensor_yaw_rad=0., n_beams=121, fov_deg=180., min_range_m=.15,
                 max_range_m=8., range_noise_m=.015, bearing_noise_deg=.12,
                 dropout_prob=.02, xy_window_m=.21, yaw_window_deg=7.,
                 inlier_distance_m=.065, min_points=8):
        raw = np.asarray(occupancy)
        if raw.ndim != 2 or min(raw.shape) < 2 or not np.all(np.isfinite(raw)) or np.any(raw < 0):
            raise ValueError("Expected a known binary occupancy raster with increasing x/y axes")
        self.occ = np.ascontiguousarray(raw > 0)
        self.ny, self.nx = self.occ.shape
        self.x0, self.y0, self.c = float(x0), float(y0), float(cell_m)
        self.ext = np.asarray(sensor_offset_m, dtype=float)
        self.ext_yaw = float(sensor_yaw_rad)
        if self.c <= 0 or self.ext.shape != (2,) or max_range_m <= min_range_m or min_range_m < 0:
            raise ValueError("Invalid grid, extrinsic or measuring range")
        if n_beams < 3 or not 0 < fov_deg <= 360 or not 0 <= dropout_prob < 1:
            raise ValueError("Invalid scan geometry or dropout probability")
        if min(range_noise_m, bearing_noise_deg, xy_window_m, yaw_window_deg) < 0:
            raise ValueError("Noise and local search bounds must be nonnegative")
        self.min_r, self.max_r = float(min_range_m), float(max_range_m)
        self.noise_r = float(range_noise_m)
        self.noise_b = math.radians(bearing_noise_deg)
        self.dropout = float(dropout_prob)
        self.angles = np.radians(np.linspace(-fov_deg/2, fov_deg/2, int(n_beams),
                                            endpoint=(fov_deg < 360)))
        self.beams = np.column_stack((np.cos(self.angles), np.sin(self.angles)))
        self.inlier = max(float(inlier_distance_m), .9*self.c)
        self.min_points = int(min_points)
        self.window = np.array([xy_window_m, xy_window_m, math.radians(yaw_window_deg)])
        self.step_index = np.arange(math.ceil(max_range_m/self.c) + 1, dtype=float)
        self.distance_cap = max(.4, self.inlier*4)
        cap = self.distance_cap/self.c + .5
        outside = (_opposite_distance(self.occ, cap)-.5)*self.c
        inside = (_opposite_distance(~self.occ, cap)-.5)*self.c
        # Cell-center signed distance: the bilinear zero is on an axial cell face.
        self.sdf = np.where(self.occ, -inside, outside).astype(np.float32)
        axis = np.linspace(-1., 1., 7)
        self.coarse = np.array(np.meshgrid(axis, axis, axis, indexing="ij")).reshape(3,-1).T

    def _cast(self, origin, directions):
        """First occupied-cell entry at a vertical or horizontal grid crossing."""
        out = np.full(len(directions), np.inf)
        g0 = (origin - [self.x0, self.y0])/self.c
        ix, iy = np.floor(g0).astype(int)
        if not (0 <= ix < self.nx and 0 <= iy < self.ny) or self.occ[iy,ix]:
            return out
        for axis in (0, 1):
            d = directions[:, axis]
            active = np.flatnonzero(np.abs(d) > 1.e-9)
            if len(active) == 0:
                continue
            da = d[active]
            first_cell = np.floor(g0[axis]) + (da > 0)
            first_t = (first_cell-g0[axis])*self.c/da
            t = first_t[:,None] + (self.c/np.abs(da))[:,None]*self.step_index
            # Step just inside the destination cell. An unreflected near return
            # still occludes everything behind it, even inside min_range.
            bounded = np.minimum(t, self.max_r) + self.c*1.e-7
            ix = np.floor(g0[0] + bounded*directions[active,0,None]/self.c).astype(np.int32)
            iy = np.floor(g0[1] + bounded*directions[active,1,None]/self.c).astype(np.int32)
            valid = (t <= self.max_r) & (ix >= 0) & (iy >= 0) & (ix < self.nx) & (iy < self.ny)
            hits = self.occ[np.clip(iy,0,self.ny-1), np.clip(ix,0,self.nx-1)]
            out[active] = np.minimum(out[active], np.min(np.where(valid & hits, t, np.inf),axis=1))
        return out

    def simulate(self, true_pose, rng):
        """Return N×2 endpoints in the sensor frame. No true coordinates are retained."""
        x,y,a = np.asarray(true_pose,dtype=float)
        c,s = math.cos(a), math.sin(a)
        origin = np.array([x+c*self.ext[0]-s*self.ext[1], y+s*self.ext[0]+c*self.ext[1]])
        angles = a+self.ext_yaw+self.angles + rng.normal(0.,self.noise_b,len(self.angles))
        directions = np.column_stack((np.cos(angles), np.sin(angles)))
        ranges = self._cast(origin, directions)
        measured = ranges + rng.normal(0.,self.noise_r,len(ranges))
        valid = ((ranges >= self.min_r) & (ranges <= self.max_r) &
                 (measured >= self.min_r) & (measured <= self.max_r) &
                 (rng.random(len(ranges)) >= self.dropout))
        return self.beams[valid]*measured[valid,None]

    def _distance(self, x, y, gradient=False):
        # SDF samples lie at centers, half a cell from each lower edge.
        gx,gy = (x-self.x0)/self.c-.5, (y-self.y0)/self.c-.5
        valid = (gx >= 0)&(gx <= self.nx-1)&(gy >= 0)&(gy <= self.ny-1)
        ix,iy = np.clip(np.floor(gx).astype(int),0,self.nx-2), np.clip(np.floor(gy).astype(int),0,self.ny-2)
        fx,fy = np.clip(gx-ix,0,1),np.clip(gy-iy,0,1)
        a,b,c,d = self.sdf[iy,ix],self.sdf[iy,ix+1],self.sdf[iy+1,ix],self.sdf[iy+1,ix+1]
        dist = np.where(valid,(1-fy)*(a+fx*(b-a))+fy*(c+fx*(d-c)),self.distance_cap)
        if not gradient:
            return dist
        dx = np.where(valid,((1-fy)*(b-a)+fy*(d-c))/self.c,0.)
        dy = np.where(valid,((1-fx)*(c-a)+fx*(d-b))/self.c,0.)
        return dist,dx,dy

    def correct(self, predicted_pose, measurement):
        """Return (estimated base pose, #accepted endpoint inliers).

        Inlier = |bilinear signed distance to occupied/free map boundary| <=
        max(65 mm,0.9*cell) by default. Fewer than min_points or fewer than
        25% inliers returns the unmodified prediction and quality 0. Quality
        denotes geometric agreement; it is not truth-based accuracy.
        """
        p = np.asarray(predicted_pose,dtype=float).copy()
        if p.shape != (3,) or not np.all(np.isfinite(p)):
            raise ValueError("predicted_pose must be a finite x,y,yaw vector")
        q = np.asarray(measurement,dtype=float).reshape(-1,2)
        q = q[np.all(np.isfinite(q),axis=1)]
        if len(q)<self.min_points:
            return p, 0
        c,s = math.cos(self.ext_yaw),math.sin(self.ext_yaw)
        body = q@np.array([[c,s],[-s,c]]) + self.ext
        bx,by = body.T
        robust_scale = max(self.inlier,.055)
        wscale = np.maximum(self.window,[.001,.001,.0001])
        prior_weight = .003

        def score(delta):
            states = p + delta
            ca,sa = np.cos(states[:,2,None]),np.sin(states[:,2,None])
            dist = self._distance(states[:,0,None]+ca*bx-sa*by,states[:,1,None]+sa*bx+ca*by)
            r2 = (dist/robust_scale)**2
            return np.mean(r2/(1+r2),axis=1) + prior_weight*np.sum((delta/wscale)**2,axis=1)

        candidates = self.coarse*self.window
        costs = score(candidates)
        index = int(np.argmin(costs))
        delta, cost = candidates[index].copy(),float(costs[index])
        # Robust, locally linear signed-distance refinement near the best grid pose.
        for _ in range(7):
            x,y,a = p+delta
            ca,sa = math.cos(a),math.sin(a)
            rx,ry = ca*bx-sa*by,sa*bx+ca*by
            d,dx,dy = self._distance(x+rx,y+ry,gradient=True)
            j = np.column_stack((dx,dy,-ry*dx+rx*dy))
            w = (1+(d/robust_scale)**2)**-2
            prior = (len(q)*prior_weight*robust_scale**2)/wscale**2
            lhs = j.T@(w[:,None]*j) + np.diag(prior+1.e-7)
            rhs = j.T@(w*d) + prior*delta
            step = np.linalg.solve(lhs,rhs)
            if np.linalg.norm(step)<1.e-5:
                break
            trials = np.clip(delta - np.array([1.,.5,.25])[:,None]*step,-self.window,self.window)
            trial_costs = score(trials)
            index = int(np.argmin(trial_costs))
            if trial_costs[index] >= cost-1.e-10:
                break
            delta, cost = trials[index],float(trial_costs[index])
        x,y,a = p+delta
        ca,sa = math.cos(a),math.sin(a)
        d = self._distance(x+ca*bx-sa*by,y+sa*bx+ca*by)
        count = int(np.count_nonzero(np.abs(d) <= self.inlier))
        if count < max(self.min_points,math.ceil(.25*len(q))):
            return p, 0
        return np.array([x,y,_heading(a)]),count
