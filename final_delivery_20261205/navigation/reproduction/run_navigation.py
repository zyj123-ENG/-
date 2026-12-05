"""Paired closed-loop route and replay evaluation on the Blender orchard survey."""
from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import csv
import json
import math
from pathlib import Path

import numpy as np

from lidar_localizer import LidarLocalizer

WORK = Path(__file__).resolve().parent
MAP = WORK / "map/orchard_lidar_map.npz"
OUT = WORK / "复算结果"
DT = 0.1
SCAN_EVERY = 5
CRUISE = 0.62
RADIUS = 0.55
X_START, X_END = -1.0, 17.0
LEFT_GATE, RIGHT_GATE = -6.2, 17.7
AISLES = (0.0, 3.5, 7.0, 10.5)
MISS = np.empty((0, 2))


@dataclass(frozen=True)
class Condition:
    name: str
    scale: float
    gyro_bias_deg_s: float
    scan_miss: float
    beam_dropout: float
    range_sigma: float


NOMINAL = Condition("nominal", .010, .070, 0.0, .02, .015)
STRESS = Condition("scan_loss", .017, .110, .25, .12, .025)


def wrap(x):
    return (x + np.pi) % (2*np.pi) - np.pi


def rotated(xy, heading):
    c, s = math.cos(heading), math.sin(heading)
    x, y = xy
    return np.array([c*x-s*y, s*x+c*y])


def euler_move(pose, v, w, lateral=0.0):
    heading = pose[2] + .5*DT*w
    return np.r_[pose[:2]+DT*rotated((v,lateral),heading), wrap(pose[2]+DT*w)]


def write_csv(dest, rows):
    if not rows:
        return
    with dest.open("w", newline="", encoding="utf-8-sig") as out:
        writer = csv.DictWriter(out, fieldnames=tuple(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def travelled_corridor(trace):
    """Length of unique segment intervals verified by consecutive true poses."""
    spans = sorted((max(0.,min(a[0],b[0])),min(6.,max(a[0],b[0])))
                   for a,b in zip(trace,trace[1:]) if max(abs(a[1]),abs(b[1]))<=.25)
    covered, end = 0., 0.
    for lo,hi in spans:
        if hi>max(lo,end):
            covered += hi-max(lo,end)
            end = hi
    return covered


class Survey:
    """Match on a 50 mm raster. Generate virtual ranges against source segments."""
    def __init__(self, path):
        with np.load(path, allow_pickle=False) as data:
            self.occ = data["occupancy"]
            self.z_occ = data["occupancy_layers"][1]
            self.x0 = float(data["x0"])
            self.y0 = float(data["y0"])
            self.cell = float(data["resolution"])
            self.segments = data["segments_z337"].reshape(-1,2,2)
        j, i = np.nonzero(self.occ)
        self.cells = [self.x0+(i+.5)*self.cell,self.y0+(j+.5)*self.cell]
        self.centers = np.column_stack(self.cells)
        self.map_bounds = np.array([[self.x0,self.y0],
            [self.x0+self.cell*self.occ.shape[1],self.y0+self.cell*self.occ.shape[0]]])
        self.a = self.segments[:,0,:]
        self.edge = self.segments[:,1,:] - self.a
        self.middle = self.a+.5*self.edge
        self.half = .5*np.linalg.norm(self.edge,axis=1)
        self.localizer = LidarLocalizer(self.z_occ,self.x0,self.y0,self.cell, min_points=10)

    def clearance(self, xy):
        gap = np.maximum(np.abs(self.centers-xy)-.5*self.cell,0.0)
        return float(np.sqrt(np.min(np.sum(gap*gap,axis=1))))-RADIUS

    def observe(self, true_pose, rng, condition):
        lidar = self.localizer
        origin = true_pose[:2]+rotated(lidar.ext,true_pose[2])
        angles = true_pose[2]+lidar.angles+rng.normal(0,lidar.noise_b,len(lidar.angles))
        directions = np.column_stack((np.cos(angles),np.sin(angles)))
        keep = np.sum((self.middle-origin)**2,axis=1) <= (lidar.max_r+self.half)**2
        delta = self.a[keep]-origin
        edges = self.edge[keep]
        if len(delta)==0:
            return MISS
        dx,dy = directions.T
        ex,ey = edges.T
        qx,qy = delta.T
        denom = dx[:,None]*ey-dy[:,None]*ex
        with np.errstate(divide="ignore", invalid="ignore"):
            distance = (qx*ey-qy*ex)/denom
            across = (qx*dy[:,None]-qy*dx[:,None])/denom
        hit = (abs(denom)>1e-10)&(distance>=0)&(distance<=lidar.max_r)&(across>=0)&(across<=1)
        first = np.min(np.where(hit,distance,np.inf),axis=1)
        measured = first+rng.normal(0,condition.range_sigma,len(first))
        valid = (first>=lidar.min_r)&(first<=lidar.max_r)&(measured>=lidar.min_r)
        valid &= (measured<=lidar.max_r)&(rng.random(len(first))>=condition.beam_dropout)
        return lidar.beams[valid]*measured[valid,None]


class Mission:
    def __init__(self, survey, condition, seed, use_lidar):
        self.survey, self.condition = survey, condition
        self.seed, self.use_lidar = seed, use_lidar
        self.rng = np.random.default_rng(seed)
        self.scan_rng = np.random.default_rng(seed+9801)
        self.true = np.array([X_START,0.,0.])
        self.estimate = self.true.copy()
        self.dead = self.true.copy()
        self.ticks = 0
        self.v = self.w = 0.0
        self.vbias = condition.scale+self.rng.normal(0,.001)
        self.wbias = math.radians(condition.gyro_bias_deg_s+self.rng.normal(0,.007))
        self.rows, self.events, self.worklegs = [], [], []
        self.scan_points, self.commits = [], set()
        self.resume_error, self.checkpoint_error = None, None
        self.ignored, self.repeated = 0, 0
        self.status = "complete"
        self.clearance = float("inf")
        self.distance = self.transfer_distance = 0.0
        self.scan_attempts, self.scan_used = 0, 0

    def event(self, type_, task="", detail=""):
        self.events.append(dict(t_s=round(self.ticks*DT,2),event=type_,task=task,detail=detail,
            true_x_m=self.true[0],true_y_m=self.true[1],
            est_x_m=self.estimate[0],est_y_m=self.estimate[1]))

    def tick(self, vc, wc, phase, task="", segment=None):
        self.ticks += 1
        push, yaw_jitter, lateral, odo_noise, gyro_noise = self.rng.normal(size=5)
        self.v += float(np.clip(vc-self.v,-.95*DT,.95*DT))
        self.w += float(np.clip(wc-self.w,-3.2*DT,3.2*DT))
        # Chassis truth and the wheel/IMU observations have distinct roles.
        v = self.v*(.991+.006*math.sin(1.1*self.true[0])) + self.v*.012*push
        w = self.w*.98 + abs(v)*(.010*math.sin(.55*self.true[0]+self.true[1])+.010*yaw_jitter)
        lateral *= abs(v)*.018
        before = self.true.copy()
        self.true = euler_move(self.true,v,w,lateral)
        odo = v*(1.+self.vbias) + (0.005+abs(v)*.002)*odo_noise
        gyro = w+self.wbias+math.radians(.12)*gyro_noise
        self.dead = euler_move(self.dead,odo,gyro)
        self.estimate = euler_move(self.estimate,odo,gyro)
        hits = matches = -1
        if self.use_lidar and self.ticks%SCAN_EVERY==0:
            self.scan_attempts += 1
            scan = MISS if self.scan_rng.random()<self.condition.scan_miss else self.survey.observe(self.true,self.scan_rng,self.condition)
            hits = len(scan)
            estimate, matches = self.survey.localizer.correct(self.estimate,scan)
            if matches:
                self.scan_used += 1
                gain = .86
                self.estimate[:2] += gain*(estimate[:2]-self.estimate[:2])
                self.estimate[2] = wrap(self.estimate[2]+gain*wrap(estimate[2]-self.estimate[2]))
                if self.ticks%(SCAN_EVERY*4)==0:
                    lidar = self.survey.localizer
                    for point in scan:
                        pos = self.estimate[:2]+rotated(lidar.ext+point,self.estimate[2])
                        self.scan_points.append(tuple(pos))
        traveled = float(np.linalg.norm(before[:2]-self.true[:2]))
        self.distance += traveled
        if phase.startswith("exchange"):
            self.transfer_distance += traveled
        clearance = self.survey.clearance(self.true[:2])
        self.clearance = min(self.clearance,clearance)
        cross = along = None
        if segment is not None:
            start, direction, length = segment
            d = self.true[:2]-start
            along = float(d@direction)
            cross = float(direction[0]*d[1]-direction[1]*d[0])
        self.rows.append(dict(t_s=self.ticks*DT,phase=phase,task=task,
            true_x_m=self.true[0],true_y_m=self.true[1],true_yaw_rad=self.true[2],
            est_x_m=self.estimate[0],est_y_m=self.estimate[1],est_yaw_rad=self.estimate[2],
            replay_dead_x_m=self.dead[0],replay_dead_y_m=self.dead[1],replay_dead_yaw_rad=self.dead[2],
            odo_m_s=odo,gyro_rad_s=gyro,true_speed_m_s=v,
            cross_error_m=cross,along_m=along,clearance_m=clearance,scan_hits=hits,inliers=matches))
        if clearance < 0.0 or np.any(self.true[:2]<self.survey.map_bounds[0]) or np.any(self.true[:2]>self.survey.map_bounds[1]):
            self.status = "footprint_conflict"
            self.event("safety_stop",task,"virtual footprint touches static slice map or exits bounds")
            return False
        return True

    def turn(self, desired, phase, task):
        for _ in range(125):
            a = wrap(desired-self.estimate[2])
            if abs(a)<.04 and abs(self.w)<.13 and abs(self.v)<.08:
                return True
            if not self.tick(0,float(np.clip(2.8*a,-1.07,1.07)),phase,task):
                return False
        self.status = "turn_timeout"
        self.event("turn_timeout",task)
        return False

    def straight(self, start, goal, phase, task=""):
        start, goal = np.asarray(start,dtype=float), np.asarray(goal,dtype=float)
        length = float(np.linalg.norm(goal-start))
        direction = (goal-start)/length
        normal = np.array([-direction[1],direction[0]])
        nominal = math.atan2(direction[1],direction[0])
        if not self.turn(nominal,phase+"_turn",task):
            return False
        trace_start = len(self.rows)
        first_xy=self.true[:2].copy()
        self.event("leg_start",task,phase)
        for _ in range(int((length/.24+18)/DT)):
            delta = self.estimate[:2]-start
            remaining = length-float(delta@direction)
            cross = float(delta@normal)
            if abs(remaining)<.070 and abs(cross)<.095:
                if abs(self.v)<.095:
                    self.event("leg_end",task,phase)
                    if phase=="work":
                        trace = self.rows[trace_start:]
                        paired=[(float((first_xy-start)@direction),float((first_xy-start)@normal))]
                        paired += [(s["along_m"],s["cross_error_m"]) for s in trace if s["along_m"] is not None]
                        self.worklegs.append(dict(task=task,corridor_covered_m=travelled_corridor(paired),
                             start_error_m=float(np.linalg.norm(first_xy-start)),
                             endpoint_error_m=float(np.linalg.norm(self.true[:2]-goal)),
                             p95_cross_m=float(np.percentile([abs(a[1]) for a in paired],95))))
                    return True
                if not self.tick(0,0,phase,task,(start,direction,length)):
                    return False
                continue
            # Follow a straight segment with lateral look-ahead, then settle at its endpoint.
            target_delta = goal-self.estimate[:2]
            if remaining<.24:
                desired = math.atan2(target_delta[1],target_delta[0])
                speed = min(.22,max(.065,1.3*np.linalg.norm(target_delta)))
            else:
                desired = nominal+math.atan2(-cross,.57)
                speed = min(CRUISE,max(.09,1.45*remaining))
            a = wrap(desired-self.estimate[2])
            v_cmd = speed*max(0.,math.cos(a)) if abs(a)<.76 else 0.
            if not self.tick(v_cmd,float(np.clip(3.3*a,-1.07,1.07)),phase,task,(start,direction,length)):
                return False
        self.status = "leg_timeout"
        self.event("leg_timeout",task,phase)
        return False

    def commit(self, task):
        if task in self.commits:
            self.ignored += 1
            self.event("duplicate_receipt_ignored",task)
            return
        self.commits.add(task)
        self.event("task_completed",task)

    def exchange(self, goal, yaw, task):
        stop = self.true[:2].copy()
        self.checkpoint_error = float(np.linalg.norm(stop-goal))
        checkpoint = json.dumps({"done":sorted(self.commits),"next":"R02-02",
                                 "resume_waypoint_m":list(goal),"pose_m_rad":self.estimate.tolist()})
        self.event("checkpoint_saved",task,checkpoint)
        gate = (RIGHT_GATE,goal[1])
        if not self.straight(goal,gate,"exchange_out"):
            return False
        self.event("handoff_ack_simulated","M01","task-level acknowledgement after 3 s dwell")
        for _ in range(30):
            if not self.tick(0,0,"exchange_wait"):
                return False
        saved = json.loads(checkpoint)
        self.commits = set(saved["done"])
        self.commit(task)  # Deliberate repeated message after restart.
        restored = saved["resume_waypoint_m"]
        if not self.straight(gate,restored,"exchange_in"):
            return False
        if not self.turn(yaw,"exchange_resume_turn","R02-02"):
            return False
        self.resume_error = float(np.linalg.norm(self.true[:2]-stop))
        self.event("work_resumed",saved["next"],f"truth break-to-return distance {self.resume_error:.6f} m")
        return True

    def run(self):
        for idx,y in enumerate(AISLES):
            xs = np.linspace(X_START,X_END,4)
            if idx%2: xs = xs[::-1]
            ends = [(float(x),y) for x in xs]
            for k,(a,b) in enumerate(zip(ends,ends[1:]),1):
                task = f"R{idx+1:02}-{k:02}"
                if task in self.commits:
                    self.repeated += 1
                    self.event("repeated_work_attempt",task)
                    continue
                if not self.straight(a,b,"work",task):
                    return
                self.commit(task)
                if idx==1 and k==1 and not self.exchange(b,math.pi,task):
                    return
            if idx+1==len(AISLES):
                break
            end = ends[-1]
            gate = LEFT_GATE if idx%2 else RIGHT_GATE
            exit_pt, next_gate = (gate,y), (gate,AISLES[idx+1])
            next_start = (xs[-1],AISLES[idx+1])
            for a,b in ((end,exit_pt),(exit_pt,next_gate),(next_gate,next_start)):
                if not self.straight(a,b,"headland"):
                    return
        self.event("mission_end")

    def score(self):
        pos=[]; yaw=[]; dead=[]; dead_yaw=[]; lateral=[]
        for r in self.rows:
            pos.append(math.hypot(r["true_x_m"]-r["est_x_m"],r["true_y_m"]-r["est_y_m"]))
            yaw.append(abs(math.degrees(wrap(r["true_yaw_rad"]-r["est_yaw_rad"]))))
            dead.append(math.hypot(r["true_x_m"]-r["replay_dead_x_m"],r["true_y_m"]-r["replay_dead_y_m"]))
            dead_yaw.append(abs(math.degrees(wrap(r["true_yaw_rad"]-r["replay_dead_yaw_rad"]))))
            if r["phase"]=="work" and r["cross_error_m"] is not None and r["true_speed_m_s"]>.10:
                lateral.append(abs(r["cross_error_m"]))
        geom = [m["task"] for m in self.worklegs if m["corridor_covered_m"]>=5.70
                and m["p95_cross_m"]<=.25 and max(m["start_error_m"],m["endpoint_error_m"])<=.30]
        rms = lambda x: float(np.sqrt(np.mean(np.square(x)))) if x else None
        p95 = lambda x: float(np.percentile(x,95)) if x else None
        clean = self.status=="complete" and len(self.commits)==12 and self.resume_error is not None
        clean &= len(geom)==12 and self.resume_error<=.25 and self.clearance>=0 and self.repeated==0
        return dict(condition=self.condition.name,seed=self.seed,method="lidar" if self.use_lidar else "odometry",
            status=self.status,passed=bool(clean),duration_s=self.ticks*DT,travel_m=self.distance,
            exchange_m=self.transfer_distance,completed_segments=len(self.commits),
            geometry_verified_segments=len(geom),repeat_work=self.repeated,duplicates_ignored=self.ignored,
            resume_error_m=self.resume_error,checkpoint_error_m=self.checkpoint_error,
            min_clearance_m=self.clearance,scan_attempts=self.scan_attempts,scan_used=self.scan_used,
            xy_rmse_m=rms(pos),xy_p95_m=p95(pos),yaw_rmse_deg=rms(yaw),yaw_p95_deg=p95(yaw),
            replay_dead_rmse_m=rms(dead),replay_dead_yaw_rmse_deg=rms(dead_yaw),
            lateral_rmse_m=rms(lateral),lateral_p95_m=p95(lateral),lateral_max_m=max(lateral,default=None))


def run_experiments(survey, pilot, out):
    out.mkdir(parents=True,exist_ok=True)
    logs=out/"逐步日志"
    logs.mkdir(exist_ok=True)
    results=[]
    conditions = [(NOMINAL,(21,))] if pilot else [(NOMINAL,(21,22,23,24,25,26)),(STRESS,(41,42,43))]
    for condition,seeds in conditions:
        for seed in seeds:
            for use_lidar in (True,False):
                trial=Mission(survey,condition,seed,use_lidar)
                trial.run()
                record=trial.score()
                base=logs/f"{condition.name}_{seed}_{record['method']}"
                write_csv(base.with_suffix(".csv"),trial.rows)
                write_csv(base.with_name(base.name+"_events").with_suffix(".csv"),trial.events)
                write_csv(base.with_name(base.name+"_legs").with_suffix(".csv"),trial.worklegs)
                if use_lidar and seed in (21,41):
                    np.savez_compressed(base.with_name(base.name+"_points").with_suffix(".npz"),
                                        points=np.asarray(trial.scan_points))
                results.append(record)
                print(json.dumps(record,ensure_ascii=False),flush=True)
    settings=dict(dt_s=DT,scan_rate_hz=1/(SCAN_EVERY*DT),beams=121,fov_deg=180,
        range_m=[.15,8],beam_bearing_noise_deg=.12,virtual_scanner_height_m=.337,
        scanner_base_offset_m=[.337,.280],aisles_y_m=AISLES,
        work_range_x_m=[X_START,X_END],row_segments=3,control_cruise_m_s=CRUISE,
        headland_x_m=[LEFT_GATE,RIGHT_GATE],footprint_proxy_radius_m=RADIUS,
        wheel_speed_noise_m_s="0.005 + 0.002 * abs(v)",gyro_noise_deg_s=.12,
        conditions=[asdict(NOMINAL),asdict(STRESS)],
        acceptance=dict(segments=12,repeat_work=0,resume_error_m=.25,
           per_segment_min_corridor_covered_m=5.70,per_segment_cross_p95_m=.25,per_segment_endpoint_error_m=.30))
    write_csv(out/"逐次试验汇总.csv",results)
    (out/"仿真结果.json").write_text(json.dumps(dict(settings=settings,results=results),
                          ensure_ascii=False,indent=2),encoding="utf-8")


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--pilot",action="store_true")
    parser.add_argument("--out",type=Path,default=OUT)
    args=parser.parse_args()
    run_experiments(Survey(MAP),args.pilot,args.out)
