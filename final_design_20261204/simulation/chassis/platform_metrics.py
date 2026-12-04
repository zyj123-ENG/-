from pathlib import Path
import sys,math,csv
from collections import defaultdict

HERE=Path(__file__).resolve().parent
BASE=HERE/'rough_ground_trace.csv'
ORDER=('jackal_rigid_proxy','scout_independent_proxy','nasa_differential_proxy','v6_cad_articulated')
HEIGHT=400.0
SPEED=200.0

def read_rows(file):
    with file.open(encoding='utf-8-sig',newline='') as stream:
        return list(csv.DictReader(stream))

def save(file,rows):
    with file.open('w',encoding='utf-8-sig',newline='') as stream:
        w=csv.DictWriter(stream,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

def transforms(values, tag, gain):
    initial=float(values[0]['reference_heave_mm'])
    out=[]
    for v in values:
        s=float(v['station_mm'])
        ph=float(v['roll_deg']); th=float(v['pitch_deg'])
        u=math.radians(ph); t=math.radians(th)
        # R_y(pitch)*R_x(roll): vertical-axis inclination and offset.
        nx=math.sin(t)*math.cos(u); ny=-math.sin(u); nz=math.cos(t)*math.cos(u)
        e=math.atan2(math.hypot(nx,ny),nz)
        up=float(v['reference_heave_mm'])-initial+HEIGHT*(nz-1)
        out.append(dict(model=tag,own_pitch_gain=gain,station_mm=s,time_s=s/SPEED,
                        pitch_deg=th,roll_deg=ph,tilt_deg=math.degrees(e),
                        horizontal_offset_mm=HEIGHT*math.hypot(nx,ny),vertical_change_mm=up,
                        max_wheel_gap_mm=float(v['max_gap_mm'])))
    return out

def summary(vals):
    rms=lambda key:math.sqrt(sum(v[key]**2 for v in vals)/len(vals))
    peak=lambda key:max(abs(v[key])for v in vals)
    zv=[v['vertical_change_mm'] for v in vals]
    near=max(vals,key=lambda v:v['tilt_deg'])
    assert len(vals)==561 and abs(vals[-1]['station_mm']-2800)<1e-8
    return dict(model=near['model'],own_pitch_gain=near['own_pitch_gain'],stations=len(vals),
                pitch_peak_deg=peak('pitch_deg'),roll_peak_deg=peak('roll_deg'),
                tilt_peak_deg=peak('tilt_deg'),tilt_rms_deg=rms('tilt_deg'),
                horizontal_peak_mm=peak('horizontal_offset_mm'),
                horizontal_rms_mm=rms('horizontal_offset_mm'),upper_z_min_mm=min(zv),
                upper_z_max_mm=max(zv),upper_z_peak_to_peak_mm=max(zv)-min(zv),
                upper_z_rms_mm=rms('vertical_change_mm'),worst_tilt_station_mm=near['station_mm'],
                all_wheel_contact=sum(v['max_wheel_gap_mm']<=.5 for v in vals))
def main():
    raw=read_rows(BASE)
    traces=[]; summaries=[]
    for m in ORDER:
        vals=transforms([r for r in raw if r['model']==m],m,.72 if m==ORDER[-1] else '')
        traces.extend(vals); summaries.append(summary(vals))
    save(HERE/'four_platform_station_trace.csv',traces)
    save(HERE/'four_platform_summary.csv',summaries)
    print('BASE',[(v['model'],*(round(v[k],3) for k in ['pitch_peak_deg','roll_peak_deg','tilt_peak_deg','tilt_rms_deg','horizontal_peak_mm','upper_z_peak_to_peak_mm'])) for v in summaries])
    sensitivity=HERE/'own_gain_station_trace.csv'
    if sensitivity.exists():
        groups=defaultdict(list)
        for row in read_rows(sensitivity):
            groups[float(row['gain'])].append(row)
        rez=[summary(transforms(group,'v6_cad_articulated',gain)) for gain,group in sorted(groups.items())]
        baseline_own=[row for row in raw if row['model']==ORDER[-1]]
        assert len(groups[.72])==len(baseline_own)
        for old,new in zip(baseline_own,groups[.72]):
            for key in ('station_mm','pitch_deg','roll_deg','reference_heave_mm','max_gap_mm'):
                assert abs(float(old[key])-float(new[key]))<1e-5, (key,old['station_mm'])
        ref=next(s for s in rez if abs(s['own_pitch_gain']-.72)<1e-9)
        for key in ('tilt_peak_deg','roll_peak_deg','upper_z_peak_to_peak_mm','all_wheel_contact'):
            assert abs(ref[key]-summaries[-1][key])<1e-5, key
        save(HERE/'pitch_policy_sensitivity.csv',rez)
        print('SWEEP',[(v['own_pitch_gain'],*(round(v[k],3)for k in ['pitch_peak_deg','roll_peak_deg','tilt_peak_deg','horizontal_peak_mm','upper_z_peak_to_peak_mm','all_wheel_contact'])) for v in rez])
if __name__=='__main__':
    main()
