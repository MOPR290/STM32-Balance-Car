"""Offline calibration from independently measured runs. No connection to hardware."""
import argparse
import csv
import json
import math
import statistics


def fit(rows):
    runs=[]
    for row in rows:
        kind=row['kind']
        dt,l,r,s,a,g,p=[float(row[k]) for k in ('seconds','left','right','metres','degrees','gyro_integral','pitch')]
        if kind not in ('still','straight','turn') or not all(math.isfinite(x) for x in (dt,l,r,s,a,g,p)) or dt<=0:
            raise ValueError('无效的标定记录')
        runs.append((kind,dt,l,r,s,math.radians(a),g,p))
    still=[(g/t,p) for k,t,l,r,s,a,g,p in runs if k=='still']
    lines=[(l,r,s) for k,t,l,r,s,a,g,p in runs if k=='straight' and abs(s)>=.2]
    turns=[(l,r,a,g,t) for k,t,l,r,s,a,g,p in runs if k=='turn' and abs(a)>=.5]
    if not still or not lines or not turns:
        raise ValueError('至少提供静止、直行和转向三种测量')
    bias,pitch=map(statistics.median,zip(*still))
    if any(l*s<=0 or r*s<=0 for l,r,s in lines):
        raise ValueError('编码器符号与直行方向不符')
    left,right=[statistics.median(s/row[i] for *row,s in lines) for i in (0,1)]
    if any((r*right-l*left)*a<=0 or (g-bias*t)*a<=0 for l,r,a,g,t in turns):
        raise ValueError('编码器差速或陀螺仪方向异常')
    width=statistics.median((r*right-l*left)/a for l,r,a,g,t in turns)
    scale=statistics.median(math.degrees(a)/(g-bias*t) for l,r,a,g,t in turns)
    error=max(abs((l*left+r*right)*.5-s) for l,r,s in lines)
    return dict(samples=len(runs),left_mm_count=left*1000,right_mm_count=right*1000,
                wheelbase_m=width,gyro_bias_deg_s=bias,gyro_scale=scale,
                upright_pitch_deg=pitch,max_straight_residual_m=error)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv')
    args=parser.parse_args()
    with open(args.csv,encoding='utf-8-sig',newline='') as f:
        print(json.dumps(fit(csv.DictReader(f)),indent=2,allow_nan=False))
