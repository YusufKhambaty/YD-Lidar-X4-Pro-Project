"""
PLICP Trajectory — Plan 2: Ground Truth Initial Guess
======================================================
Pair naming: Pose0, Pose1, ..., Pose(N-1)

For each pair, q0 is computed FROM THE GROUND TRUTH POSE TABLE.
This handles any trajectory automatically — CW steps, CCW steps,
or mixed (S-curve). No fixed STEP_MM or ROT_DEG needed.

HOW TO RUN:
  1. Fill CSV_LIST with your scan filenames IN ORDER
  2. Fill GROUND_TRUTH_POSES with your banner positions
     Units: (x_cm, y_cm, theta_deg_CW)
     Must have exactly len(CSV_LIST) entries
  3. Set INPUT_DIR, OUTPUT_DIR
  4. Run: python plicp_plan2_groundtruth.py

GROUND TRUTH POSES:
  Option A (arc, all CW):
    (0.000, 0.000, 0), (0.000, 15.000, 10), ... (156.215, 56.857, 150)

  Option B (S-curve, CW then CCW):
    (0.000, 0.000, 0), (0.000, 15.000, 10), ... (112.810, 161.111, 0)

OUTPUT:
  OUTPUT_DIR/<dataset>_plan2_results.csv
  OUTPUT_DIR/<scan>_plan2_alignment.png  (one per pair)
"""

import csv as csv_module
import os, math, time
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

# ======================================================================
#  USER SETTINGS
# ======================================================================

CSV_LIST = [
    "PoseB0.csv",
    "PoseB1.csv",
    "PoseB2.csv",
    "PoseB3.csv",
    "PoseB4.csv",
    "PoseB5.csv",
    "PoseB6.csv",
    "PoseB7.csv",
    "PoseB8.csv",
    "PoseB9.csv",
    "PoseB10.csv",
    "PoseB11.csv",
    "PoseB12.csv",
    "PoseB13.csv",
    "PoseB14.csv",
    "PoseB15.csv",
]

# Ground truth banner positions: (x_cm, y_cm, heading_deg_CW)
# Must have exactly len(CSV_LIST) entries
GROUND_TRUTH_POSES = [
    (0.000, 0.000, 0),
    (0.000, 15.000, 10),
    (2.605, 29.772, 20),
    (7.735, 43.867, 30),
    (15.235, 56.857, 40),
    (24.877, 68.348, 50),
    (36.368, 77.990, 60),
    (49.358, 85.490, 70),
    (63.453, 90.620, 80),
    (78.225, 93.225, 90),
    (93.225, 93.225, 100),
    (107.997, 90.620, 110),
    (122.092, 85.490, 120),
    (135.083, 77.990, 130),
    (146.573, 68.348, 140),
    (156.215, 56.857, 150),
]

INPUT_DIR  = r"C:\Users\Asus\Desktop\LIDAR\PLICP\CSV"
OUTPUT_DIR = r"C:\Users\Asus\Desktop\LIDAR\PLICP\arena_B_plan2"
SAVE_PLOTS = True

# ======================================================================
#  ALGORITHM PARAMETERS
# ======================================================================

K_CALIB           = 1.0037
B_CALIB           = 5.0307
MAX_ITERATIONS    = 100
CONV_THRESH_T     = 0.5
CONV_THRESH_THETA = 0.001
TRIM_RATIO        = 0.10
MAX_CORR_DIST_MM  = 500.0
MAX_SEGMENT_MM    = 300.0

# ======================================================================
#  GROUND TRUTH Q0 COMPUTATION
# Derives per-pair initial guess from consecutive pose entries.
# Works for any trajectory regardless of rotation direction.
# ======================================================================

def compute_q0(poses, idx):
    """
    Given pose table (x_cm, y_cm, theta_cw_deg) and pair index,
    return (q0_tx_mm, q0_ty_mm, q0_theta_cw_deg) in the sensor's
    local frame at pose[idx].
    """
    x0, y0, t0 = poses[idx]
    x1, y1, t1 = poses[idx+1]
    dx_mm = (x1 - x0) * 10.0   # cm → mm
    dy_mm = (y1 - y0) * 10.0
    t0_rad = math.radians(t0)
    # Project global displacement onto sensor's local frame at pose[idx]
    q0_tx       = dx_mm * math.cos(t0_rad) - dy_mm * math.sin(t0_rad)
    q0_ty       = dx_mm * math.sin(t0_rad) + dy_mm * math.cos(t0_rad)
    q0_theta_cw = t1 - t0   # negative = CCW step
    return q0_tx, q0_ty, q0_theta_cw

# ======================================================================
#  PLICP CORE (identical to Plan 1)
# ======================================================================

def load_scan(csv_path):
    angles_cw_deg, dists_raw = [], []
    with open(csv_path, 'r') as f:
        reader = csv_module.DictReader(f)
        fn = reader.fieldnames
        ak = 'Angle_deg'   if 'Angle_deg'   in fn else 'angle_deg'
        dk = 'Distance_mm' if 'Distance_mm' in fn else 'distance_mm'
        for row in reader:
            d = float(row[dk])
            if d > 0:
                angles_cw_deg.append(float(row[ak]))
                dists_raw.append(d)
    a = np.array(angles_cw_deg); d = np.array(dists_raw)
    d = K_CALIB * d + B_CALIB
    v = (d >= 150.0) & (d <= 4910.0)
    r = np.radians(a[v])
    return d[v]*np.sin(r), d[v]*np.cos(r), r, d[v]

def sort_by_angle(X, Y, a, d):
    o = np.argsort(a); return X[o], Y[o], a[o], d[o]

def build_jump_tables(d):
    n = len(d); us = np.full(n,n,dtype=int); ub = np.full(n,n,dtype=int)
    s=[]
    for j in range(n):
        while s and d[s[-1]]>d[j]: us[s.pop()]=j
        s.append(j)
    s=[]
    for j in range(n):
        while s and d[s[-1]]<d[j]: ub[s.pop()]=j
        s.append(j)
    return us, ub

def roto_translate(X, Y, tx, ty, th):
    c=math.cos(th); s=math.sin(th)
    return X*c-Y*s+tx, X*s+Y*c+ty

def point_angle(px, py):
    a=math.atan2(px,py); return a+2*math.pi if a<0 else a

def find_correspondences(Xw,Yw,rX,rY,ra,rd,us,ub):
    nc=len(Xw); nr=len(rX); corr=[]; dist=[]; lb=-1
    for i in range(nc):
        px,py=Xw[i],Yw[i]; pa=point_angle(px,py); pd=math.sqrt(px*px+py*py)
        ws=((lb+1)%nr) if lb>=0 else int(np.searchsorted(ra,pa))%nr
        best=-1; bd=math.inf; up=ws+1; dn=ws
        lu=ld=math.inf; us2=dn2=False
        while not(us2 and dn2):
            gu=(not us2) and (lu<=ld or dn2)
            if gu:
                if up>=nr: us2=True; continue
                dx=px-rX[up]; dy=py-rY[up]; d2=dx*dx+dy*dy; lu=d2
                if d2<bd: best=up; bd=d2
                if up>ws:
                    dlt=ra[up]-pa
                    if dlt>math.pi: dlt-=2*math.pi
                    if dlt<-math.pi: dlt+=2*math.pi
                    if dlt>0:
                        sd=abs(math.sin(dlt))*pd
                        if sd*sd>bd: us2=True; continue
                        nxt=ub[up] if rd[up]<pd else us[up]
                        up=nxt if nxt<nr else nr
                    else: up+=1
                else: up+=1
            else:
                if dn<0: dn2=True; continue
                dx=px-rX[dn]; dy=py-rY[dn]; d2=dx*dx+dy*dy; ld=d2
                if d2<bd: best=dn; bd=d2
                if dn<ws:
                    dlt=pa-ra[dn]
                    if dlt>math.pi: dlt-=2*math.pi
                    if dlt<-math.pi: dlt+=2*math.pi
                    if dlt>0:
                        sd=abs(math.sin(dlt))*pd
                        if sd*sd>bd: dn2=True; continue
                    dn-=1
                else: dn-=1
        if best<0 or bd>MAX_CORR_DIST_MM**2: lb=-1; continue
        j1=best
        cc=[c for c in [j1-1 if j1>0 else None, j1+1 if j1<nr-1 else None] if c is not None]
        if not cc: lb=j1; continue
        j2=min(cc,key=lambda j:(px-rX[j])**2+(py-rY[j])**2)
        sl=math.sqrt((rX[j2]-rX[j1])**2+(rY[j2]-rY[j1])**2)
        if sl>MAX_SEGMENT_MM or sl<1e-6: lb=j1; continue
        nx=-(rY[j2]-rY[j1])/sl; ny=(rX[j2]-rX[j1])/sl
        corr.append((i,j1,j2)); dist.append(abs(nx*(px-rX[j1])+ny*(py-rY[j1]))); lb=j1
    return corr, dist

def trim_correspondences(corr, dist):
    if not corr or TRIM_RATIO<=0: return corr
    nk=max(5,int(len(corr)*(1.0-TRIM_RATIO)))
    return [corr[k] for k in np.argsort(dist)[:nk]]

def solve_plicp(cX,cY,rX,rY,corr):
    if len(corr)<3: return None
    M=np.zeros((4,4)); g=np.zeros(4)
    for (i,j1,j2) in corr:
        pi=np.array([cX[i],cY[i]]); p1=np.array([rX[j1],rY[j1]]); p2=np.array([rX[j2],rY[j2]])
        seg=p2-p1; sl=np.linalg.norm(seg)
        if sl<1e-9: continue
        n=np.array([-seg[1],seg[0]])/sl; C=np.outer(n,n)
        Mi=np.array([[1,0,pi[0],-pi[1]],[0,1,pi[1],pi[0]]])
        M+=Mi.T@C@Mi; g-=2.0*(p1@C@Mi)
    M2=2.0*M; A=M2[0:2,0:2]; B=M2[0:2,2:4]; D=M2[2:4,2:4]; gu=g[0:2]; gl=g[2:4]
    try: Ai=np.linalg.inv(A+1e-9*np.eye(2))
    except: Ai=np.linalg.pinv(A)
    S=D-B.T@Ai@B; e=gl-B.T@Ai@gu
    s00,s01,s10,s11=S[0,0],S[0,1],S[1,0],S[1,1]; e0,e1=e[0],e[1]
    tS=s00+s11; dS=s00*s11-s01*s10
    a0=(s11*e0-s01*e1)**2+(-s10*e0+s00*e1)**2
    a1=4.0*((s11*e0-s01*e1)*e0+(-s10*e0+s00*e1)*e1); a2=4.0*(e0**2+e1**2)
    b4=16.0; b3=16.0*tS; b2=4.0*tS**2+8.0*dS; b1=4.0*tS*dS; b0=dS**2
    poly=np.array([b4,b3,b2-a2,b1-a1,b0-a0]); roots=np.roots(poly)
    rr=roots[np.abs(roots.imag)<1e-4].real
    W=np.diag([0.0,0.0,1.0,1.0]); be=math.inf; bx=None
    for lam in rr:
        try:
            x=-np.linalg.solve(M2+2.0*lam*W,g)
            if abs(x[2]**2+x[3]**2-1.0)>0.15: continue
            err=float(x@(M2@x)+g@x)
            if err<be: be=err; bx=x
        except: continue
    if bx is None: bx=np.linalg.lstsq(M2,-g,rcond=None)[0]
    return float(bx[0]),float(bx[1]),math.atan2(float(bx[3]),float(bx[2]))

def plicp_run(cX,cY,rX,rY,ra,rd,us,ub,q0x,q0y,q0t):
    tx,ty,th=q0x,q0y,q0t; hist=[]
    for k in range(MAX_ITERATIONS):
        Xw,Yw=roto_translate(cX,cY,tx,ty,th)
        co,di=find_correspondences(Xw,Yw,rX,rY,ra,rd,us,ub)
        if len(co)<5: break
        co=trim_correspondences(co,di)
        res=solve_plicp(cX,cY,rX,rY,co)
        if res is None: break
        tx2,ty2,th2=res
        dt=math.sqrt((tx2-tx)**2+(ty2-ty)**2); dr=abs(th2-th)
        if dr>math.pi: dr=2*math.pi-dr
        hist.append({'k':k,'tx':tx2,'ty':ty2,'theta':th2,'dt':dt,'dr':dr})
        tx,ty,th=tx2,ty2,th2
        if dt<CONV_THRESH_T and dr<CONV_THRESH_THETA: break
    return tx,ty,th,hist

def save_png(rX,rY,cX,cY,tx,ty,th,pair_name,path):
    fig,axes=plt.subplots(1,2,figsize=(16,8),facecolor='white')
    for ax,(itx,ity,ith),title in [
        (axes[0],(0,0,0),f'{pair_name} — Before (raw)'),
        (axes[1],(tx,ty,th),f'{pair_name} — After PLICP')]:
        Xw,Yw=roto_translate(cX,cY,itx,ity,ith)
        R=float(max(np.abs(np.concatenate([rX,Xw])).max(),
                    np.abs(np.concatenate([rY,Yw])).max()))*1.15
        ax.set_facecolor('white'); ax.set_aspect('equal')
        ax.scatter(rX,rY,s=6,color='#457B9D',alpha=0.75,label='Reference')
        ax.scatter(Xw,Yw,s=6,color='#E63946',alpha=0.75,label='Current')
        ax.set_xlim(-R,R); ax.set_ylim(-R,R)
        ax.invert_xaxis()   # CW rotation appears CW in image
        ax.set_xlabel('X (mm)'); ax.set_ylabel('Y (mm)')
        ax.set_title(title,fontsize=11,fontweight='bold')
        ax.legend(fontsize=8); ax.grid(True,alpha=0.3)
    plt.tight_layout()
    fig.savefig(path,dpi=120,bbox_inches='tight',facecolor='white')
    plt.close(fig)

# ======================================================================
#  MAIN
# ======================================================================

def main():
    assert len(CSV_LIST) == len(GROUND_TRUTH_POSES), \
        f"CSV_LIST has {len(CSV_LIST)} entries but GROUND_TRUTH_POSES has {len(GROUND_TRUTH_POSES)}. Must match."

    os.makedirs(OUTPUT_DIR, exist_ok=True)
    dataset_name = os.path.splitext(CSV_LIST[0])[0]
    RESULTS_CSV  = os.path.join(OUTPUT_DIR, f"{dataset_name}_plan2_results.csv")

    print("="*60)
    print("  PLICP — Plan 2: Ground Truth Guess")
    print(f"  Pairs : {len(CSV_LIST)-1}  |  q0 derived per pair from pose table")
    print("="*60)

    results = []

    for idx in range(len(CSV_LIST)-1):
        pair_name = f"Pose{idx}"
        ref_path  = os.path.join(INPUT_DIR, CSV_LIST[idx])
        cur_path  = os.path.join(INPUT_DIR, CSV_LIST[idx+1])
        cur_base  = os.path.splitext(CSV_LIST[idx+1])[0]

        # Compute q0 from ground truth pose table
        q0_tx, q0_ty, q0_theta_cw = compute_q0(GROUND_TRUTH_POSES, idx)

        print(f"\n  [{pair_name}]  q0=({q0_tx:.2f}, {q0_ty:.2f}, {q0_theta_cw:.1f}°)")

        rX,rY,ra,rd = load_scan(ref_path); rX,rY,ra,rd = sort_by_angle(rX,rY,ra,rd)
        us,ub = build_jump_tables(rd)
        cX,cY,_,_ = load_scan(cur_path)
        q0_th_ccw = -math.radians(q0_theta_cw)

        t0 = time.time()
        tx,ty,th_ccw,hist = plicp_run(cX,cY,rX,rY,ra,rd,us,ub,q0_tx,q0_ty,q0_th_ccw)
        t_ms = (time.time()-t0)*1000

        th_cw = -math.degrees(th_ccw)
        conv  = len(hist)>0 and hist[-1]['dt']<CONV_THRESH_T and hist[-1]['dr']<CONV_THRESH_THETA
        print(f"    tx={tx:.3f}  ty={ty:.3f}  θ={th_cw:.4f}°  iters={len(hist)}  {t_ms:.1f}ms  conv={conv}")

        results.append({'pair':pair_name,'ref_csv':CSV_LIST[idx],'cur_csv':CSV_LIST[idx+1],
            'q0_tx_mm':round(q0_tx,4),'q0_ty_mm':round(q0_ty,4),'q0_theta_cw':round(q0_theta_cw,4),
            'tx_mm':round(tx,4),'ty_mm':round(ty,4),'theta_cw':round(th_cw,4),
            'iterations':len(hist),'time_ms':round(t_ms,2),'converged':conv})

        if SAVE_PLOTS:
            save_png(rX,rY,cX,cY,tx,ty,th_ccw,pair_name,
                     os.path.join(OUTPUT_DIR,f"{cur_base}_plan2_alignment.png"))

        # No chaining — q0 always comes from the pose table

    fields=['pair','ref_csv','cur_csv','q0_tx_mm','q0_ty_mm','q0_theta_cw',
            'tx_mm','ty_mm','theta_cw','iterations','time_ms','converged']
    with open(RESULTS_CSV,'w',newline='') as f:
        w=csv_module.DictWriter(f,fieldnames=fields); w.writeheader(); w.writerows(results)
    print(f"\n  Saved: {RESULTS_CSV}")

if __name__=="__main__":
    main()