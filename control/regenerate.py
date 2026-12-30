"""Usage: python regenerate.py measured_plant.json [--drive-lag 0.004 --lead 0.004]
TIP-04 mini: regenerate swing-up trajectory, TV-LQR, Kalman and balance/hang gains from a plant.json.
Structure matches firmware controller_core.h exactly (one-sample command latency, 8-state estimator,
9-state tracking error [state, c_prev-U], 10-state balance [state, c_prev, xi], 9-state hang)."""
import numpy as np, scipy.linalg as sl, json, math
DT=0.004
def params(p,mass=1.0,friction=1.0):
    J=np.zeros((3,3));h=np.zeros(3)
    for k in range(3):
        a=np.zeros(3)
        for i in range(k+1): a[i]=p['length_m'][i] if i<k else p['com_m'][k]
        h+=mass*p['mass_kg'][k]*a; J+=mass*p['mass_kg'][k]*np.outer(a,a); J[k,k]+=mass*p['inertia_kgm2'][k]
    return dict(J=J,h=h,b=np.array(p['joint_damping_Nms'])*friction,cc=np.array(p['joint_coulomb_Nm'])*friction,g=p['gravity'])
def deriv(S,U,P,coul):
    S=np.atleast_2d(S);U=np.broadcast_to(np.asarray(U,float),(len(S),))
    th=S[:,[2,4,6]];w=S[:,[3,5,7]];J=P['J'];h=P['h']
    D=th[:,:,None]-th[:,None,:]
    M=J[None]*np.cos(D)
    r=P['g']*h*np.sin(th)-h*np.cos(th)*U[:,None]-(J[None]*np.sin(D)*(w**2)[:,None,:]).sum(2)
    rel=np.stack([w[:,0],w[:,1]-w[:,0],w[:,2]-w[:,1]],1)
    tau=P['b']*rel+(P['cc']*np.tanh(rel/0.02) if coul else 0)
    r=r-np.stack([tau[:,0]-tau[:,1],tau[:,1]-tau[:,2],tau[:,2]],1)
    a=np.linalg.solve(M,r[...,None])[...,0]
    return np.stack([S[:,1],U,S[:,3],a[:,0],S[:,5],a[:,1],S[:,7],a[:,2]],1)
def rk4(S,U,P,coul,dt=DT):
    k1=deriv(S,U,P,coul);k2=deriv(S+dt/2*k1,U,P,coul);k3=deriv(S+dt/2*k2,U,P,coul);k4=deriv(S+dt*k3,U,P,coul)
    return S+dt/6*(k1+2*k2+2*k3+k4)
def jac(S,U,P,coul,eps=1e-6):
    """batched Jacobians of the 4 ms map: A (N,8,8), B (N,8)"""
    N=len(S);A=np.zeros((N,8,8))
    for i in range(8):
        d=np.zeros(8);d[i]=eps
        A[:,:,i]=(rk4(S+d,U,P,coul)-rk4(S-d,U,P,coul))/(2*eps)
    B=(rk4(S,U+eps,P,coul)-rk4(S,U-eps,P,coul))/(2*eps)
    return A,B
def rollout(x0,U,P,coul=True):
    X=np.zeros((len(U)+1,8));X[0]=x0
    for k in range(len(U)): X[k+1]=rk4(X[k],U[k],P,coul)[0]
    return X
def wrapv(a): return (a+np.pi)%(2*np.pi)-np.pi
# ---------------- trajectory (iLQR, warm start) ----------------
def ilqr(P,U0,lim,iters=60,Qf=None,verbose=True,Xref=None,Kref=None):
    N=len(U0);x0=np.array([0,0,np.pi,0,np.pi,0,np.pi,0.])
    if Qf is None: Qf=np.diag([4e4,4e3,4e4,4e3,4e4,4e3,4e4,4e3])
    ru=2e-3; wpen=2e4
    def cost(X,U):
        xf=X[-1].copy();xf[[2,4,6]]=wrapv(xf[[2,4,6]])
        pen=(np.maximum(np.abs(X[:,0])-lim['travel_m'],0)**2).sum()+(np.maximum(np.abs(X[:,1])-lim['speed_mps'],0)**2).sum()+((np.maximum(np.abs(U)-lim['accel_mps2'],0)/10)**2).sum()
        return ru*(U**2).sum()*DT+wpen*pen+xf@Qf@xf
    if Xref is not None:   # stabilised initial rollout around a reference (open-loop replay diverges)
        X=np.zeros((N+1,8));X[0]=x0;U=np.zeros(N)
        for k in range(N):
            e=X[k]-Xref[k];e[[2,4,6]]=wrapv(e[[2,4,6]])
            U[k]=U0[k]-Kref[k][:8]@e;X[k+1]=rk4(X[k],U[k],P,True)[0]
    else:
        U=U0.copy();X=rollout(x0,U,P)
    J=cost(X,U);mu=1e-6
    for it in range(iters):
        A,B=jac(X[:-1],U,P,True)
        xf=X[-1].copy();xf[[2,4,6]]=wrapv(xf[[2,4,6]])
        Vx=2*Qf@xf;Vxx=2*Qf
        kff=np.zeros(N);Kfb=np.zeros((N,8));ok=True
        for k in range(N-1,-1,-1):
            x=X[k];u=U[k]
            lx=np.zeros(8);lxx=np.zeros((8,8))
            for idx,l in((0,lim['travel_m']),(1,lim['speed_mps'])):
                ex=abs(x[idx])-l
                if ex>0: lx[idx]=2*wpen*ex*np.sign(x[idx]);lxx[idx,idx]=2*wpen
            eu=abs(u)-lim['accel_mps2']
            lu=2*ru*DT*u+(2*wpen*eu/100*np.sign(u) if eu>0 else 0);luu=2*ru*DT+(2*wpen/100 if eu>0 else 0)
            Qx=lx+A[k].T@Vx;Qu=lu+B[k]@Vx
            Qxx=lxx+A[k].T@Vxx@A[k];Quu=luu+B[k]@Vxx@B[k]+mu;Qux=B[k]@Vxx@A[k]
            if Quu<=0: ok=False;break
            kff[k]=-Qu/Quu;Kfb[k]=-Qux/Quu
            Vx=Qx+Kfb[k]*Quu*kff[k]+Kfb[k]*Qu+Qux*kff[k]
            Vxx=Qxx+np.outer(Kfb[k],Kfb[k])*Quu+np.outer(Kfb[k],Qux)+np.outer(Qux,Kfb[k]);Vxx=(Vxx+Vxx.T)/2
        if not ok: mu*=10;continue
        acc=False
        for al in(1,0.5,0.25,0.1,0.03,0.01):
            Xn=np.zeros_like(X);Xn[0]=x0;Un=np.zeros(N)
            for k in range(N):
                Un[k]=U[k]+al*kff[k]+Kfb[k]@(Xn[k]-X[k]);Xn[k+1]=rk4(Xn[k],Un[k],P,True)[0]
            if not np.all(np.isfinite(Xn)): continue
            Jn=cost(Xn,Un)
            if Jn<J: X,U,J=Xn,Un,Jn;acc=True;break
        mu=max(mu/3,1e-8) if acc else mu*10
        xf=X[-1].copy();xf[[2,4,6]]=wrapv(xf[[2,4,6]])
        if verbose: print(f'  ilqr {it:2d} cost {J:.5g} final-state err {np.abs(xf).max():.2e} step {al if acc else 0}')
        if np.abs(xf).max()<2e-4 and acc and al==1: break
        if mu>1e6: break
    return X,U
# ---------------- LQR / Kalman ----------------
def dlqr(A,B,Q,R):
    B=B.reshape(len(A),-1);S=sl.solve_discrete_are(A,B,Q,np.atleast_2d(R))
    return np.linalg.solve(np.atleast_2d(R)+B.T@S@B,B.T@S@A),S
def aug(A,B):   # [s, c_prev] with input = next command
    Aa=np.zeros((9,9));Aa[:8,:8]=A;Aa[:8,8]=B;Ba=np.zeros(9);Ba[8]=1;return Aa,Ba
H=np.zeros((4,8));H[0,0]=H[1,2]=H[2,4]=H[3,6]=1
def noise(p):
    q=2*np.pi/p.get('encoder_counts',4096)
    Rm=np.diag([(5e-5)**2/12,q*q/12,2*q*q/12,3*q*q/12])   # step quantisation, absolute angles sum relative readings
    s=p.get('kf_accel_noise',1.0)
    G=np.zeros((8,4));G[1,0]=DT;G[3,1]=G[5,2]=G[7,3]=DT
    Qn=G@np.diag([0.05**2,s**2,s**2,s**2])@G.T+1e-12*np.eye(8)
    return Qn,Rm
def kalman_ss(A,Qn,Rm):
    Pp=sl.solve_discrete_are(A.T,H.T,Qn,Rm)   # prior covariance
    return Pp@H.T@np.linalg.inv(H@Pp@H.T+Rm)
def design(p,X,U,verbose=True):
    P=params(p);N=len(U);lim=p['limits']
    up=np.zeros(8);hang=np.array([0,0,np.pi,0,np.pi,0,np.pi,0.])
    Au,Bu=jac(up[None],0.0,P,False);Au,Bu=Au[0],Bu[0]
    Ah,Bh=jac(hang[None],0.0,P,False);Ah,Bh=Ah[0],Bh[0]
    # balance: [s, c_prev, xi]
    A9,B9=aug(Au,Bu);A10=np.zeros((10,10));A10[:9,:9]=A9;A10[9,:9]=DT*A9[0];A10[9,9]=1;B10=np.r_[B9,DT*B9[0]]
    Qb=np.diag(list(p['q_diagonal'])+[0.0,p['q_integral']])
    Kb,Sb=dlqr(A10,B10,Qb,p.get('r_balance_design',0.08))
    Kh,_=dlqr(*aug(Ah,Bh),np.diag(list(np.array(p['q_diagonal'])*np.r_[0.02,0.02,0.2,1,0.2,1,0.2,1])+[0.0]),2.0)
    # TV-LQR tracking
    A,B=jac(X[:-1],U,P,True)
    Qt=np.diag(list(np.array(p['q_diagonal'])*np.array(p.get('track_scale',[1]*8)))+[0.0]);Rt=p['r_input']
    S=Sb[:9,:9].copy();Kt=np.zeros((N,9))
    for k in range(N-1,-1,-1):
        Aa,Ba=aug(A[k],B[k])
        G=Rt+Ba@S@Ba;Kk=(Ba@S@Aa)/G;Kt[k]=Kk
        S=Qt+Aa.T@S@(Aa-np.outer(Ba,Kk));S=(S+S.T)/2
    # Kalman: TV along the trajectory (prediction uses the same linearisation)
    Qn,Rm=noise(p)
    Lh=kalman_ss(Ah,Qn,Rm);Lb=kalman_ss(Au,Qn,Rm)
    Pp=sl.solve_discrete_are(Ah.T,H.T,Qn,Rm);Lt=np.zeros((N+1,8,4))
    for k in range(N+1):
        L=Pp@H.T@np.linalg.inv(H@Pp@H.T+Rm);Lt[k]=L
        Pf=(np.eye(8)-L@H)@Pp
        Ak=A[min(k,N-1)];Pp=Ak@Pf@Ak.T+Qn
    return dict(K_balance=Kb.ravel(),K_hang=Kh.ravel(),K_track=Kt,L_track=Lt,L_balance=Lb,L_hang=Lh)


def plant_tag(p):
    """32-bit tag of the plant values the tables were designed for. Written into both generated headers so the
    firmware refuses to compile swing-up and sequence tables made from different plants."""
    import hashlib
    key = json.dumps([p[k] for k in ('length_m','mass_kg','com_m','inertia_kgm2','joint_damping_Nms','joint_coulomb_Nm','cart_mass_kg')])
    return int(hashlib.sha256(key.encode()).hexdigest()[:8], 16)


def cpp_float(v):
    v=float(v)
    if not math.isfinite(v): raise ValueError("Nonfinite coefficient")
    if 0 < abs(v) < 1.1754943508222875e-38: v=0.0 # float32 normal range
    text=format(v, '.9g')
    if '.' not in text and 'e' not in text.lower(): text += '.0'
    return text+'f'

def fl(a): return ', '.join(cpp_float(v) for v in np.asarray(a,float).ravel())
def write_all(p,X,U,G,cfg,outdir_ctrl,fw_path,model_js):
    N=len(U)
    traj=dict(T=N*0.004,target=[0,0,0],dt=0.004,travel=p['limits']['travel_m'],X=np.asarray(X).T.tolist(),U=list(map(float,U)),cost=None)
    gains=dict(K_balance=G['K_balance'].tolist(),K_track=G['K_track'].tolist(),L_track=G['L_track'].tolist(),
               L_balance=G['L_balance'].tolist(),K_hang=G['K_hang'].tolist(),L_hang=G['L_hang'].tolist(),config=cfg)
    json.dump(traj,open(outdir_ctrl+'traj_final.json','w'));json.dump(gains,open(outdir_ctrl+'gains_final.json','w'))
    json.dump(p,open(outdir_ctrl+'plant_final.json','w'),indent=1)
    P=params(p)
    m=dict(plant=p,traj=dict(traj),gains=gains,J=P['J'].tolist(),h=P['h'].tolist())
    open(model_js,'w').write('const TIP_MODEL = '+json.dumps(m,separators=(',',':'))+';\nif(typeof module!=="undefined")module.exports=TIP_MODEL;\n')
    c=cfg;L=[]
    L.append('// GENERATED by control/regenerate.py - do not edit by hand.')
    L.append('// plant: '+p['description'][:150])
    L.append('#pragma once')
    L.append('#define PLANT_TAG 0x%08xu'%plant_tag(p))
    L.append('#define TIP_PARAMETERS_MEASURED %d'%(1 if p.get('hardware_parameters_measured') else 0))
    L.append('static const int TRAJ_N = %d;'%N)
    L.append('static const float P_DT = 0.004f;')
    L.append('static const float P_G = %s;'%cpp_float(p['gravity']))
    L.append('static const float P_J[3][3] = {%s,};'%fl(P['J']))
    L.append('static const float P_H[3] = {%s,};'%fl(P['h']))
    L.append('static const float P_B[3] = {%s,};'%fl(p['joint_damping_Nms']))
    L.append('static const float P_COULOMB[3] = {%s,};'%fl(p['joint_coulomb_Nm']))
    for k,n in [('abort_track_rad','C_ABORT_TRACK'),('abort_balance_rad','C_ABORT_BALANCE'),('soft_travel','C_SOFT_TRAVEL'),('accel_limit','C_ACCEL_LIMIT'),('brake_accel','C_BRAKE_ACCEL'),('speed_limit','C_SPEED_LIMIT'),('int_limit','C_INT_LIMIT'),('catch_angle','C_CATCH_ANGLE'),('catch_rate','C_CATCH_RATE'),('settle_angle','C_SETTLE_ANGLE'),('settle_rate','C_SETTLE_RATE')]:
        L.append('static const float %s = %s;'%(n,cpp_float(c[k])))
    L.append('static const int C_CATCH_AFTER = %d;'%c['catch_after'])
    L.append('static const int C_SETTLE_SAMPLES = %d;'%c['settle_samples'])
    L.append('static const float TRAJ_X[%d][8] = {%s,};'%(N+1,fl(X)))
    L.append('static const float TRAJ_U[%d] = {%s,};'%(N,fl(U)))
    L.append('static const float K_TRACK[%d][9] = {%s,};'%(N,fl(G['K_track'])))
    L.append('static const float L_TRACK[%d][8][4] = {%s,};'%(N+1,fl(G['L_track'])))
    L.append('static const float K_BALANCE[10] = {%s,};'%fl(G['K_balance']))
    L.append('static const float L_BALANCE[8][4] = {%s,};'%fl(G['L_balance']))
    L.append('static const float K_HANG[9] = {%s,};'%fl(G['K_hang']))
    L.append('static const float L_HANG[8][4] = {%s,};'%fl(G['L_hang']))
    open(fw_path,'w').write('\n'.join(L)+'\n')


# ---------------- command line: measured plant -> verified firmware tables ----------------
SIM_CASES = [('nominal', {}), ('mass -10%', {'mass': 0.9}), ('mass +10%', {'mass': 1.1}),
             ('joint friction 150%', {'friction': 1.5}), ('drive lag +1 ms', {'dlag': 0.001}), ('drive lag -1 ms', {'dlag': -0.001}), ('sensor delay 1 ms', {'sensorDelay':.001}), ('sensor delay 2 ms', {'sensorDelay':.002})]
# Margins match the original Rev6 physics tests (mass +10 %, friction 150 %) plus +/-1 ms of drive-lag uncertainty.
SIM_JS = r"""
const dir=process.argv[1],cases=JSON.parse(process.argv[2]);
const m=require(dir+'/model.js'),{evaluate}=require(dir+'/acceptance.js');
console.log(JSON.stringify(cases.map(([name,opts])=>({name,...evaluate(m,opts)}))));
"""

def validate_plant(p):
    for key in ('length_m','mass_kg','com_m','inertia_kgm2','joint_damping_Nms','joint_coulomb_Nm'):
        v=p[key]
        if len(v)!=3 or not all(math.isfinite(x) and x>=0 for x in v): raise ValueError('Invalid '+key)
        if key not in ('joint_damping_Nms','joint_coulomb_Nm') and not all(x>0 for x in v): raise ValueError('Nonpositive '+key)
    if not math.isfinite(p['cart_mass_kg']) or p['cart_mass_kg']<=0: raise ValueError('Invalid cart mass')
    if abs(p['sample_s']-.004)>1e-9: raise ValueError('Firmware requires 4 ms control sample')
    if max(p['joint_coulomb_Nm'])>3e-5: raise ValueError('Joint friction exceeds validated design range')



def main():
    import argparse, os, shutil, subprocess, tempfile
    from pathlib import Path
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('plant', help='plant.json from measure.py (hardware_parameters_measured true) or mini_plant.py')
    ap.add_argument('--lead', type=float, default=0.003, help='LAG_COMP_S set in hardware_config.h (default 0.003)')
    ap.add_argument('--drive-lag', type=float, default=0.003, help='drive lag (s) from fit_lag.py for the checks')
    ap.add_argument('--arduino-cli', default='arduino-cli', help='Path to Arduino CLI; ESP32 core 3.3.0 required')
    ap.add_argument('--cli-config', help='Optional Arduino CLI configuration YAML')
    ap.add_argument('--packages', help='Legacy original-ESP32 option; use Arduino CLI for ESP32-S3')
    ap.add_argument('--validate-only', action='store_true', help='Generate and test but never install')
    a = ap.parse_args()
    if a.packages:
        ap.error('--packages targets the original ESP32. Use --arduino-cli with the ESP32-S3 core installed.')
    if not all(math.isfinite(v) and 0 <= v <= .012 for v in (a.lead,a.drive_lag)):
        raise SystemExit('Lag and lead must be finite, 0..0.012 seconds')
    root = Path(__file__).resolve().parents[1]; ctrl = root / 'control'
    p = json.load(open(a.plant)); t = json.load(open(ctrl / 'traj_final.json')); g = json.load(open(ctrl / 'gains_final.json'))
    validate_plant(p)
    p.setdefault('r_balance_design', 0.08)
    P = params(p); X0 = np.array(t['X']).T; U0 = np.array(t['U'])
    print('1/4 re-optimising the swing-up for this plant (warm start from the current trajectory)...')
    X, U = ilqr(P, U0, p['limits'], iters=60, Xref=X0, Kref=np.array(g['K_track']), verbose=False)
    xf = X[-1].copy(); xf[[2, 4, 6]] = wrapv(xf[[2, 4, 6]])
    lim = p['limits']
    print(f'    final-state error {np.abs(xf).max():.1e}, |x| max {np.abs(X[:,0]).max()*1000:.0f} mm (plan {lim["travel_m"]*1000:.0f}), '
          f'|v| max {np.abs(X[:,1]).max():.2f} m/s, |u| max {np.abs(U).max():.1f} m/s^2')
    if np.abs(xf).max() > 1e-3 or np.abs(X[:, 0]).max() > lim['travel_m'] + 0.005:
        raise SystemExit('Trajectory did not converge inside the limits. Parameters may be too far from the design; '
                         'do not install. Check the measurements.')
    print('2/4 designing TV-LQR, Kalman, balance and hang gains...')
    G = design(p, X, U)
    cfg = dict(g['config']); cfg['soft_travel'] = lim['soft_travel_m']
    tmp = Path(tempfile.mkdtemp()); (tmp / 'sim').mkdir(); (tmp / 'ctrl').mkdir()
    write_all(p, X, U, G, cfg, str(tmp / 'ctrl') + '/', str(tmp / 'trajectory_data.h'), str(tmp / 'sim' / 'model.js'))
    shutil.copy(root / 'simulation' / 'physics.js', tmp / 'sim' / 'physics.js')
    shutil.copy(root / 'simulation' / 'acceptance.js', tmp / 'sim' / 'acceptance.js')
    print('3/4 closed-loop checks in the browser simulator physics...')
    lead = a.lead
    cases = []
    for n, o in SIM_CASES:          # every case uses the drive as it will really be configured
        o = dict(o); o['lag'] = max(0.001, a.drive_lag + o.pop('dlag', 0.0)); o['lead'] = lead; cases.append((n, o))
    print(f'    drive lag {a.drive_lag*1000:.1f} ms, LAG_COMP_S {lead*1000:.1f} ms')
    ok = True
    try:
        r = subprocess.run(['node', '-e', SIM_JS, str(tmp / 'sim'), json.dumps(cases)], capture_output=True, text=True, timeout=900)
        res = json.loads(r.stdout)
        for c in res:
            print(f"    {'PASS' if c['ok'] else 'FAIL'}  {c['name']:40s} {c['mode']} {c['reason'] or ''} {c['failure'] or ''} motor {c['motor']:.2f}")
            ok &= c['ok']
    except (FileNotFoundError, json.JSONDecodeError, subprocess.TimeoutExpired) as e:
        print('    Node.js not available or the check failed to run:', e); ok = False
    if not ok:
        raise SystemExit(f'Not installed. Generated files left in {tmp} for inspection.')
    # Compile BOTH firmware paths with generated tables before installing anything.
    build = tmp / 'triple_pendulum'
    shutil.copytree(root / 'firmware' / 'triple_pendulum', build)
    shutil.copy(tmp / 'trajectory_data.h', build / 'trajectory_data.h')
    hp = build / 'hardware_config.h'
    config_text = hp.read_text()
    import re
    config_text = re.sub(r'const float LAG_COMP_S = [^;]+;', 'const float LAG_COMP_S = '+cpp_float(a.lead)+';', config_text)
    hp.write_text(config_text)
    cli=[a.arduino_cli]
    if a.cli_config: cli += ['--config-file', a.cli_config]
    for bench in (0,1):
        command=cli+['compile','--fqbn','esp32:esp32:esp32s3:FlashSize=16M,FlashMode=qio,PSRAM=opi,PartitionScheme=app3M_fat9M_16MB,CDCOnBoot=default,UploadMode=default','--build-property',f'compiler.cpp.extra_flags=-DBENCH_J1_ONLY={bench}',str(build)]
        subprocess.run(command, check=True, timeout=600)
    if a.validate_only:
        print('Validated, not installed. Staged files:',tmp); return
    old_check=(root/'simulation/model.js').read_text(encoding='utf-8').strip()
    if old_check not in (root/'simulation/OPEN_SIMULATION.html').read_text(encoding='utf-8'):
        raise RuntimeError('Embedded model mismatch; run sync_simulation.py before regenerating')
    print('4/4 installing compiled tables (firmware, design snapshots, simulator)...')
    for f in ('plant_final.json', 'traj_final.json', 'gains_final.json'):
        shutil.copy(tmp / 'ctrl' / f, ctrl / f)
    shutil.copy(tmp / 'trajectory_data.h', root / 'firmware' / 'triple_pendulum' / 'trajectory_data.h')
    shutil.copy(hp, root / 'firmware' / 'triple_pendulum' / 'hardware_config.h')
    new_model = open(tmp / 'sim' / 'model.js', encoding='utf-8').read()
    old_model = open(root / 'simulation' / 'model.js', encoding='utf-8').read()
    html_p = root / 'simulation' / 'OPEN_SIMULATION.html'; html = open(html_p, encoding='utf-8').read()
    if old_model.strip() in html: open(html_p, 'w', encoding='utf-8').write(html.replace(old_model.strip(), new_model.strip()))
    else: raise RuntimeError('Embedded model mismatch; run sync_simulation.py before regenerating')
    open(root / 'simulation' / 'model.js', 'w', encoding='utf-8').write(new_model)
    print('Done. TIP_PARAMETERS_MEASURED =', 1 if p.get('hardware_parameters_measured') else 0,
          '- recompile and re-flash the firmware.')


if __name__ == '__main__':
    main()
