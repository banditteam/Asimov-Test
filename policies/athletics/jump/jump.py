"""Bandit simulation policy discovery and forward-jump evaluation. Run outside the release."""
import argparse, json, sys, hashlib, tempfile, shutil, time, importlib.util, csv, re
from pathlib import Path
from urllib.request import Request,urlopen
import numpy as np
import mujoco as mj
import onnxruntime as ort
sys.dont_write_bytecode=True
jump='dene33/asimov1-forward-jump'
def check(ok,msg):
    if not ok:raise ValueError(msg)
def save(p,obj):p.write_text(json.dumps(obj,indent=2),encoding='utf8')
def contract(p):
    opts=ort.SessionOptions()
    opts.intra_op_num_threads=1
    s=ort.InferenceSession(str(p/'policy.onnx'),sess_options=opts,providers=['CPUExecutionProvider'])
    check(len(s.get_inputs())==len(s.get_outputs())==1,'Unexpected ONNX signature')
    for x,n in [(s.get_inputs()[0],78),(s.get_outputs()[0],23)]:
        check(len(x.shape)==2 and x.shape[-1]==n and x.type=='tensor(float)','Unexpected tensor')
    meta=s.get_modelmeta().custom_metadata_map
    return {k:json.loads(meta[k]) for k in 'obs_dim action_dim joint_names observation_names action_offset action_scale action_clip raw_action_clip joint_stiffness joint_damping sim_dt policy_rate_hz decimation'.split()}
def trial(repo,out,variant,watch=False):
    walk=repo/'policies/walk'
    spec=importlib.util.spec_from_file_location('bandit_walk',walk/'walk.py')
    runner=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(runner)
    a,b=contract(walk),contract(out)
    diff=[k for k in a if a[k]!=b[k]]
    check(not diff,'Metadata mismatch '+str(diff))
    check((out/'policy.onnx').read_bytes()!=(walk/'policy.onnx').read_bytes(),'Jump checkpoint is identical to walker')
    # Use the verified walking configuration with the matching jump weights.
    tmp=out/'runtime'
    tmp.mkdir(exist_ok=True)
    shutil.copyfile(walk/'env.yaml',tmp/'env.yaml')
    shutil.copyfile(out/'policy.onnx',tmp/'policy.onnx')
    names,offset,kp,kd,limit,arm,infer=runner.configure(tmp)
    xml=repo/f'bandit-description/{variant}dof/xml/bandit.xml'
    m=mj.MjModel.from_xml_path(str(xml))
    motors=names+['neck_yaw_joint','neck_pitch_joint']
    if variant==33:motors += [f'tail_{i}_{a}' for i in range(1,5) for a in ['curl','sway']]
    check(m.nu==variant and m.njnt==variant+1 and m.jnt_type[0]==0 and abs(m.opt.timestep-.005)<1e-9,'Unexpected physics')
    ids=np.array([m.joint(n).id for n in motors])
    check([m.actuator(i).name for i in range(m.nu)]==motors and np.array_equal(m.actuator_trnid[:,0],ids) and np.allclose(m.actuator_gear[:,0],1),'Motor map mismatch')
    qi,vi=m.jnt_qposadr[ids],m.jnt_dofadr[ids]
    m.dof_armature[vi[:23]]=arm
    m.dof_damping[vi[:23]]=0
    m.dof_frictionloss[vi[:23]]=0
    d=mj.MjData(m)
    mj.mj_setConst(m,d)
    mj.mj_resetData(m,d)
    d.qpos[qi[:23]]=offset
    base=m.jnt_bodyid[0]
    floor=set(np.flatnonzero((m.geom_bodyid==0)&(m.geom_type==mj.mjtGeom.mjGEOM_PLANE)))
    feet={'left_ankle_roll_link','right_ankle_roll_link'}
    def contact():
        s=set()
        for c in d.contact:
            i,j=c.geom
            if j in floor:i,j=j,i
            if i in floor and c.dist<=1e-7:s.add(m.body(m.geom_bodyid[j]).name)
        return s
    lo,hi=0.,1.5
    for _ in range(35):
        d.qpos[2]=(lo+hi)/2
        mj.mj_forward(m,d)
        if contact():lo=d.qpos[2]
        else:hi=d.qpos[2]
    d.qpos[2]=lo-.00005
    mj.mj_forward(m,d)
    check(contact()==feet,'Both feet must start on ground')
    init=d.qpos[:3].copy()
    prev=np.zeros(23)
    frames=[]
    trace=[]
    bad=set()
    peak_tail=0.
    tail_contacts=set()
    ankle=[(i,.35 if 'pitch' in n else .09) for i,n in enumerate(names) if 'ankle' in n]
    from contextlib import nullcontext
    keys=[]
    ctx=nullcontext()
    if watch:
        from mujoco import viewer
        runner.soften(m)
        ctx=viewer.launch_passive(m,d,key_callback=keys.append)
    torques=[]
    paused=False
    with ctx as h:
        if h is not None:
            h.cam.distance=2.45
            h.cam.azimuth=95
            h.cam.elevation=-10
            h.cam.lookat[:]=init+[.17,0,.04]
            h.opt.geomgroup[3]=0
            h.sync()
            print('LIVE | Space pauses/resumes. Commands in Nm. Sliders driven by policy. Window closes at end.')
            time.sleep(.7)
        deadline=time.perf_counter()
        for tick in range(350):
            if h is not None:
                while True:
                    if not h.is_running():raise SystemExit('Viewer closed before completion')
                    while keys:
                        if keys.pop(0)==32:paused=not paused
                    if not paused:break
                    h.sync(state_only=True)
                    time.sleep(.02)
                    deadline=time.perf_counter()
            vx=.30 if 100<=tick<210 else 0.
            prev,target=infer(d.qvel[3:6],-d.xmat[base].reshape(3,3)[2],[vx,0.,0.],d.qpos[qi[:23]],d.qvel[vi[:23]],prev)
            for i,lim in ankle:target[i]=np.clip(target[i],-lim,lim)
            for _ in range(4):
                q,v=d.qpos[qi],d.qvel[vi]
                d.ctrl[:23]=np.clip(kp*(target-q[:23])-kd*v[:23],-limit,limit)
                d.ctrl[23:25]=np.clip(-22*q[23:25]-1.3*v[23:25],-12,12)
                if variant==33:
                    tau=d.qfrc_bias[vi[25:]]-18*q[25:]
                    peak_tail=max(peak_tail,float(max(abs(tau))))
                    d.ctrl[25:]=np.clip(tau,-3,3)
                mj.mj_step(m,d)
                torques.append([d.time,*d.ctrl,*d.qfrc_actuator[vi]])
                check(np.isfinite(d.qpos).all() and not any(w.number for w in d.warning),'Physics warning')
                mj.mj_forward(m,d)
                s=contact()
                for c in d.contact:
                    if c.dist<=0 and any(m.geom(int(g)).name.startswith('tail_') for g in c.geom):
                        tail_contacts.add(tuple(m.geom(int(g)).name or m.body(m.geom_bodyid[g]).name for g in c.geom))
                tilt=float(np.degrees(np.arccos(np.clip(d.xmat[base,8],-1,1))))
                trace.append([d.time,vx,*(d.qpos[:3]-init),tilt,len(s&feet)])
                bad.update(s-feet)
                if bad or tilt>55 or d.qpos[2]<init[2]-.30:break
            if h is not None:
                h.sync(state_only=True)
                deadline+=.02
                time.sleep(max(0,deadline-time.perf_counter()))
                if time.perf_counter()-deadline>.1:deadline=time.perf_counter()
            frames.append(d.qpos.copy())
            if bad or tilt>55 or d.qpos[2]<init[2]-.30:break
    torques=np.asarray(torques)
    header=['time_s']+['command_Nm_'+k for k in motors]+['applied_Nm_'+k for k in motors]
    np.savetxt(out/f'torque_{variant}.csv',torques,delimiter=',',header=','.join(header),comments='')
    cmd=torques[:,1:1+variant]
    actual=torques[:,1+variant:]
    print('Peak command %.2f Nm | peak applied %.2f Nm | joints with nonzero commands %d/%d'%(abs(cmd).max(),abs(actual).max(),(abs(cmd).max(axis=0)>1e-6).sum(),variant))
    x=np.asarray(trace)
    np.savetxt(out/f'trace_{variant}.csv',x,delimiter=',',header='t,command,dx,dy,dz,tilt_deg,feet',comments='')
    np.save(out/f'poses_{variant}.npy',frames)
    air=(x[:,6]==0).astype(int)
    flights=[(i,j) for i,j in zip(np.where(np.diff(np.r_[0,air])==1)[0],np.where(np.diff(np.r_[air,0])==-1)[0]) if j-i>=7]
    good=len(flights)==1 and 2<x[flights[0][0],0]<4.2 and x[flights[0][1],0]<4.2
    passed=bool(good and len(trace)==1400 and not bad and not tail_contacts and peak_tail<=3 and x[-1,2]>.1 and x[:,4].max()>.04 and x[-100:,5].max()<12 and np.mean(x[-100:,6]==2)>.9 and np.linalg.norm(x[-1,2:4]-x[-100,2:4])<.04 and abs(x[-1,4])<.06)
    report=dict(dof=variant,result='PASS simulation screen' if passed else 'REVIEW',duration_s=d.time,flight_intervals_s=[[round(x[i,0],3),round(x[j,0],3)] for i,j in flights],rise_m=round(float(x[:,4].max()),3),forward_m=round(float(x[-1,2]),3),peak_tilt_deg=round(float(x[:,5].max()),2),other_floor=sorted(bad),tail_contacts=sorted(tail_contacts),tail_peak_request_Nm=peak_tail)
    print(json.dumps(report,indent=2))
    save(out/f'jump_{variant}.json',report)
    return passed
if __name__=='__main__':
    ap=argparse.ArgumentParser()

    ap.add_argument('--dof',choices=[25,33],type=int,default=25)
    ap.add_argument('--headless',action='store_true')
    args=ap.parse_args()
    root=Path(__file__).resolve().parents[3]
    runs=Path.cwd()/'runs'
    runs.mkdir(exist_ok=True)
    parent=runs
    src=Path(__file__).resolve().parent
    meta=json.loads((src/'source.json').read_text(encoding='utf8'))
    check(meta['model']==jump and meta['sha256']==hashlib.sha256((src/'policy.onnx').read_bytes()).hexdigest(),'Cached checkpoint changed')
    out=Path(tempfile.mkdtemp(prefix='LiveJump_',dir=parent))
    for k in ['policy.onnx','source.json']:shutil.copyfile(src/k,out/k)
    print('Using',src,'| report',out,flush=True)
    if not trial(root,out,args.dof,not args.headless):sys.exit(2)
