import argparse, json, sys, hashlib, tempfile, shutil, time, importlib.util, csv, re
from pathlib import Path
from urllib.request import Request,urlopen
import numpy as np
import mujoco as mj
import onnxruntime as ort
sys.dont_write_bytecode=True
import yaml,math
model='Menlo/asimov1-locomotion-26-10-17-upper-body-blind'
def armplan(m,d,qi,ids,names,offset):
    idx=[names.index('right_'+k+'_joint') for k in ('shoulder_pitch','shoulder_roll','shoulder_yaw','elbow')]
    q=qi[idx]
    limits=m.jnt_range[ids[idx]]
    low=np.maximum(limits[:,0]+.04,offset[idx]-2.45)
    high=np.minimum(limits[:,1]-.04,offset[idx]+2.45)
    wrist=m.body('right_wrist_yaw_link').id
    elbow=m.body('right_elbow_link').id
    shoulder=m.body('right_shoulder_pitch_link').id
    origin=d.xpos[shoulder].copy()
    tmp=mj.MjData(m)
    tmp.qpos[:]=d.qpos
    rng=np.random.default_rng(45)
    def solve(y,prior,rad):
        best=1e9
        for a in rng.uniform(np.maximum(low,prior-rad),np.minimum(high,prior+rad),(6000,4)):
            tmp.qpos[q]=a
            mj.mj_kinematics(m,tmp)
            w=tmp.xpos[wrist]-origin
            e=tmp.xpos[elbow]-origin
            score=np.sum((w-[.16,y,.155])**2)+.32*np.sum((e-[.15,-.15,-.03])**2)+.0009*np.sum((a-prior)**2)
            if score<best:best,ans=score,a
        return ans
    center=solve(-.185,offset[idx],2.45)
    left,right=[solve(y,center,.5) for y in (-.095,-.27)]
    def pose(t):
        u=np.clip(min((t-2)/1.6,(8-t)/1.6),0,1)
        blend=u*u*(3-2*u)
        phase=np.clip((t-3.6)/2.8,0,1)
        target=(left+right)/2+(left-right)*.5*np.sin(6*np.pi*phase)*np.sin(np.pi*phase)**.5
        return idx,offset[idx]+blend*(target-offset[idx])
    return pose,wrist,shoulder
def check(ok,msg):
    if not ok:raise ValueError(msg)
def save(p,obj):p.write_text(json.dumps(obj,indent=2),encoding='utf8')
def trial(repo,out,variant,folder,wave,watch=False):
    walk=repo/'policies/walk'
    spec=importlib.util.spec_from_file_location('bandit_walk',walk/'walk.py')
    runner=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(runner)
    names,offset,kp,kd,limit,arm,_=runner.configure(walk)
    cfg=yaml.safe_load((folder/'env.yaml').read_text(encoding='utf8').replace('!!python/tuple','').replace('!!python/object/apply:builtins.slice',''))
    opts=ort.SessionOptions()
    opts.intra_op_num_threads=1
    sess=ort.InferenceSession(str(folder/'policy.onnx'),sess_options=opts,providers=['CPUExecutionProvider'])
    inp=sess.get_inputs()[0]
    check(inp.shape[-1]==45 and sess.get_outputs()[0].shape[-1]==12,'Unexpected model dimensions')
    meta=sess.get_modelmeta().custom_metadata_map
    actions=cfg['actions']['joint_pos']
    legs=[n for n in names if any(k in n for k in ['hip','ankle','knee'])]
    order=json.loads(meta.get('joint_names','[]'))
    if len(order)!=12:order=[n for n in actions['joint_names'] if n in legs]
    check(sorted(order)==sorted(legs) and len(order)==12,'Action map mismatch')
    ia=[names.index(n) for n in order]
    obs=cfg['observations']['policy']
    def slot(kind):
        keys=sorted(k for k in obs if k.startswith('joint_'+kind) and isinstance(obs[k],dict))
        mapped=[n for k in keys for n in obs[k]['params']['asset_cfg']['joint_names'] if n in legs]
        check(sorted(mapped)==sorted(legs),'Observation order unclear '+str(keys))
        return [names.index(n) for n in mapped]
    ix=slot('pos')
    check(ix==slot('vel'),'Velocity map differs')
    def field(k,default):
        v=np.asarray(json.loads(meta.get(k,'null')),dtype=float)
        return v if v.shape==(12,) else np.asarray(default)
    offset[ia]=field('action_offset',offset[ia])
    kp[ia]=field('joint_stiffness',kp[ia])
    kd[ia]=field('joint_damping',kd[ia])
    scale=field('action_scale',[.08 if 'ankle_roll' in n else .25 for n in order])
    print('45 inputs | 12 leg actions | 11 independent upper targets | Bandit motor caps')
    def infer(omega,g,cmd,pos,vel,prev):
        x=np.concatenate([omega*.25,g,cmd,(pos-offset)[ix],vel[ix]*.1,prev]).astype('f')[None,:]
        raw=sess.run(None,{inp.name:x})[0][0].astype(float)
        target=offset.copy()
        target[ia]+=scale*raw
        return raw,target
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
    prev=np.zeros(12)
    hand=[]
    if wave:pose,wrist,shoulder=armplan(m,d,qi,ids,names,offset)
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
            h.cam.azimuth=153
            h.cam.elevation=-10
            h.cam.lookat[:]=init+[.17,0,.04]
            h.opt.geomgroup[3]=0
            h.sync()
            print('LIVE | Space pauses/resumes. Commands in Nm. Sliders driven by policy. Window closes at end.')
            time.sleep(.7)
        deadline=time.perf_counter()
        for tick in range(500):
            if h is not None:
                while True:
                    if not h.is_running():raise SystemExit('Viewer closed before completion')
                    while keys:
                        if keys.pop(0)==32:paused=not paused
                    if not paused:break
                    h.sync(state_only=True)
                    time.sleep(.02)
                    deadline=time.perf_counter()
            vx=0.
            prev,target=infer(d.qvel[3:6],-d.xmat[base].reshape(3,3)[2],[vx,0.,0.],d.qpos[qi[:23]],d.qvel[vi[:23]],prev)
            if wave:
                idx,goal=pose(d.time)
                target[idx]=goal
                hand.append(d.xpos[wrist]-d.xpos[shoulder])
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
                if bad or tilt>30 or d.qpos[2]<init[2]-.30:break
            if h is not None:
                h.sync(state_only=True)
                deadline+=.02
                time.sleep(max(0,deadline-time.perf_counter()))
                if time.perf_counter()-deadline>.1:deadline=time.perf_counter()
            frames.append(d.qpos.copy())
            if bad or tilt>30 or d.qpos[2]<init[2]-.30:break
    torques=np.asarray(torques)
    header=['time_s']+['command_Nm_'+k for k in motors]+['applied_Nm_'+k for k in motors]
    np.savetxt(out/f'torque_{variant}.csv',torques,delimiter=',',header=','.join(header),comments='')
    cmd=torques[:,1:1+variant]
    actual=torques[:,1+variant:]
    print('Peak command %.2f Nm | peak applied %.2f Nm | joints with nonzero commands %d/%d'%(abs(cmd).max(),abs(actual).max(),(abs(cmd).max(axis=0)>1e-6).sum(),variant))
    x=np.asarray(trace)
    np.savetxt(out/f'trace_{variant}.csv',x,delimiter=',',header='t,command,dx,dy,dz,tilt_deg,feet',comments='')
    np.save(out/f'poses_{variant}.npy',frames)
    drift=float(np.max(np.linalg.norm(x[:,2:4],axis=1)))
    peak=float(x[:,5].max())
    result=dict(duration=d.time,peak_tilt=peak,drift=drift,other_ground=sorted(bad),contacts=sorted(tail_contacts))
    ok=len(x)==2000 and not bad and not tail_contacts and peak<12 and drift<.10 and np.mean(x[:,6]==2)>.85 and peak_tail<=3
    if wave:
        h=np.asarray(hand)[180:320]
        result.update(wrist_height_above_shoulder=float(h[:,2].max()) if len(h) else -1,lateral_range=float(np.ptp(h[:,1])) if len(h) else 0)
        ok=ok and result['wrist_height_above_shoulder']>0 and result['lateral_range']>.04
    result['result']='PASS' if ok else 'REVIEW'
    print(result,flush=True)
    save(out/'report.json',result)
    return ok
if __name__=='__main__':
    p=argparse.ArgumentParser()

    p.add_argument('--dof',type=int,choices=[25,33],default=25)
    p.add_argument('--view',action='store_true')
    args=p.parse_args()
    root=Path(__file__).resolve().parents[3]
    runs=Path.cwd()/'runs'
    runs.mkdir(exist_ok=True)
    folder=Path(__file__).resolve().parent
    work=Path(tempfile.mkdtemp(prefix='Upper_',dir=runs))
    print('Reports',work,'revision',json.loads((folder/'source.json').read_text())['revision'],flush=True)
    for name in ['stand','wave']+(['live'] if args.view else []):
        print(name,flush=True)
        out=work/name
        out.mkdir()
        if not trial(root,out,args.dof,folder,name!='stand',name=='live'):sys.exit(2)
