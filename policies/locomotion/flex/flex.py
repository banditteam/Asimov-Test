"""Offline Asimov ONNX test in native Bandit MuJoCo. No device interface."""
import argparse, json, re, time, math, tempfile, csv, traceback
from pathlib import Path
import numpy as np
import onnxruntime as ort
import mujoco as mj
import yaml

def check(ok,msg):
    if not ok: raise ValueError(msg)

def configure(folder):
    cfg=yaml.safe_load((folder/'env.yaml').read_text(encoding='utf8').replace('!!python/tuple','').replace('!!python/object/apply:builtins.slice',''))
    opts=ort.SessionOptions()
    opts.intra_op_num_threads=1
    s=ort.InferenceSession(str(folder/'policy.onnx'),sess_options=opts,providers=['CPUExecutionProvider'])
    meta=s.get_modelmeta().custom_metadata_map
    def field(k):return json.loads(meta[k])
    names=field('joint_names')
    a=cfg['actions']['joint_pos']
    check(names==a['joint_names'] and len(set(names))==23,'Joint names mismatch')
    obs=cfg['observations']['policy']
    def order(kind):
        return [n for slot in ['01','23','45'] for n in obs['joint_'+kind+'_slot'+slot]['params']['asset_cfg']['joint_names']]
    orderpos=order('pos')
    check(orderpos==order('vel') and sorted(orderpos)==sorted(names),'Observation map mismatch')
    ix=[names.index(n) for n in orderpos]
    robot=cfg['scene']['robot']
    settings=[]
    for n in names:
        hits=[g for g in robot['actuators'].values() if any(re.fullmatch(pattern,n) for pattern in g['joint_names_expr'])]
        check(len(hits)==1,'Actuator map: '+n)
        settings.append(hits[0])
    def vec(k):return np.array([g[k] for g in settings])
    kp,kd,limit,arm=map(vec,['stiffness','damping','effort_limit','armature'])
    offset=np.array(field('action_offset'))
    scale=np.array(field('action_scale'))
    nominal=[next(v for p,v in robot['init_state']['joint_pos'].items() if re.fullmatch(p,n)) for n in names]
    for x,y in [(kp,field('joint_stiffness')),(kd,field('joint_damping')),(offset,nominal),(scale,[a['scale'][n] for n in names])]:
        np.testing.assert_allclose(x,y,rtol=1e-6)
    clip=np.array([next((v for p,v in a['clip'].items() if re.fullmatch(p,n)),[-np.inf,np.inf]) for n in names])
    check(cfg['decimation']==4 and cfg['sim']['dt']==.005 and field('policy_rate_hz')==50,'Unexpected timing')
    flex=ort.InferenceSession(str(Path(__file__).with_name("policy.onnx")),sess_options=opts,providers=["CPUExecutionProvider"])
    inp=flex.get_inputs()[0]
    check(inp.shape[-1]==80 and flex.get_outputs()[0].shape[-1]==23,"Expected 80/23 Flex")
    fm=flex.get_modelmeta().custom_metadata_map
    if "joint_names" in fm:
        check(json.loads(fm["joint_names"])==names,"Flex joint order differs")
    else:
        import ast
        text=Path(__file__).with_name("env.yaml").read_text(encoding="utf8")
        cfg2=yaml.safe_load(text.replace("!!python/tuple","").replace("!!python/object/apply:builtins.slice",""))
        check(cfg2["actions"]["joint_pos"]["joint_names"]==names,"Cannot confirm Flex joint order")
    if "action_offset" in fm:offset=np.array(json.loads(fm["action_offset"]))
    if "action_scale" in fm:check(np.allclose(json.loads(fm["action_scale"]),.25),"Flex scale changed")
    print("Flex experimental | Bandit PD, armature and torque caps | no firmware filter or added delay")
    phase=0.
    def infer(omega,gravity,cmd,pos,vel,prev):
        nonlocal phase
        x=np.concatenate([omega*.25,gravity,cmd,(pos-offset)[ix],vel[ix]*.1,prev]).astype('f')[None,:]
        check(x.shape==(1,78) and np.isfinite(x).all(),'Bad observation')
        speed=np.linalg.norm(cmd[:2])+abs(cmd[2])
        if speed<=.1:
            phase=0.
            clock=[0.,0.]
        else:
            clock=[np.sin(2*np.pi*phase),np.cos(2*np.pi*phase)]
            phase=(phase+.02/np.interp(speed,[.2,.8],[.8,.7]))%1.
        x=np.concatenate((x[0],clock)).astype("f")[None,:]
        raw=flex.run(None,{inp.name:x})[0][0].astype(float)
        check(raw.shape==(23,) and np.isfinite(raw).all(),'Bad action')
        target=offset+.25*raw
        for i,n in enumerate(names):
            if "ankle" in n:
                bound=.35 if "pitch" in n else .10
                target[i]=np.clip(target[i],-bound,bound)
        return raw,target
    return names,offset,kp,kd,limit,arm,infer

import subprocess,sys,shutil

def hardware(log):
    if sys.platform!='win32':return
    command="""$ErrorActionPreference='Continue'
    (Get-CimInstance Win32_Processor) | ForEach-Object { "CPU: $($_.Name) | cores $($_.NumberOfCores) | threads $($_.NumberOfLogicalProcessors)" }
    $o=Get-CimInstance Win32_OperatingSystem
    "RAM free/total GiB: {0:N1}/{1:N1}" -f ($o.FreePhysicalMemory/1MB),($o.TotalVisibleMemorySize/1MB)
    Get-CimInstance Win32_VideoController | ForEach-Object { "GPU: $($_.Name) | driver $($_.DriverVersion) | $($_.CurrentHorizontalResolution)x$($_.CurrentVerticalResolution) $($_.CurrentRefreshRate)Hz" }
    if(Get-Command nvidia-smi -ErrorAction SilentlyContinue){nvidia-smi --query-gpu=name,memory.total,memory.used,utilization.gpu,temperature.gpu --format=csv}
    """
    try:log(subprocess.run(['powershell.exe','-NoProfile','-Command',command],capture_output=True,text=True,errors='replace',timeout=25).stdout.strip())
    except Exception as e:log('Hardware query: '+str(e))

def soften(m,film=False):
    m.vis.headlight.ambient[:]=.30
    m.vis.headlight.diffuse[:]=.33
    m.vis.headlight.specular[:]=.025
    m.light_diffuse[:]*=.48
    m.light_ambient[:]*=.4
    m.light_specular[:]*=.07
    m.mat_specular[:]*=.15
    m.mat_reflectance[:]=0
    m.vis.quality.shadowsize=1536 if film else 512
    if not film:m.light_castshadow[:]=False
    m.vis.quality.offsamples=2 if film else 0

def camera():
    cam=mj.MjvCamera()
    mj.mjv_defaultCamera(cam)
    cam.distance=2.35
    cam.azimuth=121
    cam.elevation=-7
    return cam

def renderer(m,w,h):
    m.vis.global_.offwidth=w
    m.vis.global_.offheight=h
    return mj.Renderer(m,height=h,width=w)

def frame(render,d,cam,soft,film=False):
    render.update_scene(d,camera=cam)
    if soft:
        render.scene.flags[mj.mjtRndFlag.mjRND_REFLECTION]=0
        if not film:render.scene.flags[mj.mjtRndFlag.mjRND_SHADOW]=0
    return render.render()

def benchmark(m,d,log):
    cam=camera()
    cam.lookat[:]=d.qpos[:3]+[0,0,.06]
    log('Mesh triangles in assets: %d | lights: %d | shadow map: %d | MSAA samples: %d'%(sum(m.mesh_facenum),m.nlight,m.vis.quality.shadowsize,m.vis.quality.offsamples))
    for soft in (False,True):
        if soft:soften(m)
        with renderer(m,1280,720) as ren:
            if not soft:
                try:
                    from OpenGL import GL
                    log('OpenGL renderer: '+GL.glGetString(GL.GL_RENDERER).decode())
                except Exception as e: log('Renderer name unavailable: '+str(e))
            costs=[]
            for i in range(25):
                cam.azimuth=121+.08*i
                t=time.perf_counter()
                frame(ren,d,cam,soft)
                costs.append(1000*(time.perf_counter()-t))
            log('720p offscreen incl readback %s: median %.2f ms | p95 %.2f ms'%('light' if soft else 'original',np.median(costs[5:]),np.percentile(costs[5:],95)))

def encode(m,d,frames,out,log):
    exe=shutil.which('ffmpeg')
    try:
        import imageio_ffmpeg
        exe=imageio_ffmpeg.get_ffmpeg_exe()
    except ImportError:pass
    check(exe,'Install imageio-ffmpeg with the same Python environment')
    w,h=1920,1080
    cam=camera()
    path=out/'Bandit_1080p50.mp4'
    pts=np.array(frames)
    np.save(out/'poses_50Hz.npy',pts)
    # Center on a filtered pelvis track, preserving the actual simulated pose.
    kernel=np.hanning(41); kernel/=kernel.sum()
    track=np.stack([np.convolve(np.pad(axis,20,mode='edge'),kernel,'valid') for axis in pts[:,:3].T],axis=1)
    with renderer(m,w,h) as ren:
        proc=subprocess.Popen([exe,'-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s','1920x1080','-r','50','-i','-','-an','-c:v','libx264','-preset','veryfast','-crf','16','-pix_fmt','yuv420p','-movflags','+faststart',str(path)],stdin=subprocess.PIPE)
        try:
            for i,q in enumerate(pts):
                d.qpos[:]=q
                mj.mj_kinematics(m,d)
                mj.mj_forward(m,d)
                cam.lookat[:]=track[i]+[0,0,.06]
                proc.stdin.write(frame(ren,d,cam,True,True).tobytes())
                if i%100==0:log('Rendering %d/%d'%(i+1,len(pts)))
        finally:
            proc.stdin.close()
            proc.wait()
        check(proc.returncode==0,'Video encoding failed')
    log('MP4: '+str(path))

def run(args,log,out):
    profile=args.mode=='check'
    film=args.mode=='film'
    args.no_viewer=profile or film or args.mode=='test'
    if profile:hardware(log)

    from contextlib import nullcontext
    root=Path(__file__).resolve().parents[3]
    folder=root/'policies/walk'
    names,offset,kp,kd,limit,arm,infer=configure(folder)
    live=root/'bandit-description'/('25dof' if args.tail=='base' else '33dof')/'xml/bandit.xml'
    all_names=names+['neck_yaw_joint','neck_pitch_joint']
    extended=args.tail!='base'
    if extended:
        all_names += [f'tail_{i}_{axis}' for i in range(1,5) for axis in ('curl','sway')]
    N=len(all_names)
    m=mj.MjModel.from_xml_path(str(live))
    log('Live MJCF: '+str(live))
    check([m.actuator(i).name for i in range(m.nu)]==all_names,'Unexpected motor order')
    check(m.nu==N and m.njnt==N+1 and m.jnt_type[0]==mj.mjtJoint.mjJNT_FREE and abs(m.opt.timestep-.005)<1e-9 and m.opt.gravity[2]<0,'Expected mapped motors and a floating base')
    ids=np.array([m.joint(n).id for n in all_names])
    qi=m.jnt_qposadr[ids]; vi=m.jnt_dofadr[ids]
    check(len(set(ids))==N and np.all(m.jnt_type[ids]==mj.mjtJoint.mjJNT_HINGE),'Joint mapping failed')
    check(not np.any(m.jnt_stiffness[ids]),'Unexpected passive springs')
    check(np.array_equal(m.actuator_trnid[:,0],ids) and np.all(m.actuator_trntype==mj.mjtTrn.mjTRN_JOINT) and np.allclose(m.actuator_gear[:,0],1),'Expected one unit-gear motor per mapped joint')
    joint_bounds=m.jnt_actfrcrange[ids].copy()
    joint_bounds[~m.jnt_actfrclimited[ids].astype(bool)]=[-np.inf,np.inf]
    gc=m.jnt_actgravcomp[ids].astype(bool)
    for i,(lo,hi) in enumerate(joint_bounds):
        if lo>m.actuator_forcerange[i,0] or hi<m.actuator_forcerange[i,1]:
            log(f'Joint limit tighter than motor range: {all_names[i]} [{lo:g}, {hi:g}] Nm')
    m.dof_armature[vi[:23]]=arm
    m.dof_damping[vi[:23]]=0
    m.dof_frictionloss[vi[:23]]=0
    d=mj.MjData(m)
    mj.mj_setConst(m,d)
    mj.mj_resetData(m,d)
    d.qpos[qi[:25]]=np.r_[offset,0.,0.]
    body=m.jnt_bodyid[0]
    floor=set(np.flatnonzero((m.geom_bodyid==0)&(m.geom_type==mj.mjtGeom.mjGEOM_PLANE)))
    def contacts():
        result=set()
        for c in d.contact:
            i,j=map(int,c.geom)
            if j in floor:i,j=j,i
            if i in floor and c.dist<=1e-7:result.add(m.body(m.geom_bodyid[j]).name)
        return result
    def place(z):
        d.qpos[2]=z
        mj.mj_forward(m,d)
        return contacts()
    low,high=0.,1.5
    check(place(low) and not place(high),'Floor search failed')
    for _ in range(34):
        mid=(low+high)/2
        if place(mid):low=mid
        else:high=mid
    feet={'left_ankle_roll_link','right_ankle_roll_link'}
    initial=place(low-.00005)
    check(initial and initial<=feet,'Unexpected initial contacts: '+str(initial))
    start=d.qpos[:3].copy()
    log('80 inputs / 23 outputs | 50 Hz | 200 Hz physics | no injected delay/noise | neck PD | stock contact model')
    log('Initial pelvis Z %.4f m | command vx %.2f after 2 s'%(start[2],args.vx))
    if not profile:soften(m,film)
    if not args.no_viewer: log(f'{N} motor controls (Nm). Auto-start. Space: pause/resume. R: restart. Policy overwrites sliders.')
    keys=[]
    if args.no_viewer: context=nullcontext()
    else:
        from mujoco import viewer
        context=viewer.launch_passive(m,d,key_callback=keys.append)
    q0=d.qpos.copy()
    with context as view:
        if view is not None:
            view.cam.distance=2.3
            view.cam.azimuth=55
            view.cam.elevation=-10
            view.opt.geomgroup[5]=0
            view.opt.geomgroup[3]=0
            view.cam.lookat[:]=start+[0,0,.08]
            view.sync()
        trial=0
        while True:
            trial+=1
            mj.mj_resetData(m,d)
            d.qpos[:]=q0
            mj.mj_forward(m,d)
            prev=np.zeros(23)
            x2=None
            peak=drop=travel=force=0.
            hits=np.zeros(N,dtype=int)
            peakerr=maxtau=maxvel=0.
            contacts_tail=set()
            tg={m.geom(f'tail_{i}_{k}').id for i in range(5) for k in 'ab'} if extended else set()
            freq=np.repeat(np.arange(4),2)
            angles=np.deg2rad([3,5,4,7,6,9,8,12])
            mask=np.tile({'curl':[1,0],'sway':[0,1],'wave':[1,1]}.get(args.tail,[0,0]),4)
            log('Tail mode '+args.tail)
            costs=[]; frames=[]; wall=time.perf_counter(); deadline=wall
            tick=both=left=right=0
            paused=restart=False
            stop=''
            with (out/f'trace_{trial}.csv').open('w',newline='') as f:
                writer=csv.writer(f)
                writer.writerow(['t','command_vx','x','y','z','tilt_deg','left','right']+['applied_Nm_'+n for n in all_names]+['command_Nm_'+n for n in all_names])
                while tick<round(args.duration*50):
                    now=time.monotonic()
                    if view is not None:
                        if not view.is_running():stop='Viewer closed';break
                        while keys:
                            key=keys.pop(0)
                            if key==32:paused=not paused
                            if key in (82,114):restart=True
                        if restart:break
                        if paused:
                            view.sync()
                            deadline=time.perf_counter(); time.sleep(.02)
                            continue
                    if tick==100:x2=d.qpos[0]
                    cmd=[args.vx if tick>=100 else 0.,0.,0.]
                    R=d.xmat[body].reshape(3,3)
                    t0=time.perf_counter()
                    prev,target=infer(d.qvel[3:6],-R[2],cmd,d.qpos[qi[:23]],d.qvel[vi[:23]],prev)
                    t1=time.perf_counter(); physics=0.
                    for _ in range(4):
                        q=d.qpos[qi]; v=d.qvel[vi]
                        target=np.clip(target,*m.jnt_range[ids[:23]].T) if np.all(m.jnt_limited[ids[:23]]) else target
                        d.ctrl[:23]=np.clip(kp*(target-q[:23])-kd*v[:23],-limit,limit)
                        d.ctrl[23:25]=np.clip(-22*q[23:25]-1.3*v[23:25],-12,12)
                        if extended:
                            phase=2*np.pi*max(0.,d.time-1.)/3
                            ref=angles*mask*np.sin(phase*np.tile([1,2],4)-.56*freq)*np.sin(phase/2)**2
                            error=ref-q[25:]
                            tau=d.qfrc_bias[vi[25:]]+18*error
                            peakerr=max(peakerr,float(np.max(abs(error))))
                            maxvel=max(maxvel,float(np.max(abs(v[25:]))))
                            maxtau=max(maxtau,float(np.max(abs(tau))))
                            d.ctrl[25:]=np.clip(tau,-3,3)
                        t2=time.perf_counter(); mj.mj_step(m,d); physics+=time.perf_counter()-t2
                        check(np.isfinite(d.qpos).all() and not any(w.number for w in d.warning),'Physics warning or invalid state')
                        if extended:
                            for con in d.contact:
                                if con.dist<=0 and tg.intersection(con.geom):
                                    contacts_tail.add(tuple(m.geom(int(g)).name or m.body(m.geom_bodyid[g]).name for g in con.geom))
                        # Validate motor output first, then transmission and joint-level limits.
                        motor=np.clip(d.ctrl,*m.actuator_forcerange.T)
                        before=motor.copy()
                        if gc.any():before[gc]+=d.qfrc_gravcomp[vi[gc]]
                        expected=np.clip(before,*joint_bounds.T)
                        actual=d.qfrc_actuator[vi].copy()
                        bad=~np.isclose(d.actuator_force,motor,atol=1e-6)|~np.isclose(actual,expected,atol=1e-6)
                        if bad.any():
                            for i in np.flatnonzero(bad):
                                log(f'UNEXPECTED t={d.time:.4f} {all_names[i]} ctrl={d.ctrl[i]:.5f} motor={d.actuator_force[i]:.5f} limits={joint_bounds[i]} expected={expected[i]:.5f} applied={actual[i]:.5f}')
                            raise ValueError('Unexplained torque mismatch. See report.txt')
                        clipped=abs(before-expected)>1e-6
                        for i in np.flatnonzero(clipped & (hits==0)):
                            log(f'LIMIT t={d.time:.3f}s {all_names[i]} motor={motor[i]:+.3f} applied={actual[i]:+.3f} Nm')
                        hits+=clipped
                        force=max(force,float(abs(actual).max()))
                    tick+=1
                    mj.mj_forward(m,d)
                    if film: frames.append(d.qpos.copy())
                    tilt=math.degrees(math.acos(np.clip(d.xmat[body,8],-1.,1.)))
                    peak=max(peak,tilt)
                    drop=max(drop,start[2]-d.qpos[2])
                    travel=max(travel,np.linalg.norm(d.qpos[:2]-start[:2]))
                    support=contacts()
                    l=int('left_ankle_roll_link' in support)
                    r=int('right_ankle_roll_link' in support)
                    both+=l*r;left+=l*(1-r);right+=r*(1-l)
                    writer.writerow([d.time,cmd[0],*d.qpos[:3],tilt,l,r,*actual,*d.ctrl])
                    if tick%50==0 or tick in (1,101):
                        log('t=%.2fs | vx command %.2f | X change %+.3f m | tilt %.2f deg | max applied %.2f Nm'%(d.time,cmd[0],d.qpos[0]-start[0],tilt,max(abs(actual))))
                    done=time.perf_counter()
                    if view is not None:
                        with view.lock():
                            view.cam.lookat[:]+=.16*(d.qpos[:3]+[0,0,.08]-view.cam.lookat)
                        view.sync(state_only=True)
                    costs.append([t1-t0,physics,done-t0,time.perf_counter()-done])
                    if view is not None:
                        deadline+=.02
                        if deadline<time.perf_counter()-.1:deadline=time.perf_counter()
                        time.sleep(max(0,deadline-time.perf_counter()))
                    if tilt>35 or drop>.18 or support-feet:
                        stop='Early stop: tilt, drop or non-foot contact '+str(support)
                        break
            log('Joint clipping counts (200 Hz): '+str({n:int(k) for n,k in zip(all_names,hits) if k}))
            log(stop or ('Restart' if restart else 'Interval completed'))
            log('%.2f s | peak tilt %.2f deg | max drop %.1f mm | XY travel %.1f mm | peak force %.2f Nm'%(d.time,peak,drop*1000,travel*1000,force))
            log('50 Hz contact samples: both %d | left only %d | right only %d | neither %d'%(both,left,right,tick-both-left-right))
            if x2 is not None:
                log('After 2s: world X displacement %+.3f m | mean X speed %+.3f m/s'%(d.qpos[0]-x2,(d.qpos[0]-x2)/(d.time-2)))
            if len(costs):
                samples=1000*np.array(costs)
                log('Wall %.2fs for %.2fs simulated'%(time.perf_counter()-wall,d.time))
                for label,series in zip(['ONNX + observations','4 physics steps','total CPU loop incl checks/CSV','viewer sync'],samples.T):
                    if view is None and label=='viewer sync':continue
                    log('%s median %.2f ms | p95 %.2f ms'%(label,np.median(series),np.percentile(series,95)))
            if extended:
                log('Tail peak tracking error %.2f deg | requested %.3f Nm | peak speed %.3f rad/s | contacts %s'%(np.rad2deg(peakerr),maxtau,maxvel,sorted(contacts_tail)))
                if args.mode=='test':
                    check(not contacts_tail and maxtau<=3 and maxvel<=3 and peakerr<np.deg2rad(6),'Tail requires review')
            if args.mode=='test':
                check(not stop and tick==round(args.duration*50),'Simulation ended early')
                if args.vx==.40 and args.duration==8:
                    check(left>0 and right>0 and 2.15<d.qpos[0]-x2<2.65,'Walking regression outside reference window')
                    log('PASS walking smoke test')
                if args.vx==0:
                    check(peak<10 and travel<.08 and both>tick*.9,'Standing drift or loss of support')
                    log('PASS standing motion')
            if profile:benchmark(m,d,log)
            if film and frames:encode(m,d,frames,out,log)
            if view is None or not view.is_running():return
            if not restart:
                log('Stopped. R reruns live. Close viewer to exit.')
                while view.is_running() and not restart:
                    view.sync()
                    while keys:
                        if keys.pop(0) in (82,114):restart=True
                    time.sleep(.03)
                if not restart:return
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--vx',type=float,default=0.40)
    p.add_argument('--duration',type=float,default=10.)
    p.add_argument('--mode',choices=['check','live','film','test'],default='live')
    p.add_argument('--tail',choices=['base','hold','curl','sway','wave'],default='base')
    args=p.parse_args()
    check(-.6<=args.vx<=.8 and 0.1<=args.duration<=60,'Invalid test range')
    parent=Path.cwd()/'runs'
    parent.mkdir(parents=True,exist_ok=True)
    out=Path(tempfile.mkdtemp(prefix='Studio_',dir=parent))
    def log(msg):
        print(msg,flush=True)
        with (out/'report.txt').open('a',encoding='utf8') as f:print(msg,file=f)
    log('Report folder: '+str(out))
    try:run(args,log,out)
    except Exception:
        log(traceback.format_exc())
        raise
