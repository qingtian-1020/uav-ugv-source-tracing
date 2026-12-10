import importlib.util, math, numpy as np
P='/home/cdb/uav_dog_plume/ros2_ws/build/plume_bringup/build/lib/plume_bringup/sensor_model.py'
spec=importlib.util.spec_from_file_location('sm',P); sm=importlib.util.module_from_spec(spec); spec.loader.exec_module(sm)

print('=== A step response 0->50 ppm, 5 Hz ===')
for prof in ('ideal','fast','mox','ec','slow'):
    for sp in ('H2S','NH3','SO2'):
        cfg=sm.make_species_config(sp,prof)
        s=sm.GasSensorModel(cfg,seed=1)
        dt=0.2; t90=None; t10f=None; last=None
        for k in range(400):
            t=k*dt; r=s.update(t,50.0,np.zeros(3))
            if t90 is None and r.ppm>=45.0: t90=t
        # fall
        s2=sm.GasSensorModel(cfg,seed=2)
        for k in range(400): s2.update(k*dt,50.0,np.zeros(3))
        y0=s2.y
        for k in range(400):
            r=s2.update((400+k)*dt,0.0,np.zeros(3))
            if t10f is None and r.ppm<=5.0: t10f=k*dt
            last=r
        print('%-5s %-3s tau_r=%6.2f tau_f=%6.2f pump=%.2f | T90_up=%s T10_down=%s lod=%.2f det=%.2f'%(
            prof,sp,cfg.tau_rise,cfg.tau_fall,cfg.t_pump,
            ('%.2f'%t90) if t90 is not None else 'never',
            ('%.2f'%t10f) if t10f is not None else 'never',cfg.lod,cfg.det_ppm))

print()
print('=== B pose_eff lag = v*(t_pump+tau) ===')
cfg=sm.make_species_config('H2S','ec')
for v in (0.2,0.3,0.5,0.8,1.1):
    lag_d=v*(cfg.t_pump+cfg.tau_rise)
    print('dog v=%.1f m/s -> lag %.2f m  (pump %.2f + tau %.2f = %.2f s)'%(v,lag_d,cfg.t_pump,cfg.tau_rise,cfg.t_pump+cfg.tau_rise))
cfgd=cfg
for v in (1.0,2.0,4.0):
    print('drone v=%.1f m/s -> lag %.2f m (same H2S tau)'%(v,v*(cfgd.t_pump+cfgd.tau_rise)))

print()
print('=== C OU vs white: effective sample count over 180 s ===')
for tauN in (0.0,2.0,20.0):
    N=900; dt=0.2
    rng=np.random.default_rng(7); x=0.0; out=[]
    phi=math.exp(-dt/tauN) if tauN>1e-9 else 0.0
    for k in range(N):
        x=phi*x+math.sqrt(max(0.0,1-phi*phi))*rng.normal(); out.append(x)
    out=np.array(out); r=np.corrcoef(out[:-1],out[1:])[0,1]
    print('tau_noise=%5.1f s -> lag1 autocorr=%.3f  ~indep samples=%s'%(tauN,r,'%.0f'%(180.0/max(tauN,dt)) if tauN>0 else '900'))

print()
print('=== D v4 峰值 vs range_max 100 ppm ===')
for c in (25.2,100.0,626.9,1182.5):
    cfg=sm.make_species_config('NH3','ec'); s=sm.GasSensorModel(cfg,seed=3)
    for k in range(600): r=s.update(k*0.2,c,np.zeros(3))
    print('true %7.1f ppm -> meas %7.2f  status=%s  clean=%.2f'%(c,r.ppm,sm.STATUS_NAMES[r.status],r.clean_ppm))
