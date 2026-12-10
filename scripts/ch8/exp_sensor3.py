import importlib.util, math, numpy as np
P='/home/cdb/uav_dog_plume/ros2_ws/build/plume_bringup/build/lib/plume_bringup/sensor_model.py'
spec=importlib.util.spec_from_file_location('sm',P); sm=importlib.util.module_from_spec(spec); spec.loader.exec_module(sm)
DT=0.2
print('=== 回落 T10（0->50 充满后再降回 0，窗口 240 s）===')
for prof in ('fast','mox','ec','slow'):
    for sp in ('H2S','NH3','SO2'):
        cfg=sm.make_species_config(sp,prof); s=sm.GasSensorModel(cfg,seed=31)
        for k in range(int(120/DT)): s.update(k*DT,50.0,np.zeros(3))
        t0=k*DT; t10=None; tmin=1e9
        for k in range(int(240/DT)):
            r=s.update(t0+k*DT,0.0,np.zeros(3))
            if t10 is None and r.ppm<=5.0: t10=k*DT
        print('%-5s %-3s  T10=%s  理论=%.2f  (pump+tau_fall*ln10)'%(prof,sp,('%.2f'%t10) if t10 is not None else 'never',cfg.t_pump+cfg.tau_fall*math.log(10)))

print()
print('=== LOD 滞回：真值在 0.8*lod 与 1.2*lod 之间来回震荡 ===')
cfg=sm.make_species_config('H2S','ec'); s=sm.GasSensorModel(cfg,seed=5)
lod=cfg.lod; seq=[]
for k in range(int(60/DT)):
    c=(0.5*lod if (k//5)%2==0 else 1.5*lod)
    r=s.update(k*DT,c,np.zeros(3)); seq.append((c,r.ppm,sm.STATUS_NAMES[r.status]))
n0=sum(1 for a,b,c in seq if c=='BELOW_LOD'); n1=sum(1 for a,b,c in seq if c=='OK')
print('60 s 内 BELOW_LOD=%d 帧, OK=%d 帧；切换（判为检出）次数=%d'%(n0,n1,sum(1 for i in range(1,len(seq)) if seq[i][2]!=seq[i-1][2])))
print('对比：关掉滞回（等价 0.8*lod 与 1.2*lod 都取 1.0*lod）会随真值每 1 s 翻转 -> 约 60 次')
print('样例前 12 帧:', [(round(a,3),round(b,2),c) for a,b,c in seq[:12]])
