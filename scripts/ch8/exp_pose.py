import importlib.util, math, numpy as np
P='/home/cdb/uav_dog_plume/ros2_ws/build/plume_bringup/build/lib/plume_bringup/sensor_model.py'
s=importlib.util.spec_from_file_location('sm',P); sm=importlib.util.module_from_spec(s); s.loader.exec_module(sm)
DT=0.2
print('=== 狗以固定速度直线走，浓度为常数 50 ppm：读数里的 pose 与当前位置差多少 ===')
for v in (0.3,0.5,0.8,1.1):
    for sp in ('H2S','NH3'):
        cfg=sm.make_species_config(sp,'ec'); g=sm.GasSensorModel(cfg,seed=3)
        t=0.0; worst=0.0; last=None
        for k in range(int(90/DT)):
            x=v*t; r=g.update(t,50.0,np.array([x,0,0.35]))
            d=abs(x-r.pose[0])
            if t>20: worst=max(worst,d)
            last=(x,r.pose[0],d); t+=DT
        print('%-3s v=%.1f m/s  稳态后 |当前位置 - 读数里的pose| = %.2f m   (v*(pump+tau)=%.2f)'%(sp,v,last[2],v*(cfg.t_pump+cfg.tau_rise)))
print('')
print('=== 同样场景，看 p_eff 的 z 是否也被拉低（狗 0.35 m 进气口）===')
cfg=sm.make_species_config('H2S','ec'); g=sm.GasSensorModel(cfg,seed=3)
for k in range(int(40/DT)):
    r=g.update(k*DT,50.0,np.array([0.5*k*DT,0,0.35]))
print('40 s 后 pose_eff 内部 = %s   真实进气口 = (%s, 0, 0.35)'%(np.round(r.pose,3).tolist(), round(0.5*39*DT,2)))
