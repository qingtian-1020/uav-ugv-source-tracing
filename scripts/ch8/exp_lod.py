import importlib.util, numpy as np
P='/home/cdb/uav_dog_plume/ros2_ws/build/plume_bringup/build/lib/plume_bringup/sensor_model.py'
s=importlib.util.spec_from_file_location('sm',P); m=importlib.util.module_from_spec(s); s.loader.exec_module(m)
DT=0.2
print('=== 洁净空气 300 s：有 LOD 闸门 vs 关掉 LOD（lod=0，闸门永不触发）===')
for sp in ('H2S','NH3','SO2'):
    for lod in (None,0.0):
        cfg=m.make_species_config(sp,'ec')
        if lod is not None: cfg.lod=0.0; cfg.det_ppm=max(0.0,3*cfg.sigma_abs)
        g=m.GasSensorModel(cfg,seed=9); vals=[]
        for k in range(int(300/DT)):
            r=g.update(k*DT,0.0,np.zeros(3)); vals.append(r.ppm)
        v=np.array(vals)
        print('%-3s lod=%-5s 均值 %.3f  标准差 %.3f  最大 %.3f  超det帧 %d/%d'%(
            sp,('%.2f'%cfg.lod),v.mean(),v.std(),v.max(),int((v>=cfg.det_ppm).sum()),len(v)))
