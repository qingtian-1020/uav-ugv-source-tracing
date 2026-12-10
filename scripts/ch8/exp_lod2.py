import importlib.util, numpy as np
SRC='/home/cdb/uav_dog_plume/ros2_ws/build/plume_bringup/build/lib/plume_bringup/sensor_model.py'
txt=open(SRC,encoding='utf-8').read()
old='        if self.below and not saturated:'
assert old in txt
open('/tmp/sm_nolod.py','w',encoding='utf-8').write(txt.replace(old,'        if False and self.below and not saturated:'))
def load(p,n):
    s=importlib.util.spec_from_file_location(n,p); m=importlib.util.module_from_spec(s); s.loader.exec_module(m); return m
A=load(SRC,'a'); B=load('/tmp/sm_nolod.py','b')
DT=0.2
print('=== 洁净空气 300 s：闸门开 vs 闸门彻底关（同 seed 同参数）===')
for sp in ('H2S','NH3','SO2'):
    for tag,mod in (('闸门开',A),('闸门关',B)):
        cfg=mod.make_species_config(sp,'ec'); g=mod.GasSensorModel(cfg,seed=9)
        v=np.array([g.update(k*DT,0.0,np.zeros(3)).ppm for k in range(int(300/DT))])
        print('%-3s %-4s 均值 %6.3f 标准差 %6.3f 最大 %6.3f 超det %4d/%d'%(sp,tag,v.mean(),v.std(),v.max(),int((v>=cfg.det_ppm).sum()),len(v)))
