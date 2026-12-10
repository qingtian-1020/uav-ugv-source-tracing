import importlib.util, numpy as np
SRC='/home/cdb/uav_dog_plume/ros2_ws/build/plume_bringup/build/lib/plume_bringup/sensor_model.py'
txt=open(SRC,encoding='utf-8').read()
txt2=txt.replace('0.8 * cfg.lod','1.0 * cfg.lod').replace('1.2 * cfg.lod','1.0 * cfg.lod')
open('/tmp/sm_noschmitt.py','w',encoding='utf-8').write(txt2)
def load(p,name):
    s=importlib.util.spec_from_file_location(name,p); m=importlib.util.module_from_spec(s); s.loader.exec_module(m); return m
A=load(SRC,'a'); B=load('/tmp/sm_noschmitt.py','b')
DT=0.2
def run(mod,seed=5):
    cfg=mod.make_species_config('H2S','ec'); lod=cfg.lod; s=mod.GasSensorModel(cfg,seed=seed)
    st=[]
    for k in range(int(60/DT)):
        c=0.5*lod if (k//5)%2==0 else 1.5*lod
        r=s.update(k*DT,c,np.zeros(3)); st.append(r.status==1)
    sw=sum(1 for i in range(1,len(st)) if st[i]!=st[i-1])
    return sw,sum(st),len(st)
for tag,m in (('双阈值 0.8/1.2 现役',A),('单阈值 1.0 对照',B)):
    sw,nb,n=run(m)
    print('%-20s 60 s 内 status 翻转 %3d 次, BELOW_LOD %d/%d 帧'%(tag,sw,nb,n))
print('')
print('=== 洁净空气 300 s: 会不会凭空误报 ? ===')
for sp in ('H2S','NH3','SO2'):
    cfg=A.make_species_config(sp,'ec'); s=A.GasSensorModel(cfg,seed=9)
    ok=0; n=0; mx=0.0
    for k in range(int(300/DT)):
        r=s.update(k*DT,0.0,np.zeros(3)); n+=1
        if r.status==0 and r.ppm>=cfg.det_ppm: ok+=1
        mx=max(mx,r.ppm)
    print('%-3s det=%.2f ppm  300 s 内 OK并超过det 帧数 %d/%d, 最大读数 %.3f ppm'%(sp,cfg.det_ppm,ok,n,mx))
