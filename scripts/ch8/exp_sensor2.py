import importlib.util, math, numpy as np
P='/home/cdb/uav_dog_plume/ros2_ws/build/plume_bringup/build/lib/plume_bringup/sensor_model.py'
spec=importlib.util.spec_from_file_location('sm',P); sm=importlib.util.module_from_spec(spec); spec.loader.exec_module(sm)
DT=0.2

def step_test(sp,prof,lo=10.0,hi=50.0,warm=10.0,cool=30.0):
    cfg=sm.make_species_config(sp,prof); s=sm.GasSensorModel(cfg,seed=11)
    t90=t10f=None
    for k in range(int(warm/DT)):
        s.update(k*DT,lo,np.zeros(3))
    t0=k*DT
    for k in range(int(60/DT)):
        t=t0+k*DT; r=s.update(t,hi,np.zeros(3))
        if t90 is None and r.ppm>=lo+0.9*(hi-lo): t90=k*DT
    for k in range(int(cool/DT)):
        t=t0+60+k*DT; r=s.update(t,lo,np.zeros(3))
        if t10f is None and r.ppm<=lo+0.1*(hi-lo): t10f=k*DT
    return t90,t10f

print('=== A 阶跃 10->50 ppm 实测（气压已在低浓度预热，排除首帧对齐）===')
print('%-5s %-3s %8s %8s | %8s %8s'%('档','物种','T90_up','理论','T10_dn','理论'))
for prof in ('ideal','fast','mox','ec','slow'):
    for sp in ('H2S','NH3','SO2'):
        cfg=sm.make_species_config(sp,prof)
        tu,td=step_test(sp,prof)
        th_u=cfg.t_pump+cfg.tau_rise*math.log(10)
        th_d=cfg.t_pump+cfg.tau_fall*math.log(10)
        f=lambda x:('%.2f'%x) if x is not None else 'never'
        print('%-5s %-3s %8s %8.2f | %8s %8.2f'%(prof,sp,f(tu),th_u,f(td),th_d))

print()
print('=== B 狗/机穿越一条 6 m 宽羽流：峰值读数 / 峰值真值 ===')
print('  真值剖面：高斯，横向 sigma，6 m 处为 1/e 半宽；步行速度 v，采样 5 Hz')
def cross(v,sp,prof,width=6.0,peak=50.0):
    cfg=sm.make_species_config(sp,prof); s=sm.GasSensorModel(cfg,seed=21)
    L=40.0; t=0.0; best=0.0; tbest=0.0; pos=[]
    n=int(L/v/DT)
    for k in range(n):
        x=-L/2+v*k*DT
        c=peak*math.exp(-(x*x)/(2*(width/2.3)**2))
        r=s.update(t,c,np.array([x,0,0]))
        if r.ppm>best: best=r.ppm; tbest=t
        t+=DT
    return best
for sp in ('H2S','NH3'):
    for v in (0.3,0.5,0.8,1.1):
        b=cross(v,sp,'ec')
        print('%-3s v=%.1f m/s  穿场实测峰值 %6.2f / 50.00 = %5.1f%%   （纯理论停留 %.1f s）'%(sp,v,b,100*b/50.0,6.0/v))

print()
print('=== C 同一条路，ideal 档做对照 ===')
for sp in ('H2S',):
    for v in (0.5,1.1):
        print('%-3s v=%.1f ideal 峰值 %6.2f'%(sp,v,cross(v,sp,'ideal')))
