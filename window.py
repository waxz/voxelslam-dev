# window.py: math-hard, all systems over the part of the walk that a late-starting run covers (ATE in cm, rigid fit over that part)
import sys,glob; sys.path.insert(0,__import__('os').path.expanduser('~/datasets/lidar_l1'))
from common import *
r='math-hard'; Tb=np.reshape(rig(r)['T_base_imu'],(4,4)); g=truth(r)
ours,M=load_ours(r,'0.8'); L=np.loadtxt(H/f'datasets/lidar_l1/lev_{r}_0.8.txt').reshape(-1,4,4)
def cut(t,T,a): k=t>=a; return t[k],T[k]
for c in('newer_college','hilti'):
    for p in sorted(glob.glob(f'out/{r}_{c}.?.final.tum')):
        t,T=tum(p); a=t[0]; o=[f'{c}.{p.split(".")[-3]}: covers {100*(min(t[-1],g[0][-1])-max(a,g[0][0]))/(g[0][-1]-g[0][0]):.0f} %, starts {a-g[0][0]:.0f} s late']
        for n in('live','final'): o.append(f'Voxel-SLAM {n} %.2f'%score(r,*tum(p.replace('final',n)),Tb))
        o.append('slam3d %.2f'%score(r,*cut(ours,M,a),body(r))); o.append('levelled %.2f'%score(r,*cut(ours,L,a),body(r)))
        for tag in('livo','lio'): o.append(f'FAST-LIVO2 {tag} %.2f'%score(r,*cut(*tum(H/f'dev/fastlivo2_ref/out/{r}_{tag}.tum'),a),Tb))
        print(' | '.join(o))
