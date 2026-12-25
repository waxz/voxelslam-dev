# score.py: ATE (cm) of every run in out/, and medians. Run with slam-dev's Python (~/.venv-vslam)
import sys,re,glob,os; sys.path.insert(0,__import__('os').path.expanduser('~/datasets/lidar_l1'))
from common import *
CL=H/'datasets/newer_college_cloister'; Lr=json.load(open(CL/'cloister.json'))
def one(r,p):
    t,T=tum(p); g=(truth(r) if r!='cloister' else ate.load(CL/'gt-nc-cloister.csv'))[0]
    if (min(t[-1],g[-1])-max(t[0],g[0]))/(g[-1]-g[0])<.95: return None  # part of the walk only: no fair number
    if r!='cloister': return score(r,t,T,np.reshape(rig(r)['T_base_imu'],(4,4)))
    return 100*ate.evaluate((t,T),ate.load(CL/'gt-nc-cloister.csv'),np.linalg.inv(np.reshape(Lr['T_base_imu'],(4,4))),.02,interp=True)['ate']['rmse_m']
for c in('newer_college','hilti'):
    for k in('live','loops','final'):
        row=[]
        for r in RECS+['cloister']:
            v=[]; bad=0
            for p in sorted(glob.glob(f'out/{r}_{c}.?.{k}.tum')):
                if os.path.exists(re.sub(r'\.(live|loops|final)\.tum$','.err',p)) and open(re.sub(r'\.(live|loops|final)\.tum$','.err',p)).read().rstrip().endswith('}'): v.append(one(r,p))
            bad=v.count(None); v=[x for x in v if x is not None]
            row.append((f'{np.median(v):.2f} ({min(v):.2f}-{max(v):.2f}, {len(v)})' if v else '-')+(f' +{bad} partial' if bad else ''))
        print(c.ljust(14),k.ljust(6),' | '.join(x.ljust(22) for x in row),flush=True)
