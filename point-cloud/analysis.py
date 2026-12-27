from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
def pcd(f):
    raw=Path(f).read_bytes()
    if b'DATA ascii' in raw[:256]:return np.loadtxt(f,skiprows=raw[:raw.index(b'DATA ascii')].count(b'\n')+1)
    return np.frombuffer(raw.split(b'DATA binary\n')[1],'<f4').reshape(-1,3).astype(float)

def voxel(a,h):
    key=np.floor(a[:,:3]/h).astype(np.int32)
    _,ix,cnt=np.unique(key,axis=0,return_inverse=True,return_counts=True)
    return np.column_stack([np.bincount(ix.ravel(),weights=x)/cnt for x in a.T])

def icp(a,b):
    R=np.eye(3)
    t=np.zeros(3)
    tree=cKDTree(b)
    hist=[]
    for it in range(250):
        x=a@R.T+t
        dist,idx=tree.query(x)
        hist.append(np.mean(dist**2))
        if len(hist)>1 and abs(hist[-1]-hist[-2])<1.e-18:break
        y=b[idx]
        u,s,vt=np.linalg.svd((x-x.mean(0)).T@(y-y.mean(0)))
        dR=vt.T@np.diag([1.,1.,np.linalg.det(vt.T@u.T)])@u.T
        dt=y.mean(0)-dR@x.mean(0)
        R,t=dR@R,dR@t+dt
    return R,t,np.array(hist)

def analyze(base):
    m=pcd(base/'autoware-230531.pcd')
    for h in [.2,.5,1.]:
        v=voxel(m,h)
        dd=cKDTree(v[:,:3]).query(v[:,:3],k=21)[0][:,1:].mean(axis=1)
        limit=dd.mean()+dd.std()
        z=v[dd<=limit]
        print(h,len(v),len(v)*100/len(m),limit,len(v)-len(z),len(z),len(z)*100/len(m))
        if h==.5:
            np.savez('map.npz',raw=m,sampled=v,clean=z)
            np.savetxt('map_filtered.pcd',z,fmt='%.6f',comments='',header=f'VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {len(z)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(z)}\nDATA ascii')
    a,b=pcd(base/'source (1).pcd'),pcd(base/'target (1).pcd')
    R,t,hist=icp(a,b)
    print('R',R,'t',t,'steps',len(hist)-1,'mse',hist[0],hist[-1],'rmse',np.sqrt(hist[[0,-1]]),'det',np.linalg.det(R))
    print('max pointwise error',np.max(np.linalg.norm(a@R.T+t-b,axis=1)))
    np.savez('icp.npz',a=a,b=b,R=R,t=t,hist=hist)

if __name__=='__main__':
    import sys
    analyze(Path(sys.argv[1]))

