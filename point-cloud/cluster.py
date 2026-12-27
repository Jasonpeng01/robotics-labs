import numpy as np
from scipy.spatial import cKDTree
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from analysis import voxel

def cluster(raw,eps=0.48):
    roi=raw[(raw[:,0]<40)&(raw[:,0]>1)&(abs(raw[:,1])<12)&(raw[:,2]<2.5)&(raw[:,2]>-3)]
    a=voxel(roi,.12)[:,:3]
    rng=np.random.RandomState(123)
    seed=a[(a[:,2]<-1.35)&(a[:,2]>-2.2)]
    best=0
    for _ in range(180):
        p,q,r=seed[rng.choice(len(seed),3,replace=False)]
        n=np.cross(q-p,r-p)
        if abs(n[2])<1e-8: continue
        n/=np.linalg.norm(n)
        if abs(n[2])<.97:continue
        ind=abs((a-p)@n)<.15
        if ind.sum()>best:best=ind.sum(); ground=a[ind]
    plane=np.linalg.lstsq(np.c_[ground[:,:2],np.ones(len(ground))],ground[:,2],rcond=None)[0]
    dz=a[:,2]-np.c_[a[:,:2],np.ones(len(a))]@plane
    obs=a[dz>.18]
    pairs=cKDTree(obs).query_pairs(eps,output_type='ndarray')
    adj=coo_matrix((np.ones(len(pairs)),(pairs[:,0],pairs[:,1])),shape=(len(obs),len(obs)))
    k,labels=connected_components(adj,directed=False)
    groups=[obs[labels==i] for i,npts in enumerate(np.bincount(labels)) if 15<=npts<=3000]
    groups.sort(key=lambda g:np.linalg.norm(g.mean(0)))
    return a[dz<=.18],obs,groups,(len(raw),len(roi),len(a),len(obs),len(groups)),plane
if __name__=='__main__':
    raw=np.fromfile('000008.bin','<f4').reshape(-1,4)
    for eps in (.35,.48,.65):
        floor,obs,groups,counts,plane=cluster(raw,eps)
        print(eps,counts,plane)
        if eps==.48:
            for i,g in enumerate(groups,1):print(i,len(g),g.mean(0).round(2),np.ptp(g,axis=0).round(2),round(np.linalg.norm(g.mean(0)),2))
