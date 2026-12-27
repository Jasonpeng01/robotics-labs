"""Read back calculated files and compare against the received ROS point cloud."""
import numpy as np
from pathlib import Path
import csv
from analysis import pcd
from cluster import cluster
from scipy.spatial import cKDTree
def check():
    m=np.load('map.npz')
    c=m['clean']
    assert len(m['raw'])==297211 and len(m['sampled'])==65138 and len(c)==62006
    d=np.load('icp.npz')
    R,t,h=d['R'],d['t'],d['hist']
    aligned=d['a']@R.T+t
    assert abs(np.linalg.det(R)-1)<1e-8 and np.allclose(R.T@R,np.eye(3))
    assert np.max(np.diff(h))<=1.e-14
    assert cKDTree(d['b']).query(aligned)[0].max()<1.e-6
    np.savetxt('source_aligned.pcd',aligned,fmt='%.10f',comments='',header=f'VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {len(aligned)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(aligned)}\nDATA ascii')
    assert np.allclose(c,pcd('map_filtered.pcd'),atol=1e-6)
    np.savetxt('icp_convergence.csv',np.c_[np.arange(len(h)),h,np.sqrt(h)],delimiter=',',header='iteration,score,rmse',comments='',fmt=['%d','%.12g','%.12g'])
    print('PASS map and ICP',len(c),len(aligned),len(h)-1)
    raw=np.fromfile('000008.bin','<f4').reshape(-1,4)
    floor,obs,groups,counts,plane=cluster(raw)
    assert len(groups)==24
    with open('objects.csv','w',encoding='utf-8-sig',newline='') as fh:
        out=csv.writer(fh)
        out.writerow(['编号','点数','中心X_m','中心Y_m','中心Z_m','中心距离_m','X跨度_m','Y跨度_m','Z跨度_m','几何分组'])
        for i,g in enumerate(groups,1):
            c=g.mean(0);size=np.ptp(g,axis=0);span=max(size[:2])
            group='小型' if span<1.5 else ('中型' if span<=5 else '大型或相连')
            out.writerow([i,len(g),*np.round(c,5),round(np.linalg.norm(c),5),*np.round(size,5),group])
    print('PASS KITTI',counts,'nearest',np.linalg.norm(groups[0].mean(0)))
    if Path('poses.csv').exists():
        rows=list(csv.DictReader(open('poses.csv')))
        for k,x,y in [('turtle1',2.,2.),('turtle2',9.,9.)]:
            t=[r for r in rows if r['turtle']==k]
            assert {int(r['edge']) for r in t}==set(range(1,6))
            err=np.hypot(float(t[-1]['x'])-x,float(t[-1]['y'])-y)
            assert err<.03
            print('PASS',k,len(t),'records',err)
if __name__=='__main__':check()
