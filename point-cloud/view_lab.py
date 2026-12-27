#!/usr/bin/env python3
"""ROS 2 point clouds and 3D bounding boxes in the native coordinate frame."""
import sys, subprocess
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from visualization_msgs.msg import Marker,MarkerArray
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from cluster import cluster
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster
import yaml
def cloud(xyz,rgb):
    a=np.empty((len(xyz),4),dtype='<f4')
    a[:,:3]=xyz[:,:3]
    a.view('<u4')[:,3]=rgb
    msg=PointCloud2()
    msg.header.frame_id='lab_data'
    msg.width=len(a);msg.height=1
    msg.fields=[PointField(name=k,offset=4*i,datatype=PointField.FLOAT32,count=1) for i,k in enumerate(('x','y','z','rgb'))]
    msg.point_step=16;msg.row_step=len(a)*16;msg.is_dense=True
    msg.data=a.tobytes()
    return msg

def box(g,i,col):
    low,high=g.min(0),g.max(0)
    c=g.mean(0)
    m=Marker();m.header.frame_id='lab_data';m.ns='boxes';m.id=i
    m.type=Marker.LINE_LIST;m.pose.orientation.w=1.;m.scale.x=.042
    m.color=ColorRGBA(r=((col>>16)&255)/255.,g=((col>>8)&255)/255.,b=(col&255)/255.,a=1.)
    corners=np.where(((np.arange(8)[:,None]>>np.arange(3))&1).astype(bool),high,low)
    for j in range(8):
        for bit in [1,2,4]:
            if j&bit:continue
            for x,y,z in corners[[j,j|bit]]:m.points.append(Point(x=float(x),y=float(y),z=float(z)))
    text=Marker();text.header.frame_id='lab_data';text.ns='distance';text.id=i
    text.type=Marker.TEXT_VIEW_FACING;text.pose.orientation.w=1.
    text.pose.position=Point(x=float(c[0]),y=float(c[1]),z=float(high[2]+.55+.55*(i%2)))
    text.scale.z=.54;text.color=ColorRGBA(r=1.,g=1.,b=1.,a=1.)
    text.text=f'{np.linalg.norm(c):.2f}m'
    return m,text

def scene(mode):
    ma=MarkerArray()
    if mode in ('raw','filtered'):
        z=np.load('map.npz')['raw' if mode=='raw' else 'clean']
        color=np.array([0x558cd2,0x48cbe9,0x52e6bf,0xbcef7b,0xffc953,0xff8560])[np.digitize(z[:,2],[.25,1.2,3.,6.,12.])]
        return [(mode+'_map',cloud(z,color))],ma,((-10.,46.,4.),340.,1.15,4.72,2)
    if mode in ('before','aligned'):
        dat=np.load('icp.npz');a=dat['a'];b=dat['b']
        if mode=='aligned':a=a@dat['R'].T+dat['t']
        return [('target',cloud(b,0xFF9955)),('source_'+mode,cloud(a,0x42dbeb))],ma,((-.016,.105,.012),.32,.26,4.9,2)
    x=np.fromfile('000008.bin','<f4').reshape(-1,4)
    ground,obs,groups,counts,plane=cluster(x)
    palette=[0x50e7d0,0xffb649,0x99baff,0xfc8181,0xb9ed73,0xcd9bff]
    colors=[np.full(len(ground),0x506882)];data=[ground]
    for i,g in enumerate(groups):
        color=palette[i%len(palette)]
        data.append(g);colors.append(np.full(len(g),color))
        ma.markers.extend(box(g,i,color))
    return [('kitti_clusters',cloud(np.vstack(data),np.concatenate(colors)))],ma,((20.,-1.,0.),37.,1.27,4.71,3)

def config(mode,cc,ma,v):
    focus,dist,pitch,yaw,size=v
    def disp(tp,name):
        return {'Class':'rviz_default_plugins/'+tp,'Value':True,'Enabled':True,'Name':name,'Topic':{'Value':'/'+name,'Reliability Policy':'Reliable','Depth':3,'History Policy':'Keep Last','Durability Policy':'Volatile'}}
    displays=[]
    for name,msg in cc:
        d=disp('PointCloud2',name)
        d.update({'Color Transformer':'RGB8','Position Transformer':'XYZ','Style':'Points','Size (Pixels)':size,'Decay Time':0.,'Alpha':1.})
        displays.append(d)
    if ma.markers:displays.append(disp('MarkerArray','boxes_and_distances'))
    view={'Class':'rviz_default_plugins/Orbit','Distance':dist,'Pitch':pitch,'Yaw':yaw,'Focal Point':dict(zip('XYZ',focus)),'Near Clip Distance':.001,'Target Frame':'<Fixed Frame>'}
    cfg={'Panels':[{'Class':'rviz_common/Displays','Name':'Displays','Property Tree Widget':{'Expanded':['/Global Options1','/Status1']}}],
    'Visualization Manager':{'Class':'','Displays':displays,'Global Options':{'Fixed Frame':'map','Frame Rate':12,'Background Color':'18; 30; 47'},'Enabled':True,'Name':'root','Tools':[{'Class':'rviz_default_plugins/'+s} for s in ['Interact','MoveCamera','Select','FocusCamera','Measure']],'Views':{'Current':view}},
    'Window Geometry':{'Width':1480,'Height':920,'X':0,'Y':0}}
    path=Path(mode+'.rviz').resolve()
    path.write_text(yaml.safe_dump(cfg,sort_keys=False))
    return path

def play(mode):
    cc,ma,v=scene(mode)
    path=config(mode,cc,ma,v)
    rclpy.init(args=[])
    node=Node('lab_'+mode)
    tf=StaticTransformBroadcaster(node)
    ref=TransformStamped()
    ref.header.frame_id='map';ref.child_frame_id='lab_data'
    ref.header.stamp=node.get_clock().now().to_msg()
    ref.transform.rotation.w=1.
    tf.sendTransform(ref)
    pubs=[(node.create_publisher(PointCloud2,'/'+key,2),msg) for key,msg in cc]
    if ma.markers:pubs.append((node.create_publisher(MarkerArray,'/boxes_and_distances',2),ma))
    print(mode,'points',[m.width for k,m in cc],'markers',len(ma.markers),flush=True)
    rv=subprocess.Popen(['rviz2','-d',str(path),'-t','ROS 2 Humble | '+mode+' | RViz2'],stdout=open(mode+'_rviz.log','w'),stderr=subprocess.STDOUT)
    matched=0
    try:
        while rv.poll() is None:
            if mode=='kitti':
                cc,ma,_=scene(mode)
                pubs[0]=(pubs[0][0],cc[0][1])
                pubs[1]=(pubs[1][0],ma)
            stamp=node.get_clock().now().to_msg()
            for pub,msg in pubs:
                if isinstance(msg,PointCloud2):msg.header.stamp=stamp
                else:
                    for m in msg.markers:m.header.stamp=stamp
                pub.publish(msg)
            if all(p.get_subscription_count()>0 for p,m in pubs):
                matched+=1
                if matched==1:print(mode,'all topics subscribed',flush=True)
            rclpy.spin_once(node,timeout_sec=.35 if mode=='kitti' else .58)
        if not matched:raise RuntimeError('No RViz subscriber')
        if rv.returncode:print('RViz exited with status',rv.returncode,flush=True)
    finally:
        node.destroy_node();rclpy.shutdown()
        if rv.poll() is None:
            rv.send_signal(2)
            try:print('RViz exit',rv.wait(timeout=15),flush=True)
            except subprocess.TimeoutExpired:rv.kill()
if __name__=='__main__':
    if len(sys.argv)<2 or sys.argv[1] not in ['raw','filtered','before','aligned','kitti']:
        sys.exit('python3 view_lab.py raw|filtered|before|aligned|kitti')
    play(sys.argv[1])

