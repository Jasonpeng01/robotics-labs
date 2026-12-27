#!/usr/bin/env python3
"""ROS 2 Humble. Run with a fresh turtlesim_node in the same ROS_DOMAIN_ID."""
import math,time,csv
import rclpy
from rclpy.node import Node
from rcl_interfaces.srv import SetParameters,GetParameters
from rclpy.parameter import Parameter
from turtlesim.srv import Spawn, SetPen, TeleportAbsolute
from turtlesim.msg import Pose
from std_srvs.srv import Empty
from geometry_msgs.msg import Twist
def wrap(x):
    return math.atan2(math.sin(x),math.cos(x))
def run():
    rclpy.init()
    n=Node('twin_pentagons')
    def call(t,topic,**kwargs):
        c=n.create_client(t,topic)
        if not c.wait_for_service(timeout_sec=15):raise RuntimeError(topic)
        f=c.call_async(t.Request(**kwargs))
        rclpy.spin_until_future_complete(n,f,timeout_sec=12)
        if not f.done() or f.result() is None:raise RuntimeError(topic)
        return f.result()
    call(Empty,'/reset')
    names=['background_r','background_g','background_b']
    vals=[21,43,67]
    result=call(SetParameters,'/turtlesim/set_parameters',parameters=[Parameter(k,value=v).to_parameter_msg() for k,v in zip(names,vals)])
    assert all(r.successful for r in result.results)
    rgb=[v.integer_value for v in call(GetParameters,'/turtlesim/get_parameters',names=names).values]
    print('RGB',rgb,flush=True)
    assert rgb==vals
    call(TeleportAbsolute,'/turtle1/teleport_absolute',x=2.0,y=2.0,theta=0.)
    call(Empty,'/clear')
    print('spawn:',call(Spawn,'/spawn',x=9.,y=9.,theta=math.pi,name='turtle2').name,flush=True)
    state={}
    pubs={}
    for k,col in [('turtle1',(69,227,191)),('turtle2',(255,183,73))]:
        call(SetPen,'/'+k+'/set_pen',r=col[0],g=col[1],b=col[2],width=4,off=0)
        n.create_subscription(Pose,'/'+k+'/pose',lambda p,k=k:state.update({k:p}),1)
        pubs[k]=n.create_publisher(Twist,'/'+k+'/cmd_vel',1)
    start=time.monotonic()
    while len(state)<2 and time.monotonic()-start<12:rclpy.spin_once(n,timeout_sec=.1)
    assert len(state)==2
    f=open('poses.csv','w',newline='')
    out=csv.writer(f);out.writerow(['elapsed_s','turtle','edge','x','y','theta','cmd_v','cmd_w'])
    goal={'turtle1':[2.,2.],'turtle2':[9.,9.]}
    try:
        for edge in range(1,6):
            angle=(edge-1)*math.tau/5.
            for k,s in [('turtle1',1),('turtle2',-1)]:
                goal[k][0]+=s*2.25*math.cos(angle)
                goal[k][1]+=s*2.25*math.sin(angle)
            until=time.monotonic()+50
            while True:
                rclpy.spin_once(n,timeout_sec=.006)
                done=True
                for k,pub in pubs.items():
                    p=state[k]; dx,dy=goal[k][0]-p.x,goal[k][1]-p.y
                    dist=math.hypot(dx,dy);err=wrap(math.atan2(dy,dx)-p.theta)
                    cmd=Twist()
                    if dist>.025:
                        done=False
                        cmd.angular.z=max(-1.8,min(1.8,2.8*err))
                        if abs(err)<.045:cmd.linear.x=min(1.65,2.8*dist)
                    pub.publish(cmd)
                    out.writerow([round(time.monotonic()-start,4),k,edge,p.x,p.y,p.theta,cmd.linear.x,cmd.angular.z])
                if done:break
                if time.monotonic()>until:raise TimeoutError(edge)
                time.sleep(.002)
            print('edge',edge,[(k,round(p.x,4),round(p.y,4),round(p.theta,4)) for k,p in state.items()],flush=True)
        for k,xy in [('turtle1',(2,2)),('turtle2',(9,9))]:
            p=state[k];d=math.hypot(p.x-xy[0],p.y-xy[1])
            print(k,'closure error',d)
            assert d<.03
        print('PASS twin pentagons')
    finally:
        for pub in pubs.values():pub.publish(Twist())
        f.close();n.destroy_node();rclpy.shutdown()
if __name__=='__main__':run()

