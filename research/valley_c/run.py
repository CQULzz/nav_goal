"""Headless CMU AEDE valley C. Only a loopback simulation ROS domain is supported."""
import argparse
import csv
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import time
import tempfile
import numpy as np

import world


def launch(command, logs, name):
    with (logs / (name + '.log')).open('w') as output:
        return subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT,
                                start_new_session=True)


def halt(p):
    if p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(timeout=4)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()


def yaw(q):
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y+q.z*q.z))


def decode(p):
    return p.position.x, p.position.y, yaw(p.orientation)


def delta(a, b):
    return math.remainder(a-b, 2*math.pi)


def raster(scan, pose):
    """Flat floor assumption. AEDE's level lidar is world-axis aligned even in turns."""
    x, y, heading = pose
    r = np.array(scan.ranges, dtype=float)
    rays = scan.angle_min + np.arange(len(r))*scan.angle_increment
    hit = np.isfinite(r) & (r >= scan.range_min) & (r < scan.range_max)
    # This map records cell centres. A wall on a grid boundary lies 0.10 m
    # beyond the last free centre. Keep a 0.025 m margin on observed rays.
    clear = np.where(hit, r-.025, np.where(np.isposinf(r) | (r >= scan.range_max), scan.range_max, 0))
    # Take the more conservative of the two adjacent beams. Never fill behind a hit.
    i, j = np.mgrid[-27:28,-27:28]
    i, j = i+math.floor(5*x), j+math.floor(5*y)
    dx, dy = (i+.5)/5 - x, (j+.5)/5 - y
    angle = (np.arctan2(dy,dx)-scan.angle_min)%(2*math.pi)
    low = np.floor(angle/scan.angle_increment).astype(int)%(len(r)-1)
    visible = np.hypot(dx,dy) <= np.minimum(clear[low], clear[low+1])
    # A ray ending on a face may round to the last FREE cell, especially
    # for a wall approached from the east. Sample 1 mm into the hit.
    end = r[hit] + .001
    obstacles = set(zip(np.floor(5*(x+end*np.cos(rays[hit]))).astype(int),
                        np.floor(5*(y+end*np.sin(rays[hit]))).astype(int)))
    free = set(zip(i[visible],j[visible])) - obstacles
    cells = [(a,b,0) for a,b in sorted(free)] + [(a,b,1) for a,b in sorted(obstacles)]
    k = round(((heading-scan.angle_min)%(2*math.pi))/scan.angle_increment)%(len(r)-1)
    return cells, (r[k] if hit[k] else 'na')


def run(out, bridge, max_steps):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import TwistStamped
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry
    from gazebo_msgs.srv import GetEntityState
    rclpy.init()
    node = rclpy.create_node('pilot_loop', namespace='/pilot')
    cmd = node.create_publisher(TwistStamped, '/pilot/sim_velocity', 3)
    get = node.create_client(GetEntityState, '/pilot/get_entity_state')
    samples, scans = [], []
    latest = {'seq':0}
    def odom(msg):
        stamp = msg.header.stamp
        now = stamp.sec + stamp.nanosec*1e-9
        pose = decode(msg.pose.pose)
        v, w = msg.twist.twist.linear.x, msg.twist.twist.angular.z
        samples.append((now,*pose,v,w))
        latest.update(pose=pose, speed=(v,w), received=time.monotonic())
    def laser(msg):
        latest.update(scan=msg, seq=latest['seq']+1)
    node.create_subscription(Odometry,'/pilot/odom',odom,50)
    node.create_subscription(LaserScan,'/pilot/scan',laser,qos_profile_sensor_data)
    def send(v=0.,w=0.):
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.twist.linear.x, msg.twist.angular.z = float(v),float(w)
        cmd.publish(msg)
    def wait(test, sec=5):
        deadline=time.monotonic()+sec
        while not test():
            rclpy.spin_once(node, timeout_sec=.03)
            if time.monotonic()>deadline:
                raise RuntimeError('timeout, streams: '+repr(list(latest))+' ROS: '+str(node.get_topic_names_and_types()))
    def rest():
        send()
        wait(lambda: latest.get('speed')==(0.,0.))
        seq = latest['seq']
        wait(lambda: latest['seq']>=seq+3)
        measured=latest['pose']
        # Check delivery to Gazebo independently. Its entity poses never enter the planner.
        observed=[]
        for model in ['robot','lidar']:
            req = GetEntityState.Request()
            req.name = model
            req.reference_frame = 'world'
            fut=get.call_async(req)
            wait(fut.done)
            response=fut.result()
            if not response.success:
                raise RuntimeError('missing Gazebo model '+model)
            actual=decode(response.state.pose)
            if math.dist(measured[:2],actual[:2])>.01 or abs(delta(actual[2],measured[2] if model=='robot' else 0))>.002:
                raise RuntimeError(f'unsynchronized {model} {actual} vs {measured}')
            observed.extend(actual)
        return measured,observed
    def track(action,target):
        deadline = time.monotonic()+7
        while time.monotonic()<deadline:
            if time.monotonic()-latest['received']>.2:
                raise RuntimeError('odometry timeout')
            x,y,h = latest['pose']
            if action=='pivot':
                error=delta(target[2],h)
                if abs(error)<.00016:
                    break
                send(0.,max(-1.3,min(1.3,10*error)))
            else:
                along=(target[0]-x)*math.cos(h)+(target[1]-y)*math.sin(h)
                if abs(along)<.001:
                    break
                if (action=='reverse') != (along<0):
                    raise RuntimeError('overshot subgoal')
                send(max(-1.8,min(1.8,10*along)),0.)
            old=len(samples)
            wait(lambda: len(samples)>old,.25)
        else:
            raise RuntimeError('tracking timed out')
        send()
    start=world.START
    goal=world.GOAL
    proc=subprocess.Popen([str(bridge)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True)
    print(*start,*goal,file=proc.stdin,flush=True)
    try:
        wait(lambda: len(samples)>30 and 'scan' in latest and get.service_is_ready() and
             cmd.get_subscription_count()==1,18)
        t0=samples[0][0]
        with (out/'steps.csv').open('w',newline='') as fp:
            report=csv.writer(fp,lineterminator='\n')
            report.writerow('step,t,x,y,yaw,action,reason,frontier_x,frontier_y,target_x,target_y,target_yaw,wall_m,version,hubs,edges,gz_x,gz_y,gz_yaw,lidar_x,lidar_y,lidar_yaw'.split(','))
            for step in range(max_steps+1):
                measured,ref=rest()
                t=samples[-1][0]-t0
                scan=latest['scan']
                if len(scan.ranges)!=1441 or scan.header.frame_id!='lidar':
                    raise RuntimeError('unexpected scanner configuration')
                scans.append(list(scan.ranges))
                cells,wall=raster(scan,measured)
                print(t,*measured,len(cells),file=proc.stdin)
                proc.stdin.write(''.join(f'{a} {b} {c}\n' for a,b,c in cells))
                proc.stdin.flush()
                reply=proc.stdout.readline().strip().split()
                if len(reply)!=10:
                    raise RuntimeError('planner failed: '+str(reply))
                action,reason,fx,fy,tx,ty,th,ver,hubs,edges=reply
                print(step,tuple(round(a,3) for a in measured), action,reason,fx,fy,'wall',wall,flush=True)
                report.writerow([step,t,*measured,action,reason,fx,fy,tx,ty,th,wall,ver,hubs,edges,*ref])
                fp.flush()
                if action=='stop':
                    break
                if step==max_steps:
                    raise RuntimeError('budget exhausted')
                track(action,(float(tx),float(ty),float(th)))
    finally:
        send()
        proc.stdin.close()
        proc.wait(timeout=3)
        if samples:
            with (out/'track.csv').open('w',newline='') as fp:
                wr=csv.writer(fp,lineterminator='\n')
                wr.writerow(['t','x','y','yaw','v','w'])
                for t,*values in samples:
                    wr.writerow([round(t-samples[0][0],7),*values])
        if scans:
            np.savez_compressed(out/'scans.npz',ranges=np.array(scans,dtype=np.float32),
                                angle_min=scan.angle_min,angle_increment=scan.angle_increment,
                                range_min=scan.range_min,range_max=scan.range_max)
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('output',type=Path)
    parser.add_argument('--no-bay',action='store_true')
    parser.add_argument('--domain',type=int,default=174,choices=range(160,190))
    parser.add_argument('--steps',type=int,default=100)
    args=parser.parse_args()
    if args.output.name.endswith(('_C', '_CNoBay')) and args.output.name.endswith('_CNoBay') != args.no_bay:
        parser.error('output variant and --no-bay disagree')
    root=Path(os.environ.get('TRIAL','build')).resolve()
    if args.steps < 0:
        parser.error('--steps must be nonnegative')
    if not (root/'bridge').is_file() or not Path(os.environ['AEDE_BIN']).is_file():
        parser.error('build the planner and source the AEDE overlay first')
    out=args.output.resolve()
    out.mkdir(parents=True,exist_ok=False)
    root.mkdir(parents=True,exist_ok=True)
    log=Path(tempfile.mkdtemp(prefix='ros-',dir=root))
    with socket.socket() as s:
        s.bind(('127.0.0.1',0))
        port=s.getsockname()[1]
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1',
        GAZEBO_MASTER_URI=f'http://127.0.0.1:{port}', GAZEBO_IP='127.0.0.1',
        HOME=str(log), ROS_HOME=str(log/'ros'),ROS_LOG_DIR=str(log/'log'),
        GAZEBO_LOG_PATH=str(log/'gazebo'))
    print('simulation logs',log,flush=True)
    scene=out/'test.world'
    world.write(scene,args.no_bay)
    world.check_geometry(scene,args.no_bay)
    gazebo=launch(['gzserver','--verbose','-s','libgazebo_ros_init.so',str(scene)],log,'gazebo')
    try:
        x,y,h=world.START
        args_ros=['--ros-args','-p',f'vehicleX:={x}','-p',f'vehicleY:={y}',
                  '-p',f'vehicleYaw:={h}','-p','vehicleHeight:=0.75']
        for old,new in [('cmd_vel','sim_velocity'),('state_estimation','odom'),
                        ('set_entity_state','set_entity_state'),('tf','tf'),
                        ('registered_scan','registered_scan'),('terrain_map','terrain_map'),
                        ('velodyne_points','velodyne_points')]:
            args_ros+=['-r',f'/{old}:=/pilot/{new}']
        vehicle=launch([os.environ['AEDE_BIN'],*args_ros],log,'aede')
        try:
            run(out,root/'bridge',args.steps)
        finally:
            halt(vehicle)
    finally:
        halt(gazebo)
    from audit import record
    result = record(out, args.no_bay)
    print('actions', result['actions'], 'reached', result['reached'],
          'clearance', result['min_clearance_m'], 'm', flush=True)


if __name__=='__main__':
    main()
