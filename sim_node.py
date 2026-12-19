"""Gazebo-only client. No serial or physical actuator connections."""
import argparse
import csv
import math
import os
import time
from pathlib import Path
import cv2 as cv
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from rosgraph_msgs.msg import Clock
from robomini_interfaces.msg import GimbalToVision, VisionToGimbal
from vision import analyze


def seconds(stamp):
    return stamp.sec + stamp.nanosec*1e-9


def phase(t, yaw, pitch):
    """Transform a camera observation to the simulated wheel's vertical plane."""
    x,y,z = t
    f,h = z+.036, .075-y
    forward = f*math.cos(pitch)-h*math.sin(pitch)
    height = f*math.sin(pitch)+h*math.cos(pitch)
    right = x*math.cos(yaw)-forward*math.sin(yaw)
    depth = x*math.sin(yaw)+forward*math.cos(yaw)
    if not 1.73 < depth < 2.16:
        return None
    # Correct scale using the known fixture spacing.
    right *= 1.942/depth
    height *= 1.942/depth
    if abs(math.hypot(right,height-.433)-.35) > .07:
        return None
    return math.atan2(height-.433,right)


class Tracker:
    def __init__(self):
        self.history = []

    def update(self, t, angle):
        h = self.history
        if h:
            dt = t-h[-1][0]
            d = math.remainder(angle-h[-1][1],math.tau)
            if not 0 < dt < .12 or abs(d) > .14+3*dt:
                h.clear()
            else:
                angle = h[-1][1]+d
        h.append((t,angle))
        while t-h[0][0] > .20:
            h.pop(0)
        if len(h)<4 or t-h[0][0]<.09:
            return None
        ts,vals = np.array(h).T
        slope,intercept = np.polyfit(ts-t,vals,1)
        if abs(slope)>3.1 or abs(angle-intercept)>.045:
            return None
        return intercept, slope if abs(slope)>.14 else 0.


def simulated_setpoint(angle, omega, speed, delay):
    # Intersect the predicted marker and the simulated ball, in simulation time.
    flight = .16
    for _ in range(5):
        a = angle + omega*(flight+delay)
        x,h = .35*math.cos(a), .433+.35*math.sin(a)
        dist = math.hypot(x,1.95)
        pitch = math.atan2(h+4.905*flight**2,dist)
        flight = (dist/math.cos(pitch)-.12)/speed
    return np.array([math.atan2(-x,1.95),pitch])


class Observer(Node):
    def __init__(self,args):
        super().__init__('robomini_camera_review')
        self.args = args
        self.K = self.g = self.now = self.last_g = None
        self.tracker = Tracker()
        self.last_shot = -1.
        self.frame = 0
        self.video = None
        self.begin = None
        self.ready = 0
        self.folder = Path(args.out)
        self.folder.mkdir(parents=True,exist_ok=True)
        self.log = (self.folder/'frames.csv').open('w',newline='',buffering=1)
        self.writer = csv.writer(self.log)
        self.writer.writerow('t,pending,active,yaw,pitch,cmd_yaw,cmd_pitch,mode,count,omega'.split(','))
        self.pub = self.create_publisher(VisionToGimbal,'/vision_to_gimbal',1) if args.sim else None
        self.create_subscription(CameraInfo,'/camera/camera_info',self.info,1)
        self.create_subscription(GimbalToVision,'/gimbal_to_vision',self.feedback,1)
        self.create_subscription(Clock,'/clock',self.clock,1)
        self.create_subscription(Image,'/camera/image_raw',self.image,1)

    def feedback(self,msg):
        self.g,self.last_g = msg,time.monotonic()

    def info(self,msg):
        self.K = np.array(msg.k).reshape(3,3)
        self.dist = np.array(msg.d)

    def clock(self,msg):
        self.now = seconds(msg.clock)

    def image(self,msg):
        if msg.encoding not in ('rgb8','bgr8'):
            return
        a = np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)
        frame = a[:,:3*msg.width].reshape(msg.height,msg.width,3)
        if msg.encoding=='rgb8':
            frame = cv.cvtColor(frame,cv.COLOR_RGB2BGR)
        t = seconds(msg.header.stamp)
        found,hud = analyze(frame,self.K,getattr(self,'dist',None),self.args.side)
        pending = [obj for obj in found if obj.state=='PENDING']
        active = len(found)-len(pending)
        self.frame += 1
        g = self.g
        if g is not None and self.now is not None and self.pub is not None:
            mode,omega,cmd = 1,0.,np.array([0.,.19])
            valid = (len(pending)==1 and pending[0].pose is not None
                     and time.monotonic()-self.last_g<.35 and -.05<self.now-t<.09
                     and 10<g.bullet_speed<14)
            angle = phase(pending[0].pose[0],g.yaw,g.pitch) if valid else None
            fit = self.tracker.update(t,angle) if angle is not None else None
            if fit:
                phi,omega = fit
                cmd = simulated_setpoint(phi,omega,g.bullet_speed,max(0.,self.now-t)+.01)
                close = max(abs(cmd-[g.yaw,g.pitch])) < .019
                self.ready = self.ready+1 if close else 0
                if self.ready>=2 and t-self.last_shot>.43:
                    mode,self.last_shot = 2,t
            else:
                self.ready = 0
                if angle is not None:
                    cmd = simulated_setpoint(angle,0,g.bullet_speed,0)
            self.pub.publish(VisionToGimbal(mode=mode,yaw=float(cmd[0]),pitch=float(cmd[1])))
            self.writer.writerow([t,len(pending),active,g.yaw,g.pitch,*cmd,mode,g.bullet_count,omega])
            if mode==2:
                print(f'{t:.3f}s count={g.bullet_count} w={omega:.2f}',flush=True)
                cv.imwrite(str(self.folder/f'view_{t:.3f}.png'),hud)
        if self.frame==1:
            cv.imwrite(str(self.folder/'input.png'),frame)
        if self.begin is None:
            self.begin = time.monotonic()
        if self.args.record or self.args.preview:
            fps = (self.frame-1)/max(.001,time.monotonic()-self.begin)
            text = f'Gazebo   {msg.width}x{msg.height}    t={t:.3f}s   frame {self.frame}   {fps:.1f} fps'
            cv.putText(hud,text,(12,26),0,.60,(90,70,10),2,cv.LINE_AA)
        if self.args.record:
            if self.video is None:
                self.video = cv.VideoWriter(str(self.folder/'preview.avi'),
                    cv.VideoWriter_fourcc(*'MJPG'),60.,(msg.width,msg.height))
                if not self.video.isOpened():
                    raise RuntimeError('MJPG unavailable')
            self.video.write(hud)
        if self.args.limit and self.frame >= self.args.limit:
            cv.imwrite(str(self.folder/'last.png'),hud)
            print('frames:',self.frame,flush=True)
            raise KeyboardInterrupt
        if self.args.preview:
            cv.imshow('Robomini | Gazebo',hud)
            if cv.waitKey(1)&255==27:
                raise KeyboardInterrupt


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--sim',action='store_true',help='publish only in isolated Gazebo domain 127')
    p.add_argument('--record',action='store_true',help='write annotated MJPG at nominal 60 Hz')
    p.add_argument('--limit',type=int,default=0)
    p.add_argument('--preview',action='store_true')
    p.add_argument('--side',choices=['blue','red'],default='blue')
    p.add_argument('--out',default='runs/sim')
    args = p.parse_args()
    if args.sim and (os.getenv('ROS_DOMAIN_ID')!='127' or
                     os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE')!='LOCALHOST'):
        p.error('Use isolated local Gazebo domain 127')
    rclpy.init()
    node = Observer(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.video is not None:
            node.video.release()
        node.log.close()
        node.destroy_node()
        rclpy.try_shutdown()
        cv.destroyAllWindows()


if __name__ == '__main__':
    main()
