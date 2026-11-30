from pathlib import Path
import csv,sys,time,subprocess,os,array
from collections import Counter
import rclpy
from px4_msgs.msg import SensorCombined
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import qos_profile_sensor_data,QoSProfile,ReliabilityPolicy
root=Path.home()/'x5-kalibr/drift-01'; out=Path(sys.argv[1]); mode=sys.argv[2]; first=int(min((root/'cam0').glob('*.bmp')).stem); prefix='/audit_drift_01/'
rclpy.init(args=[]); node=rclpy.create_node('replay_'+mode); flag=out/'epoch'; clk=time.monotonic
if mode=='parent':
 f=(out/'pose.csv').open('w',1); w=csv.writer(f);w.writerow(['stamp_ns','wall_monotonic','x','y','z','qx','qy','qz','qw','cov_x','cov_y','cov_z']);
 def pose(m):
  p=m.pose.pose.position;q=m.pose.pose.orientation;c=m.pose.covariance;w.writerow([m.header.stamp.sec*10**9+m.header.stamp.nanosec,clk(),p.x,p.y,p.z,q.x,q.y,q.z,q.w,c[0],c[7],c[14]])
 sub=node.create_subscription(PoseWithCovarianceStamped,'/audit_drift_01/poseimu',pose,200); kids=[subprocess.Popen([sys.executable,__file__,sys.argv[1],i]) for i in ['imu','cam']]; start=clk()
 try:
  while not all((out/(i+'.ready')).exists() for i in ['imu','cam']):
   if clk()-start>35 or any(k.poll() is not None for k in kids): raise RuntimeError('discovery failed')
   time.sleep(.1)
  flag.write_text(str(clk()+1));
  while any(k.poll() is None for k in kids):
   if clk()-start>150: raise RuntimeError('playback timeout')
   rclpy.spin_once(node,timeout_sec=.04)
  assert all(k.returncode==0 for k in kids); end=clk()+3
  while clk()<end:rclpy.spin_once(node,timeout_sec=.04)
 finally:
  for k in kids:
   if k.poll() is None:k.terminate(); k.wait()
  f.close()
else:
 if mode=='imu':
  pubs=[node.create_publisher(SensorCombined,prefix+'imu',QoSProfile(depth=128,reliability=ReliabilityPolicy.BEST_EFFORT))]; data=list(csv.reader((root/'imu0.csv').open()))[1:];msg=SensorCombined()
 else:
  import cv2
  cv2.setNumThreads(1); pubs=[node.create_publisher(Image,prefix+s,5) for s in ('left','right')];data=list(zip(sorted((root/'cam0').glob('*.bmp')),sorted((root/'cam1').glob('*.bmp')))); assert all(abs(int(a.stem)-int(b.stem))<10**6 for a,b in data)
 while not all(p.get_subscription_count()==1 for p in pubs):time.sleep(.05)
 (out/(mode+'.ready')).touch()
 while not flag.exists():time.sleep(.01)
 epoch=float(flag.read_text()); times=[]
 for row in data:
  if mode=='imu':
   ns=int(row[0]);msg.timestamp=ns//1000;msg.gyro_rad=array.array('f',map(float,row[1:4]));msg.accelerometer_m_s2=array.array('f',map(float,row[4:7]));msgs=[msg] # unrecorded metadata stays default; node reads timestamp_rel, assumes coincident axes
  else:
   msgs=[];ns=max(int(p.stem) for p in row)
   for cam,p in enumerate(row):
    img=cv2.imread(str(p),0);m=Image();m.header.stamp.sec,m.header.stamp.nanosec=divmod(int(p.stem),10**9);m.header.frame_id='cam%d'%cam;m.height,m.width=img.shape;m.step=m.width;m.encoding='mono8';m.data=array.array('B',img.tobytes());msgs.append(m)
  deadline=epoch+(ns-first)*1e-9; delta=deadline-clk();
  if delta>0:time.sleep(delta)
  for p,m in zip(pubs,msgs):p.publish(m)
  times.append((ns,clk()-deadline))
 with (out/(mode+'-send.csv')).open('w') as f:csv.writer(f).writerows(times)
 print(mode,len(data),flush=True)
node.destroy_node();rclpy.shutdown()
