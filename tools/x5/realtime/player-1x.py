from pathlib import Path
import csv,sys,time,subprocess,os,array
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import rclpy
from px4_msgs.msg import SensorCombined
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import qos_profile_sensor_data,QoSProfile,ReliabilityPolicy
custom = os.environ.get('OV_REPLAY_ROOT')
# Recorded BMP/CSV exports keep their real stamps and lack synthetic IMU metadata.
recorded = os.environ.get('OV_REPLAY_RECORDED_ROOT')
if custom and recorded:
 raise ValueError('specify either a generated case or a recorded BMP/CSV root, not both')
root = Path(custom) if custom else Path(recorded) if recorded else Path.home()/'x5-kalibr/drift-01'
pattern = '*.png' if custom else '*.bmp'
# Optional transport stress: replay identical grayscale content in three BGR channels.
encoding = os.environ.get('OV_REPLAY_ENCODING', 'mono8')
if encoding not in ('mono8', 'bgr8'):
 raise ValueError('OV_REPLAY_ENCODING must be mono8 or bgr8')
out=Path(sys.argv[1]); mode=sys.argv[2]; first=int(min((root/'cam0').glob(pattern)).stem); prefix='/audit_drift_01/'
rclpy.init(args=[]); node=rclpy.create_node('replay_'+mode); flag=out/'epoch'; clk=time.monotonic
def prepare_pair(row):
 start = clk()
 msgs = []
 for cam, path in enumerate(row):
  img = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
  if img is None:
   raise ValueError('unreadable image: ' + str(path))
  if encoding == 'bgr8':
   img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
  msg = Image()
  msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(int(path.stem), 10**9)
  msg.header.frame_id = 'cam%d' % cam
  msg.height, msg.width = img.shape[:2]
  msg.step = img.strides[0]
  msg.encoding = encoding
  msg.data = array.array('B', img.tobytes())
  msgs.append(msg)
 return msgs, start, clk()

if mode=='parent':
 rows = []
 def pose(m):
  received = clk()
  p = m.pose.pose.position
  q = m.pose.pose.orientation
  c = m.pose.covariance
  rows.append((m.header.stamp.sec*10**9+m.header.stamp.nanosec,received,p.x,p.y,p.z,q.x,q.y,q.z,q.w,c[0],c[7],c[14]))
 sub=node.create_subscription(PoseWithCovarianceStamped,'/audit_drift_01/poseimu',pose,200);
 camera_bin=os.environ.get('OV_REPLAY_CAMERA_BIN')
 if camera_bin and not custom: raise ValueError('native camera publisher supports generated data only')
 kids=[subprocess.Popen(([camera_bin] if i=='cam' and camera_bin else [sys.executable,__file__])+[sys.argv[1],i]) for i in ['imu','cam']]; start=clk()
 try:
  while not all((out/(i+'.ready')).exists() for i in ['imu','cam']):
   if clk()-start>35 or any(k.poll() is not None for k in kids): raise RuntimeError('discovery failed')
   time.sleep(.1)
  epoch_tmp = flag.with_suffix('.tmp')
  epoch_tmp.write_text(str(clk()+1))
  epoch_tmp.replace(flag)
  while any(k.poll() is None for k in kids):
   if clk()-start>150: raise RuntimeError('playback timeout')
   rclpy.spin_once(node,timeout_sec=.04)
  assert all(k.returncode==0 for k in kids); end=clk()+3
  while clk()<end:rclpy.spin_once(node,timeout_sec=.04)
 finally:
  for k in kids:
   if k.poll() is None:
    k.terminate()
    try:
     k.wait(timeout=2)
    except subprocess.TimeoutExpired:
     k.kill()
     k.wait()
  with (out/'pose.csv').open('w', newline='') as f:
   writer = csv.writer(f)
   writer.writerow(['stamp_ns','wall_monotonic','x','y','z','qx','qy','qz','qw','cov_x','cov_y','cov_z'])
   writer.writerows(rows)
else:
 with ExitStack() as resources:
  if mode=='imu':
   pubs=[node.create_publisher(SensorCombined,prefix+'imu',QoSProfile(depth=128,reliability=ReliabilityPolicy.BEST_EFFORT))]; data=list(csv.reader((root/'imu0.csv').open()))[1:];msg=SensorCombined()
  else:
   import cv2
   cv2.setNumThreads(1)
   pubs = [node.create_publisher(Image, prefix+s, 5) for s in ('left','right')]
   left, right = [sorted((root / eye).glob(pattern)) for eye in ('cam0', 'cam1')]
   if not left or len(left) != len(right):
    raise ValueError('incomplete stereo input')
   data = list(zip(left, right))
   if any(abs(int(a.stem)-int(b.stem)) >= 10**6 for a,b in data):
    raise ValueError('stereo timestamps differ by at least 1 ms')
   # Keep BMP reads and ROS image construction off the real-recording deadline path.
   # Keep a bounded FIFO ahead of the original deadlines. Synthetic Python runs
   # preserve their previous decode-on-demand memory and timing profile.
   pending = deque()
   stages = []
   if not custom:
    loader = resources.enter_context(ThreadPoolExecutor(max_workers=1))
    remaining = iter(data)
    for _ in range(min(48, len(data))):
     pending.append(loader.submit(prepare_pair, next(remaining)))
    pending[-1].result()  # single FIFO worker: whole starting window is ready
  while not all(p.get_subscription_count()==1 for p in pubs):time.sleep(.05)
  (out/(mode+'.ready')).touch()
  while not flag.exists():time.sleep(.01)
  epoch=float(flag.read_text()); times=[]
  for row in data:
   if mode=='imu':
    ns=int(row[0]);msg.timestamp=ns//1000;msg.gyro_rad=array.array('f',map(float,row[1:4]));msg.accelerometer_m_s2=array.array('f',map(float,row[4:7]));
    if custom: msg.gyro_integral_dt=2500; msg.accelerometer_integral_dt=2500
    msgs=[msg] # unrecorded metadata stays default; node reads timestamp_rel, assumes coincident axes
   else:
    ns = max(int(p.stem) for p in row)
    if pending:
     msgs, prep_start, prep_end = pending.popleft().result()
     following = next(remaining, None)
     if following is not None:
      pending.append(loader.submit(prepare_pair, following))
    else:
     msgs, prep_start, prep_end = prepare_pair(row)
   deadline=epoch+(ns-first)*1e-9; delta=deadline-clk();
   if delta>0:time.sleep(delta)
   publish_start = clk()
   for p,m in zip(pubs,msgs):p.publish(m)
   published = clk()
   times.append((ns,published-deadline))
   if mode == 'cam':
    stages.append((ns, deadline, prep_start, prep_end, publish_start, published))
  if mode == 'cam':
   # publish() only submits to the DDS writer. Keep that writer alive until the
   # final reliable images are acknowledged, without changing any send deadline.
   from rclpy.duration import Duration
   for publisher in pubs:
    if not publisher.wait_for_all_acked(Duration(seconds=5)):
     raise RuntimeError('final camera messages were not acknowledged')
   with (out/'cam-stages.csv').open('w') as f:
    writer = csv.writer(f)
    writer.writerow(['stamp_ns','deadline','prepare_start','prepare_end','publish_start','publish_end'])
    writer.writerows(stages)
  with (out/(mode+'-send.csv')).open('w') as f:csv.writer(f).writerows(times)
  print(mode,len(data),flush=True)
node.destroy_node();rclpy.shutdown()
