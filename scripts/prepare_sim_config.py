"""Use live camera calibration; never reuse hardware intrinsics in simulation."""
import os,sys,time,pathlib,yaml,rclpy,math
from sensor_msgs.msg import CameraInfo
from rclpy.qos import qos_profile_sensor_data
root=pathlib.Path(__file__).resolve().parents[1]
profile=os.environ.get('SP_PROFILE','sentry.yaml')
config=yaml.safe_load((root/'configs'/profile).read_text())
# Image age already uses ROS simulation time in sentry_sim; only add future delay.
timing=yaml.safe_load((root/'configs/sim_timing.yaml').read_text())
for key in ('high_speed_delay_time','low_speed_delay_time'):
    value=float(timing[key])
    if not math.isfinite(value) or value<0:raise ValueError(f'{key} must be finite and nonnegative')
    config[key]=value
rclpy.init();node=rclpy.create_node('sp_vision_camera_calibration');received=[]
node.create_subscription(CameraInfo,'/camera/camera_info',received.append,qos_profile_sensor_data)
deadline=time.monotonic()+30
while not received and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.2)
if not received:raise SystemExit('No /camera/camera_info; start simulation first')
info=received[-1]
assert info.k[0]>0 and info.width>0 and info.height>0
config.update(camera_matrix=[float(v) for v in info.k],distort_coeffs=([float(v) for v in info.d]+[0.]*5)[:5],
    image_width=info.width,image_height=info.height,
    R_camera2gimbal=[1,0,0,0,1,0,0,0,1],t_camera2gimbal=[0,0,0],
    R_gimbal2imubody=[1,0,0,0,1,0,0,0,1],yaw_offset=0,pitch_offset=0,
    enemy_color='red',threshold=18.,use_roi=False,yolo_name='yolov8')
# Dynamic TF supplies camera extrinsics in the node; offsets above are placeholders.
path=pathlib.Path(sys.argv[1]);path.parent.mkdir(parents=True,exist_ok=True)
path.write_text(yaml.safe_dump(config,sort_keys=False));print('Camera calibration:',info.width,info.height,'->',path)
node.destroy_node();rclpy.shutdown()
