import sys,json,csv
writer=csv.writer(sys.stdout,lineterminator='\n')
writer.writerow('epoch ax ay az gx gy gz head lift left right status yaw pitch'.split())
with open(sys.argv[1]) as stream:
    for line in stream:
        record=json.loads(line)
        if record['kind']!='robot_state': continue
        d=record['data']
        writer.writerow([record['t'],*[d.get(sensor,{}).get(k,0.) for sensor in ('accel','gyro') for k in 'xyz'],
                         *[d.get(k,0) for k in ('head_angle_rad','lift_height_mm','left_wheel_speed_mmps','right_wheel_speed_mmps','status','pose_angle_rad','pose_pitch_rad')]])
