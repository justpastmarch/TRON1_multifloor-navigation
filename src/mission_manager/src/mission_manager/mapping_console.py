"""Mapping-only backend in the existing mission_manager process."""
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
import uuid
from urllib.parse import urlparse,parse_qs

import rospy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
import tf2_ros

from mission_manager.mapping_engine import Process,mapper_command,save_grid,save_graph
from mission_manager.mapping_store import MapLibrary,atomic_json

def cloud_params(env):
    """LiDAR mounting and IMU calibration already approved for the stair stack."""
    import numpy as np
    import yaml
    path=env.get('STAIR_LIDAR_CONFIG')
    if not path:
        import rospkg
        path=Path(rospkg.RosPack().get_path('stair_supervisor'))/'config/stair_lidar_3f_4f_test.yaml'
    path=Path(path);document=yaml.safe_load(path.read_text())
    calibration=Path(document['calibration'])
    if not calibration.is_absolute():calibration=path.parent/calibration
    mapping=yaml.safe_load(calibration.read_text())['mapping']
    rotation=np.asarray(mapping['extrinsic_R'],float).reshape(3,3)
    return dict(base_from_lidar=document['base_from_lidar'],lidar_from_imu=rotation.T.tolist(),
                imu_from_lidar=dict(R=rotation.ravel().tolist(),T=[float(v) for v in mapping.get('extrinsic_T',[0,0,0])]))


def cloud_runner(command_prefix, params, log):
    """Run mapping_cloud (locally or through the mini PC tool) and stream PROGRESS lines."""
    def run(trajectory, output, progress):
        output=Path(output);parameters=output.parent/(output.name+'_params.json')
        atomic_json(parameters,params)
        command=command_prefix+[str(trajectory),str(parameters),str(output)]
        with open(log,'a') as stream:
            child=subprocess.Popen(command,stdout=subprocess.PIPE,stderr=stream,text=True,start_new_session=True)
            try:
                for line in child.stdout:
                    if line.startswith('PROGRESS '):
                        try:progress(float(line.split()[1]))
                        except ValueError:pass
                if child.wait():raise RuntimeError('3D 지도 생성 실패: '+str(log))
            finally:
                if child.poll() is None:
                    child.kill();child.wait()
        if (output/'cloud.npz').is_file():
            from mission_manager.mapping_cloud import finish_transport
            finish_transport(output)
        return json.loads((output/'result.json').read_text())
    return run


class MappingConsole:
    def __init__(self, root, env=None):
        self.library=MapLibrary(root);self.env=env or os.environ
        self.raw_tool=self.env.get('MAPPING_RAW_RECORD_TOOL','')
        self.cloud_tool=self.env.get('MAPPING_CLOUD_TOOL','')
        self.local_raw=self.env.get('MAPPING_LOCAL_RAW')=='1'
        self.raw_name=None;self.raw_recorder=None;self.photo=None
        self.lock=threading.RLock();self.worker=ThreadPoolExecutor(max_workers=1)
        self.cancel_event=threading.Event();self.jobs={};self.requests={}
        self.session=None;self.mapper=None;self.recorder=None;self.grid=None
        self.scan_received=0.;self.scan_stamp=0.;self.map_received=0.
        self.buffer=tf2_ros.Buffer(rospy.Duration(15));self.listener=tf2_ros.TransformListener(self.buffer)
        self.subs=[rospy.Subscriber('/mapping/map',OccupancyGrid,self.on_map,queue_size=1),
                   rospy.Subscriber('/scan',LaserScan,self.on_scan,queue_size=1)]
        from mission_manager.site_navigation import SiteNavigation
        self.site=SiteNavigation(self.library,self.buffer,self.env,self.env.get('MAPPING_SUPERVISOR_TOOL',''))
        self.server=None;self.closed=False

    def on_map(self,msg):
        with self.lock:self.grid=msg;self.map_received=time.monotonic()
    def on_scan(self,msg):
        with self.lock:self.scan_received=time.monotonic();self.scan_stamp=msg.header.stamp.to_sec()

    def snapshot(self):
        with self.lock:
            return dict(mode='mapping',active=False,locations=[],session=self.session,
                        scan_age_sec=time.monotonic()-self.scan_received if self.scan_received else None,
                        map_age_sec=time.monotonic()-self.map_received if self.map_received else None,
                        mapper_alive=bool(self.mapper and self.mapper.alive),
                        recording=bool(self.recorder and self.recorder.alive),
                        jobs=list(self.jobs.values())[-20:],maps=self.library.list(),
                        raw_recording=self.raw_name,site=self.site.snapshot(),robot=self.mapping_pose(),
                        photo=self.photo.mail_snapshot() if self.photo else dict(configured=False,reason='촬영 기능 미설정'),
                        root=str(self.library.root),motion_commands_sent=0)

    def mapping_pose(self):
        """Robot pose on the live SLAM map while mapping (map -> base_Link)."""
        if not (self.mapper and self.mapper.alive):return None
        import math
        try:t=self.buffer.lookup_transform('map','base_Link',rospy.Time(0),rospy.Duration(0.05))
        except Exception:return None
        q,p=t.transform.rotation,t.transform.translation
        return dict(x=round(p.x,3),y=round(p.y,3),yaw=round(math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),3),
                    age=round((rospy.Time.now()-t.header.stamp).to_sec(),2))

    def map_snapshot(self):
        from mission_manager.console_map import encode_map
        with self.lock:message=self.grid
        return encode_map(message) if message else dict(error='아직 작성된 지도가 없습니다.')

    def mapping_get(self, raw_path):
        url=urlparse(raw_path);parts=url.path.strip('/').split('/');q=parse_qs(url.query)
        if url.path=='/api/mapping/bags':
            roots=[Path(self.env.get('MAPPING_BAG_ROOT','/mnt/ethan/tron-bags/live/ui-tests'))]
            rows=[]
            for root in roots:
                if root.is_dir():
                    for p in sorted(root.glob('*.bag'),reverse=True):
                        if '_raw' not in p.name:rows.append(dict(id=p.name,name=p.name,bytes=p.stat().st_size))
            return rows[:100]
        if len(parts)==5 and parts[:2]==['api','maps']:
            _,_,identifier,key,action=parts
            if action=='preview':return self.library.preview(identifier,key)
            if action=='cloud':
                from mission_manager.mapping_cloud import compact_preview
                limit=max(1000,min(int(q.get('max',['250000'])[0]),400000))
                cache=self.library.result_path(identifier,key)/('preview_%d.trc'%limit)
                if not cache.is_file():
                    folder=self.library.result_path(identifier,key)
                    if (folder/'cloud.ply').is_file():
                        from mission_manager.mapping_cloud import read_ply_xyz
                        data=compact_preview(read_ply_xyz(folder/'cloud.ply'),limit)
                    else:data=compact_preview(self.library.file(identifier,key,'cloud.bin'),limit)
                    temporary=cache.with_suffix('.tmp');temporary.write_bytes(data);temporary.replace(cache)
                return cache.read_bytes(),'application/octet-stream'
            if action=='file':return self.library.file(identifier,key,q.get('name',[''])[0]),'application/octet-stream'
        raise ValueError('지원하지 않는 지도 조회입니다.')

    def mapping_request(self,path,data):
        # Driving commands never wait behind a mapping job; stop is always immediate.
        site={'/api/site/halt':self.site.halt,'/api/site/goto':self.site.goto,'/api/site/patrol':self.site.start_patrol,
              '/api/site/pose':self.site.set_pose,'/api/site/waypoints':self.site.set_waypoints}
        if path in site:return site[path](data)
        if path=='/api/photo/capture_mail':
            if not self.photo:raise ValueError('촬영 기능 미설정')
            return self.photo.capture_and_mail(data.get('recipient'))
        if path=='/api/mail/retry':
            if not self.photo or self.photo.mail is None:raise ValueError('메일 작업 미설정')
            return self.photo.mail.retry(data.get('id'),data.get('confirm_unknown') is True)
        if path=='/api/mail/settings':
            if not self.photo:raise ValueError('촬영 기능 미설정')
            if not isinstance(data.get('recipient'),str):raise ValueError('메일 주소를 입력하세요.')
            return self.photo.mail_settings(data['recipient'])
        operations={'/api/mapping/start':self.start,'/api/mapping/save':self.save,
                    '/api/mapping/stop':self.stop,'/api/mapping/compare':self.compare,
                    '/api/mapping/import_compare':self.import_compare,
                    '/api/site/start':self.site_start,'/api/site/stop':self.site.stop}
        if path not in operations:raise ValueError('지도 작성 모드에서는 이 명령을 지원하지 않습니다.')
        request_id=data.get('request_id')
        if not isinstance(request_id,str) or not request_id or len(request_id)>100:raise ValueError('요청 ID가 필요합니다.')
        with self.lock:
            if request_id in self.requests:
                prior=self.requests[request_id]
                if prior[0]!=path or prior[1]!=data:raise ValueError('같은 요청 ID로 다른 작업을 요청할 수 없습니다.')
                return dict(accepted=True,job_id=prior[2])
            busy=any(j['state'] in ['RUNNING','QUEUED'] for j in self.jobs.values())
            if busy and path=='/api/mapping/stop':self.cancel_event.set()
            if busy and path!='/api/mapping/stop':
                raise ValueError('지도 작업을 처리 중입니다. 완료 상태를 확인하세요.')
            identifier=uuid.uuid4().hex
            self.jobs[identifier]=dict(id=identifier,operation=path,state='QUEUED',detail='대기 중')
            self.requests[request_id]=(path,dict(data),identifier)
            if not busy:self.cancel_event.clear()
            self.worker.submit(self._execute,identifier,operations[path],dict(data,_job=identifier))
        return dict(accepted=True,job_id=identifier)

    def _execute(self,identifier,operation,data):
        with self.lock:self.jobs[identifier].update(state='RUNNING',detail='처리 중')
        try:
            result=operation(data)
            with self.lock:self.jobs[identifier].update(state='COMPLETE',detail='완료',result=result)
        except Exception as error:
            with self.lock:self.jobs[identifier].update(state='FAILED',detail=str(error))
            rospy.logwarn('Mapping task failed: %s',error)

    def site_start(self,data):
        return self.site.start(data,mapping_active=bool(self.mapper and self.mapper.alive))

    def start(self,data):
        import rosnode
        if self.mapper and self.mapper.alive:raise ValueError('이미 지도 작성 중입니다.')
        if self.site.active:raise ValueError('주행 중에는 지도 작성을 시작할 수 없습니다. 주행 종료 후 시작하세요.')
        conflict={'/amcl','/move_base','/map_server','/slam_toolbox','/slam_gmapping'} & set(rosnode.get_node_names())
        if conflict:raise ValueError('지도 작성과 충돌하는 기존 실행을 종료하세요: '+', '.join(sorted(conflict)))
        deadline=time.monotonic()+30
        while time.monotonic()<deadline:
            if self.cancel_event.is_set():raise RuntimeError('지도 시작 중단됨')
            if time.monotonic()-self.scan_received<2:
                try:self.buffer.lookup_transform('odom','base_Link',rospy.Time(0),rospy.Duration(.1));break
                except Exception:pass
            time.sleep(.2)
        else:raise ValueError('/scan 또는 odom→base_Link TF가 없습니다. 센서 연결 상태를 확인하세요.')
        if self.recorder:self.stop({})
        resume=None
        if data.get('resume_id'):
            folder=self.library.result_path(data['resume_id'],data.get('resume_key'))
            if not all((folder/f).is_file() for f in ['graph.posegraph','graph.data']):raise ValueError('이어서 작성할 그래프 파일이 없습니다.')
            resume=folder/'graph'
        name=str(data.get('name') or '').strip() or time.strftime('지도 %Y-%m-%d %H:%M:%S')
        identifier,directory=self.library.create(name)
        self.session=dict(id=identifier,name=name,state='STARTING',resume_id=data.get('resume_id'),resume_key=data.get('resume_key'))
        self.grid=None;self.map_received=0
        try:
            self.recorder=Process(['rosbag','record','-O',str(directory/'input.bag'),'/scan','/tron/wheel_odom_raw','/tf','/tf_static'],directory/'record.log')
            self._start_raw(identifier,directory)
            # Record subscriptions must exist before SLAM starts.
            time.sleep(.5)
            if not self.recorder.alive:raise RuntimeError('비교용 BAG 기록을 시작하지 못했습니다.')
            self.mapper=Process(mapper_command('toolbox','/mapping',directory,resume),directory/'toolbox.log')
            deadline=time.monotonic()+30
            while self.map_received==0 and time.monotonic()<deadline:
                if not self.mapper.alive:raise RuntimeError('SLAM Toolbox 시작 실패: '+str(directory/'toolbox.log'))
                if self.cancel_event.is_set():raise RuntimeError('지도 시작 중단됨')
                time.sleep(.2)
            if self.map_received==0:raise RuntimeError('SLAM 지도 출력 대기 시간이 지났습니다. 센서 시각과 TF를 확인하세요.')
            self.session['state']='MAPPING'
            atomic_json(directory/'capture.json',dict(topics=['/scan','/tron/wheel_odom_raw','/tf','/tf_static'],source='existing MID360 scan pipeline',
                                                     raw_lidar='/livox/lidar,/livox/imu,/camera1/color/image_raw/compressed on mini PC' if self.raw_name else 'not recorded',motion_commands_sent=0))
            return dict(session_id=identifier)
        except Exception:
            self.stop({})
            raise

    def save(self,data):
        if not self.session or not self.mapper or not self.mapper.alive:raise ValueError('작성 중인 지도가 없습니다.')
        message=self.grid
        if message is None:raise ValueError('저장할 지도 데이터가 없습니다.')
        directory=self.library.path(self.session['id'])
        key='saved_'+time.strftime('%H%M%S_')+uuid.uuid4().hex[:6]
        target=directory/key
        result=save_grid(message,target)
        result.update(method='toolbox',graph_saved=False)
        try:result['graph_saved']=save_graph('/mapping',target)
        except Exception as error:result['graph_error']=str(error)
        atomic_json(target/'result.json',result)
        return dict(session_id=self.session['id'],key=key,**result)

    def _start_raw(self,identifier,directory):
        """Raw LiDAR+IMU are recorded beside the publisher on the mini PC (the
        same recorder as stair runs). Failure only drops the later 3D map."""
        self.raw_name=None
        if self.local_raw:
            # Console runs on the mini PC beside the LiDAR: record the raw
            # stream into the session folder like the 2D input.
            try:
                self.raw_recorder=Process(['rosbag','record','-O',str(directory/'raw.bag'),'/livox/lidar','/livox/imu',
                                           '/camera1/color/image_raw/compressed','/camera1/color/camera_info'],directory/'raw_record.log')
            except OSError as error:
                atomic_json(directory/'raw.json',dict(state='failed',error='원본 LiDAR 녹화 시작 실패: '+str(error)));return
            self.raw_name='raw.bag'
            atomic_json(directory/'raw.json',dict(name='raw.bag',state='recording',host='local'));return
        if not self.raw_tool:
            atomic_json(directory/'raw.json',dict(state='unavailable',error='원본 녹화 도구 미설정'));return
        name='map_'+identifier
        # The mapping recorder also keeps the 2D inputs beside the sensors, so the
        # final maps do not depend on what crossed a weak link during the drive.
        command=[self.cloud_tool,'record',name] if self.cloud_tool else [self.raw_tool,'start',name]
        try:
            result=subprocess.run(command,capture_output=True,text=True,timeout=25)
            if result.returncode:raise RuntimeError(result.stderr.strip()[-300:] or '시작 실패')
        except (OSError,subprocess.TimeoutExpired,RuntimeError) as error:
            atomic_json(directory/'raw.json',dict(name=name,state='failed',error='원본 LiDAR 녹화 시작 실패: '+str(error)))
            rospy.logwarn('Raw LiDAR recording not started: %s',error);return
        self.raw_name=name
        atomic_json(directory/'raw.json',dict(name=name,state='recording',host='minipc',with_2d=bool(self.cloud_tool)))

    def _seal_raw(self):
        name,self.raw_name=self.raw_name,None
        if not name or not self.session:return
        directory=self.library.path(self.session['id'])
        if self.raw_recorder:
            self.raw_recorder.stop();self.raw_recorder=None
            state='sealed' if (directory/'raw.bag').is_file() else 'absent'
            atomic_json(directory/'raw.json',dict(name=name,state=state,host='local'));return
        try:
            result=subprocess.run([self.raw_tool,'seal',name],capture_output=True,text=True,timeout=90)
            if result.returncode:raise RuntimeError(result.stderr.strip()[-300:] or '마감 실패')
            state='absent' if 'RAW_BAG_ABSENT' in result.stdout else 'sealed'
            atomic_json(directory/'raw.json',dict(name=name,state=state,host='minipc',with_2d=bool(self.cloud_tool)))
        except (OSError,subprocess.TimeoutExpired,RuntimeError) as error:
            atomic_json(directory/'raw.json',dict(name=name,state='unverified',host='minipc',error=str(error)))

    def stop(self,data):
        # The live map at the end of the drive is the 2D result: keep it.
        if self.session and self.mapper and self.mapper.alive and self.grid is not None and self.session.get('state')=='MAPPING':
            try:self.save({})
            except Exception as error:rospy.logwarn('Final live map not saved: %s',error)
        if self.recorder:self.recorder.stop();self.recorder=None
        self._seal_raw()
        if self.mapper:self.mapper.stop();self.mapper=None
        if self.session:self.session['state']='STOPPED'
        return dict(stopped=True,bag_saved=bool(self.session and (self.library.path(self.session['id'])/'input.bag').is_file()))

    def compare(self,data):
        from mission_manager.mapping_compare import run_comparison
        if self.mapper and self.mapper.alive:raise ValueError('작성 종료 후 비교하세요. 저장과 BAG 마감이 먼저입니다.')
        directory=self.library.path(data.get('session_id'))
        source=directory/'input.bag'
        if not source.is_file():raise ValueError('저장이 완료된 비교용 BAG이 없습니다.')
        cloud=None
        raw=json.loads((directory/'raw.json').read_text()) if (directory/'raw.json').is_file() else {}
        progress=self._progress(data)
        if raw.get('state')=='sealed' and raw.get('host')=='local':
            if not (directory/'raw.bag').is_file():
                raise ValueError('이 기록의 원본 LiDAR는 미니 PC에 있습니다. 핫스팟 연결에서 지도 관리를 실행해(미니 PC 모드) 만드세요.')
            from mission_manager import mapping_voxelslam
            cloud=cloud_runner(['nice','-n','10',sys.executable,mapping_voxelslam.__file__,str(directory/'raw.bag')],cloud_params(self.env),directory/'cloud.log')
            live=self._live_source(directory,source)
            if live:
                from mission_manager.mapping_compare import run_live
                return run_live(source,directory,live,self.cancel_event,progress,cloud)
        elif raw.get('state')=='sealed' and raw.get('host')=='minipc' and self.cloud_tool:
            cloud=cloud_runner([self.cloud_tool,'build',raw['name']],dict(cloud_params(self.env),transport=True),directory/'cloud.log')
            if raw.get('with_2d'):
                source=self._fetch_2d(raw['name'],directory,progress) or source
        return run_comparison(source,directory,self.cancel_event,progress,cloud)

    def _live_source(self,directory,source):
        """Latest live map saved in this session, if the recording also holds
        the live SLAM trajectory for (nearly) every scan; else None -> replay."""
        from mission_manager.mapping_compare import live_trajectory
        saved=sorted(directory.glob('saved_*/result.json'),key=lambda p:p.stat().st_mtime)
        if not saved:return None
        try:rows,stamps=live_trajectory(source)
        except Exception as error:
            rospy.logwarn('Live trajectory unreadable, replaying: %s',error);return None
        if len(stamps)<10 or len(rows)<0.8*len(stamps):return None
        result=json.loads(saved[-1].read_text());result['key']=saved[-1].parent.name
        return result

    def _fetch_2d(self,name,directory,progress):
        """Complete 2D input recorded on the mini PC; None keeps the workstation copy."""
        target=directory/'input_minipc.bag'
        if target.is_file():return target
        progress(dict(step=1,steps=1,label='미니 PC 2D 기록 가져오기',fraction=0.,eta_sec=None,detail=''))
        partial=directory/'input_minipc.bag.part'
        try:
            with open(directory/'cloud.log','a') as log:
                result=subprocess.run([self.cloud_tool,'fetch2d',name,str(partial)],stdout=log,stderr=log,timeout=900)
            if result.returncode or not partial.is_file():raise RuntimeError('fetch2d 실패')
            partial.rename(target);return target
        except (OSError,subprocess.TimeoutExpired,RuntimeError) as error:
            rospy.logwarn('Mini PC 2D input not fetched, using the workstation recording: %s',error)
            if partial.exists():partial.unlink()
            return None

    def _progress(self,data):
        job=data.get('_job')
        def update(value):
            with self.lock:
                if job in self.jobs:
                    self.jobs[job]['progress']=value
                    self.jobs[job]['detail']='%s (%d/%d)'%(value['label'],value['step'],value['steps'])
        return update

    def import_compare(self,data):
        from mission_manager.mapping_compare import run_comparison
        name=data.get('bag_id','')
        if not isinstance(name,str) or Path(name).name!=name or not name.endswith('.bag'):raise ValueError('잘못된 BAG 이름입니다.')
        source=Path(self.env.get('MAPPING_BAG_ROOT','/mnt/ethan/tron-bags/live/ui-tests'))/name
        if not source.is_file():raise ValueError('BAG을 찾을 수 없습니다.')
        if self.mapper and self.mapper.alive:raise ValueError('지도 작성 종료 후 비교하세요.')
        identifier,directory=self.library.create(data.get('name') or name)
        # Make a minimal immutable 2D capture, leaving the original bag unchanged.
        from mission_manager.mapping_compare import prepare_input
        prepare_input(source,directory/'input.bag')
        atomic_json(directory/'source.json',dict(source=str(source)))
        raw=source.with_name(source.stem+'_raw.bag');cloud=None
        if raw.is_file():
            from mission_manager import mapping_voxelslam
            cloud=cloud_runner(['nice','-n','10',sys.executable,mapping_voxelslam.__file__,str(raw)],cloud_params(self.env),directory/'cloud.log')
        return run_comparison(directory/'input.bag',directory,self.cancel_event,self._progress(data),cloud)

    def close(self):
        if self.closed:return
        self.closed=True;self.cancel_event.set()
        self.site.halt()
        self.worker.shutdown(wait=True)
        self.stop({})
        if self.site.active:self.site.stop()
        if self.photo:
            self.photo.capture_stop.set()
            if self.photo.mail:self.photo.mail.close()
        for sub in self.subs:sub.unregister()
        self.listener.unregister()
        if self.server:self.server.close()


class OnDemandCamera:
    """Subscribe to the RGB stream only while one photo is taken: the mapping
    link may be a phone hotspot that cannot carry a continuous image stream."""
    def __init__(self,topic,timeout):
        self.topic,self.timeout=topic,timeout
    def capture_photo(self,location_id,output,cancelled):
        from mission_manager.photo_capture import PhotoCapture
        camera=PhotoCapture(self.topic,self.timeout)
        try:return camera.capture(location_id,output,cancelled)
        finally:
            camera.subscriber.unregister();camera.recording.unregister()


def mapping_photo(output_base):
    """Same capture-and-mail path, recipient and outbox as the driving console."""
    if not output_base:return None
    try:
        import rospkg
        import yaml
        from mission_manager.mail_outbox import MailOutbox
        from mission_manager.photo_mission import PhotoMission
        settings=yaml.safe_load((Path(rospkg.RosPack().get_path('mission_manager'))/'config/photo_tour.yaml').read_text())
        mail=MailOutbox(Path(output_base)/'photos')
        return PhotoMission(settings,output_base,OnDemandCamera(settings['image_topic'],float(settings['frame_timeout_sec'])),mail=mail)
    except Exception as error:
        rospy.logwarn('Photo mail unavailable in mapping mode: %s',error)
        return None


def main():
    from mission_manager.mission_console import ConsoleServer
    import rospkg
    default='/mnt/ethan/tron-bags/mapping' if os.path.ismount('/mnt/ethan') else str(Path.home()/'TRON1_maps/mapping')
    backend=MappingConsole(rospy.get_param('~mapping_output_root',os.environ.get('MAPPING_OUTPUT_ROOT',default)))
    backend.photo=mapping_photo(rospy.get_param('~scan_output_base',os.environ.get('SCAN_OUTPUT_BASE','')))
    html=Path(rospkg.RosPack().get_path('mission_manager'))/'config/mapping_console.html'
    class NoDoor:
        def __init__(self,*args):pass
        def snapshot(self):return dict(reason='지도 작성 모드')
        def close(self):pass
    backend.server=ConsoleServer(backend,html,int(rospy.get_param('~console_port',8766)),door_factory=NoDoor)
    rospy.on_shutdown(backend.close)
    rospy.loginfo('Mapping GUI ready: http://127.0.0.1:%s',backend.server.http.server_port)
    rospy.spin()
    backend.close()
    return 0
