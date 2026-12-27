"""Fuckstick Control Station 0.16.1 | TurboPi manual control. Run python3 fcs_v0161.py."""
import time, threading, json, subprocess, sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import os, tempfile, http.client, shutil
CFG_PATH=Path.home()/'fuckstick'/'fcs-settings.json'
# Integer-only fields; reserve threshold in hundredths of a volt.
FIELDS={
 'left':(5,500,5,200),'right':(5,500,5,200),
 'up':(5,365,5,200),'down':(5,435,5,150),
 'tap':(1,10,1,5),'slew':(5,25,5,15),
 'quality':(45,90,1,78),'duty':(5,25,5,25),
 'mah':(500,6000,50,2200),'reserve':(720,770,5,730),
 'window':(5,60,5,15)}
DRIVE_FIELDS={'m1': (80, 110, 1, 100), 'm2': (80, 110, 1, 100), 'm3': (80, 110, 1, 100), 'm4': (80, 110, 1, 100), 'accel': (1, 6, 1, 3), 'decel': (2, 12, 1, 6)}
FIELDS.update(DRIVE_FIELDS)
DEFAULTS={k:v[3] for k,v in FIELDS.items()}
def valid(values):
    return (type(values)==dict and values.keys()==FIELDS.keys()
            and all(type(values[k])==int and lo<=values[k]<=hi and (values[k]-lo)%step==0
                    for k,(lo,hi,step,_) in FIELDS.items())
            and values['window'] in (5,15,30,60))

def load_settings():
    if not CFG_PATH.exists():return {'rev':0,'values':DEFAULTS.copy()}
    s=json.loads(CFG_PATH.read_text())
    # Preserve the v0.15 values schema on disk so rollback can read it.
    drive_values=s.pop('calibration',{k:DEFAULTS[k] for k in DRIVE_FIELDS})
    if type(drive_values)!=dict or drive_values.keys()!=DRIVE_FIELDS.keys():
        raise ValueError('Invalid drive calibration')
    s['values'].update(drive_values)
    if not valid(s['values']) or type(s['rev'])!=int or s['rev']<0:
        raise ValueError('Invalid fcs-settings.json. Check settings before starting.')
    return s

SETTINGS=load_settings()
def cfg(k):return SETTINGS['values'][k]

def save_settings(msg):
    global SETTINGS,pt_last
    if type(msg)!=dict or type(msg.get('rev'))!=int or not valid(msg.get('values')):return 400
    with drive.lock,pt_lock:
        if drive.owner or pt_pending or msg['rev']!=SETTINGS['rev']:return 409
        new={'rev':msg['rev']+1,'values':dict(msg['values'])}
        temp=None
        try:
            with tempfile.NamedTemporaryFile('w',dir=CFG_PATH.parent,delete=False) as out:
                temp=Path(out.name)
                disk={'rev':new['rev'],'values':new['values'].copy()}
                disk['calibration']={k:disk['values'].pop(k) for k in DRIVE_FIELDS}
                json.dump(disk,out,indent=2);out.flush();os.fsync(out.fileno())
            os.replace(temp,CFG_PATH)
        except OSError as e:
            print('Settings write failed',e,flush=True)
            if temp:temp.unlink(missing_ok=True)
            return 500
        SETTINGS=new
        pt_last=None
        print('Saved configuration revision',new['rev'],flush=True)
        return 204

data = {}
last_valid={}
def read(path):
    return Path(path).read_text()
def update(key, value):
    data[key]=(time.monotonic(),value)
    if value is not None:last_valid[key]=data[key][0]

def worker(key, task):
    while True:
        try:
            task()
        except Exception as e:
            print(key, str(e), flush=True)
        update(key,None)
        time.sleep(5)

def camera():
    import cv2
    cap=cv2.VideoCapture(0)
    next_light=0
    try:
        cap.set(3,640)
        cap.set(4,480)
        while True:
            ok,img=cap.read()
            if not ok: raise RuntimeError('Camera busy or missing')
            ok,jpg=cv2.imencode('.jpg',img,[cv2.IMWRITE_JPEG_QUALITY,cfg('quality')])
            if ok: update('video',jpg.tobytes())
            if time.monotonic()>=next_light:
                next_light=time.monotonic()+1
                try:update('brightness',round(float(img[::16,::16].mean())))
                except Exception:update('brightness',None)
    finally:
        cap.release()

def sonar():
    import smbus
    bus=smbus.SMBus(1)
    previous=None
    try:
        while True:
            try:
                mm=bus.read_word_data(0x77,0)
                good=0<mm<65535
                reason='online' if good else 'invalid raw '+str(mm)
            except OSError as exc:
                good=False
                reason='I2C error '+str(exc)
            update('range',mm if good else None)
            if reason!=previous:
                print('Sonar',reason,flush=True)
                previous=reason
            time.sleep(.25)
    finally:
        bus.close()

from contextlib import suppress
import signal
import fcs_watchdog as wd

HOME=Path(__file__).resolve().parent
MUTE=HOME/'.fcs-muted'
TEST=HOME/'.fcs-lamp-test'
STOP=threading.Event()
OFF=(0,0,0)
AMBER=(42,15,0)
GREEN=(0,32,0)
RED=(48,0,0)
TONES={'STARTING':(1900,.09,.1,1),'WARNING':(1400,.10,.12,2),
       'CRITICAL':(1000,.18,.12,3)}
SILENT=(1000,0.,0.,1)

def lamps(state,t):
    if state=='STARTING':
        return tuple(round(v*(.2+.8*abs(t%2-1))) for v in AMBER)
    if state=='WARNING': return AMBER if t%1.4<.7 else OFF
    if state=='CRITICAL': return RED if t%.6<.3 else OFF
    return GREEN

def choose(active,uptime,ready,healthy):
    if any(wd.RULES[k][0]=='CRITICAL' for k in active): return 'CRITICAL'
    if active: return 'WARNING'
    if uptime<4 or (not ready and uptime<12): return 'STARTING'
    if not ready or not healthy: return 'WARNING'
    return 'NORMAL'

class Lights:
    def __init__(self,device):
        self.device=device
        self.last=None
        self.last_sent=-10
        self.state=None
        self.muted=False
        self.test=None

        self.since=None
        self.alarmed=False
        self.next_sonar=0
        self.other_warning=False

    def display(self,t,state,muted,request=False,sonar_only=False,missing=False):
        if muted and not self.muted: self.device.set_buzzer(*SILENT)
        self.muted=muted
        sound=None
        if self.state!=state:
            print('Indicator',state,flush=True)
            self.state=state
            sound=TONES.get(state)
        if not missing:
            self.since=None
            self.alarmed=False
        elif self.since is None:
            self.since=t
        if state=='WARNING':
            if sonar_only:
                sound=None
                if missing and not self.alarmed and t-self.since>=3:
                    self.alarmed=True
                    if t>=self.next_sonar:
                        sound=TONES['WARNING']
                        self.next_sonar=t+60
            elif not self.other_warning:
                sound=TONES['WARNING']
        self.other_warning=state=='WARNING' and not sonar_only
        if state!='NORMAL':
            self.test=None
            if request: print('Lamp test skipped during',state,flush=True)
        elif request:
            self.test=t
            print('Lamp test started',flush=True)
        color=lamps(state,t)
        if self.test is not None:
            phase=int((t-self.test)/1.2)
            if phase<3:
                color=(AMBER,RED,GREEN)[phase]
                if request: sound=TONES['STARTING']
            else:
                self.test=None
                print('Lamp test complete',flush=True)
        if sound and not muted: self.device.set_buzzer(*sound)
        if color!=self.last or t-self.last_sent>=5:
            self.device.set_rgb([[1,*color],[2,*color]])
            self.last=color
            self.last_sent=t

    def close(self):
        with suppress(Exception): self.device.set_buzzer(*SILENT)
        with suppress(Exception): self.device.set_rgb([[1,0,0,0],[2,0,0,0]])

import secrets
TOKEN=secrets.token_hex(24)
pt_lock=threading.Lock()
pt_pending=None
pt_ready=0
pt_last=None

def pt_tick(controller,allowed):
    global pt_ready,pt_pending,pt_last
    with pt_lock:
        now=time.monotonic()
        pt_ready=now+.45 if allowed else 0
        req,pt_pending=pt_pending,None
        if req is None: return
        timestamp,x,y,event,result=req
        try:
            if allowed and now-timestamp<.4:
                # Positive UI x is right; positive UI y is up. Offsets in microseconds.
                travel=max(abs(x-pt_last[0]),abs(y-pt_last[1])) if pt_last else 150
                controller.pwm_servo_set_position(max(.15,travel/350),[[1,1535+y],[2,1500-x]])
                pt_last=[x,y]
                result.append(True)
        finally:
            event.set()

def pt_send(x,y):
    global pt_pending
    # Absolute pulse guards from the SDK demo, not calibrated mount limits.
    if type(x)!=int or type(y)!=int or not (-500<=x<=500 and -435<=y<=365): return False
    done,result=threading.Event(),[]
    with pt_lock:
        now=time.monotonic()
        if not (-cfg('left')<=x<=cfg('right') and -cfg('down')<=y<=cfg('up')):return False
        if now>=pt_ready or pt_pending or (pt_last is None and (x or y)): return False
        pt_pending=(now,x,y,done,result)
    done.wait(.5)
    return bool(result)

# Wheel order FL, FR, RL, RR. Positive means tire rolling forward.
ZERO=(0,0,0,0)
def mix(f,s,r,cap):
    m=(f+s+r,f-s-r,f-s+r,f+s-r)
    scale=cap/max(1,*map(abs,m))
    return tuple(round(v*scale) for v in m)

def calibrated(wheels,cap):
    # Chassis order FL, FR, RL, RR. Scale before hardware polarity.
    ceiling=min(25,cap)
    return tuple(max(-ceiling,min(ceiling,round(v*cfg(k)/100)))
                 for v,k in zip(wheels,('m4','m1','m3','m2')))

def channels(wheels):
    fl,fr,rl,rr=wheels
    return [[1,fr],[2,rr],[3,-rl],[4,-fl]]

class LockedBoard:
    """Serialize SDK calls. Motor timing runs independently of the health poll."""
    def __init__(self,raw):
        self.raw=raw
        self.lock=threading.Lock()
    def __getattr__(self,name):
        method=getattr(self.raw,name)
        def call(*args,**kwargs):
            with self.lock:
                return method(*args,**kwargs)
        return call

def permits(d,active,t,healthy,video_ok,ending):
    base=(not ending and healthy and video_ok and t>=4
          and d.get('cpu') is not None and d.get('temp') is not None
          and d.get('power') in ('No dips','Earlier dip')
          and d.get('volts') is not None and 7.1<=d['volts']<=8.4
          and not active.difference({'SNS-001'}))
    sonar_fault=d.get('range') is None or 'SNS-001' in active
    return base and not sonar_fault,base and sonar_fault and t>=12

from collections import deque
import ipaddress

EXTRA={
 'BAT-002':('CRITICAL','Pack outside 7.10–8.40 V'),
 'MON-001':('CRITICAL','Watchdog service unavailable'),
 'SYS-002':('WARNING','Pi telemetry stale'),
 'DRV-001':('CRITICAL','Motor output stopped'),
 'MON-002':('CRITICAL','Controller monitor exception')}
def describe(code):
    if code in EXTRA:return EXTRA[code]
    level,_,label=wd.RULES[code]
    return level,label

def faults(d,active,healthy,video_ok,ending):
    issues=set(active)
    if d.get('range') is None:issues.add('SNS-001')
    if not video_ok:issues.add('VID-001')
    if not healthy:issues.add('MON-001')
    if ending:issues.add('DRV-001')
    if d.get('volts') is None:issues.add('COM-001')
    elif not 7.1<=d['volts']<=8.4:issues.add('BAT-002')
    if d.get('power')=='Low now':issues.add('PWR-001')
    if any(d.get(k) is None for k in ('cpu','temp','power')):issues.add('SYS-002')
    return issues

class AlarmLog:
    def __init__(self):
        self.lock=threading.Lock()
        self.live={}
        self.first=[]
        self.history=deque(maxlen=200)
        self.last=''
        self.dirty=threading.Event()
        self.failed=False
        self.path=CFG_PATH.with_name('fcs-alarms.json')
        self.gateway=None
    def load(self):
        try:
            saved=json.loads(self.path.read_text())
            self.history.extend(saved['events'])
            self.last=saved['last']
        except FileNotFoundError:pass
        except Exception as e:print('Alarm history unreadable',e,flush=True)
        self.event('START','FCS 0.16.1')
    def save(self):
        with self.lock:
            self.dirty.clear()
            record=dict(events=list(self.history),last=self.last)
        try:
            with tempfile.NamedTemporaryFile('w',dir=self.path.parent,delete=False) as out:
                json.dump(record,out)
            os.replace(out.name,self.path)
            self.failed=False
        except OSError as e:
            if not self.failed:print('Alarm history write failed',e,flush=True)
            self.failed=True
            self.dirty.set()
            with suppress(Exception):Path(out.name).unlink(missing_ok=True)
    def writer(self):
        while not STOP.wait(1):
            if self.dirty.is_set():self.save()
    def add(self,tag,text):
        row=time.strftime('%m-%d %H:%M:%S',time.gmtime())+'  '+tag+'  '+text
        self.history.appendleft(row)
        if tag=='DISARM':self.last=row
        self.dirty.set()
    def event(self,tag,text):
        with self.lock:self.add(tag,text)
    def sync(self,codes):
        with self.lock:
            for k in sorted(self.live.keys()-codes):
                del self.live[k]
                self.add('CLEAR',k+' '+describe(k)[1])
            initial=not self.live
            if initial:self.first=sorted(codes)
            for k in sorted(codes-self.live.keys()):
                level,label=describe(k)
                self.live[k]=dict(code=k,level=level,label=label,id=secrets.token_hex(8),ack=False,
                                  since=time.strftime('%H:%M:%S',time.gmtime()))
                self.add('FIRST' if initial else 'FAULT',k+' '+label)
    def ack(self,uid):
        with self.lock:
            for k,v in self.live.items():
                if uid==v['id']:
                    if not v['ack']:self.add('ACK',k+' '+v['label'])
                    v['ack']=True
                    return 204
        return 409
    def snapshot(self):
        with self.lock:
            return dict(active=[v.copy() for v in self.live.values()],first=self.first,last=self.last,
                        events=list(self.history)[:30],failed=self.failed,gateway=self.gateway)

alarms=AlarmLog()
# Advisory only. No control, alarm acknowledgement or external inference.
HELP={
 'pack':(5,'I am running low. Can you bring me in for a charge?'),
 'sonar':(10,'My forward sonar is offline. Can you check the sensor?'),
 'dark':(15,'I can barely see. Can you turn on a light or check the lens?')}
class Assist:
    def __init__(self):
        self.lock=threading.Lock()
        self.pending={}
        self.since={}
        self.clear={}
        self.next={}
        self.count={}
    def raise_one(self,k):
        self.count[k]=self.count.get(k,0)+1
        self.pending[k]=dict(id=secrets.token_hex(8),key=k,message=HELP[k][1],
                             state='requested',count=self.count[k],until=0)
        alarms.event('ASSIST',k+' #'+str(self.count[k]))
    def sample(self,t,flags):
        with self.lock:
            for k,(delay,_) in HELP.items():
                flag=flags.get(k)
                if flag is True:
                    self.clear.pop(k,None)
                    start=self.since.setdefault(k,t)
                    if k not in self.pending and t-start>=delay and t>=self.next.get(k,0):
                        self.raise_one(k)
                else:
                    self.since.pop(k,None)
                    if k in self.pending and t-self.clear.setdefault(k,t)>=5:
                        self.pending.pop(k)
                        self.next[k]=t+90
                        alarms.event('ASSIST',k+(' recovered' if flag is False else ' data lost'))
                item=self.pending.get(k)
                if item and item['state']=='standby' and t>=item['until'] and flag is True:
                    self.raise_one(k)
    def action(self,msg):
        if set(msg)!={'assist','action'} or msg['action'] not in ('ack','standby','resolved'):return 400
        with self.lock:
            for k,item in list(self.pending.items()):
                if item['id']!=msg['assist']:continue
                t=time.monotonic()
                action=msg['action']
                if action=='resolved':
                    del self.pending[k]
                    self.next[k]=t+300
                else:
                    item.update(state=action,until=t+300 if action=='standby' else 0,id=secrets.token_hex(8))
                alarms.event('ASSIST',k+' '+action)
                return 204
        return 409
    def snapshot(self):
        with self.lock:
            return [dict(self.pending[k],remaining=max(0,int(self.pending[k]['until']-time.monotonic())))
                    for k in HELP if k in self.pending]

assist=Assist()
def help_loop():
    dark=False
    while not STOP.wait(1):
        try:
            d=current()
            level=d.get('brightness')
            dark=level is not None and level<(39 if dark else 27)
            state=(d.get('battery') or {}).get('state')
            assist.sample(time.monotonic(),{
                'sonar':d.get('range') is None,
                'pack':state in ('Low','Reserve') if state in ('Monitoring','Low','Reserve') else None,
                'dark':dark if level is not None and time.monotonic()-data.get('video',(0,None))[0]<2 else None})
        except Exception as exc:print('Assist skipped',type(exc).__name__,flush=True)


def sensor_ages():
    now=time.monotonic()
    result={}
    for k in ('video','range','volts','power','cpu','temp','wifi'):
        stamp,value=data.get(k,(0,None))
        age=round(max(0,now-last_valid[k]),2) if k in last_valid else None
        result[k]=[age,value is not None and now-stamp<(2 if k=='video' else 3)]
    return result

def probe_router():
    # Ping only a directly configured RFC1918 LAN gateway. Independent of drive.
    samples=deque(maxlen=30)
    previous=None
    while not STOP.is_set():
        try:
            routes=json.loads(subprocess.check_output(['ip','-j','-4','route','show','default'],timeout=2))
            route=min(routes,key=lambda r:r.get('metric',0))
            addr=ipaddress.IPv4Address(route['gateway'])
            dev=route['dev']
            if dev not in ('eth0','wlan0') or not any(addr in ipaddress.ip_network(n) for n in
                    ('10.0.0.0/8','172.16.0.0/12','192.168.0.0/16')):raise ValueError()
            if previous!=(dev,addr):samples.clear()
            previous=(dev,addr)
            rc=subprocess.run(['ping','-n','-I',dev,'-c','1','-W','1',str(addr)],timeout=2,
                              stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL).returncode
            if rc not in (0,1):raise ValueError()
            samples.append(rc)
            alarms.gateway=[dev,str(addr),sum(samples),len(samples)]
        except (ValueError,KeyError,OSError,subprocess.SubprocessError):
            alarms.gateway=None
            samples.clear()
        STOP.wait(2)


REASONS={'operator':'Operator stop','blur':'Window lost focus','hidden':'Page hidden','link':'Telemetry lost or stale',
         'video':'Camera stream lost','command':'Drive request rejected or timed out','lock':'Drive permission lost'}
class Drive:
    def __init__(self):
        self.lock=threading.Lock()
        self.ok_until=0
        self.sonar_only=False
        self.reset()
    def reset(self,reason='Interlock'):
        if getattr(self,'owner',''):alarms.event('DISARM',reason)
        self.override=False
        self.owner=''
        self.seq=0
        self.deadline=0
        self.target=ZERO
        self.actual=ZERO
    def permit(self,ok,sonar_only=False,reason='Drive interlock'):
        with self.lock:
            now=time.monotonic()
            self.expire(now)
            self.sonar_only=sonar_only and not ok
            self.ok_until=now+.45 if ok or self.sonar_only else 0
            if not ok and not (self.sonar_only and self.override):self.reset(reason)
    def info(self):
        with self.lock:
            now=time.monotonic()
            self.expire(now)
            valid=now<self.ok_until and not STOP.is_set()
            return dict(ready=valid and (not self.sonar_only or self.override),
                        can_override=valid and self.sonar_only and not self.owner,
                        override=self.override,armed=bool(self.owner),w=self.actual)
    def expire(self,t):
        if t>=self.ok_until or t>=self.deadline:
            self.reset('Command timeout 350 ms' if self.deadline<=self.ok_until else 'Permission timeout 450 ms')
    def command(self,msg):
        with self.lock:
            now=time.monotonic()
            self.expire(now)
            if msg==['stop'] or (isinstance(msg,list) and len(msg)==2 and msg[0]=='stop' and isinstance(msg[1],str)):
                self.reset(REASONS.get(msg[-1],'Operator stop'))
                return True
            if now>=self.ok_until or STOP.is_set():return False
            if not isinstance(msg,list):return False
            special=len(msg)==7 and msg[-1]=='sonar'
            if special:msg=msg[:-1]
            if len(msg)!=6:return False
            owner,seq,f,s,r,cap=msg
            if not isinstance(owner,str) or len(owner)!=32:return False
            if any(type(x)!=int for x in msg[1:]) or not 5<=cap<=25 or max(map(abs,(f,s,r)))>1:return False
            if seq==0:
                if self.owner or f or s or r:return False
                if special!=self.sonar_only:return False
                self.override=special
                self.owner=owner
                alarms.event('ARM','Manual sonar override' if special else 'Manual')
            elif special or owner!=self.owner or seq<=self.seq:return False
            self.seq=seq
            self.deadline=now+.35
            self.target=calibrated(mix(f,s,r,cap),cap)
            if self.target==ZERO:
                self.actual=ZERO
            return True
    def tick(self):
        with self.lock:
            self.expire(time.monotonic())
            def ramp(a,b):
                if a*b<0:b=0
                step=cfg('decel' if abs(a)>abs(b) else 'accel')
                return a+max(-step,min(step,b-a))
            self.actual=tuple(map(ramp,self.actual,self.target))
            return self.actual
    def run(self,controller,ending):
        last=None
        sent=0
        try:
            while not ending.is_set() and not STOP.is_set():
                w=self.tick()
                now=time.monotonic()
                if w!=last or now-sent>=(.12 if w!=ZERO else 1):
                    controller.set_motor_duty(channels(w))
                    last,sent=w,now
                    update('wheel_cmd',w)
                ending.wait(.025)
        except Exception as e:
            print("Drive disabled",e,flush=True)
            ending.set()
        finally:
            self.permit(False,reason='Service stopping' if STOP.is_set() else 'Motor thread stopped')
            for _ in range(3):
                with suppress(Exception):controller.set_motor_duty(channels(ZERO))
                time.sleep(.03)

drive=Drive()

def board():
    sys.path.insert(0,str(Path.home()/'TurboPi/HiwonderSDK'))
    import ros_robot_controller_sdk as sdk
    controller=LockedBoard(sdk.Board())
    controller.enable_reception()
    lights=Lights(controller)
    ending=threading.Event()
    motor=threading.Thread(target=drive.run,args=(controller,ending),daemon=True)
    motor.start()
    started=time.monotonic()
    checked=health_at=-10
    active=set()
    healthy=False
    stamp=None
    last_read=-1
    try:
        while not STOP.is_set():
            now=time.monotonic()
            t=now-started
            if t-last_read>=.3:
                mv=controller.raw.get_battery()  # SDK receive queue, independent of outgoing writes
                if mv is not None: update('volts',round(mv/1000,3))
                last_read=t
            try:
                if t-health_at>=5:
                    health_at=t
                    healthy=False
                    healthy=subprocess.run(['systemctl','is-active','--quiet','fcs-watchdog.service'],timeout=1).returncode==0
                if t-checked>=.5:
                    checked=t
                    change=wd.LOG.stat().st_mtime_ns if wd.LOG.exists() else 0
                    if change!=stamp:
                        active=wd.previous()
                        stamp=change
                d=current()
                ready=(all(d.get(k) is not None for k in ('volts','range','cpu','temp','power'))
                       and now-data.get('video',(0,None))[0]<2 and data.get('video',(0,None))[1] is not None)
                state=choose(active,t,ready,healthy)
                if d.get('power')=='Low now': state='CRITICAL'
                request=TEST.exists()
                if request: TEST.unlink(missing_ok=True)
                video_ok=now-data.get('video',(0,None))[0]<2 and data.get('video',(0,None))[1] is not None
                issues=faults(d,active,healthy,video_ok,ending.is_set())
                if t>=4:alarms.sync(issues)
                blockers=issues-{'SNS-001'} if drive.override else issues
                drive.permit(*permits(d,active,t,healthy,video_ok,ending.is_set()),
                             reason=', '.join(sorted(blockers)) or 'Drive interlock')
                pt_tick(controller,ready and healthy and state not in ('CRITICAL','STARTING') and
                        d['power'] in ('No dips','Earlier dip') and 7.1<=d['volts']<=8.4)
                missing=d.get('range') is None
                only=bool(healthy and (missing or 'SNS-001' in active)
                          and not active.difference({'SNS-001'})
                          and all(d.get(k) is not None for k in ('volts','cpu','temp','power'))
                          and now-data.get('video',(0,None))[0]<2 and data.get('video',(0,None))[1] is not None)
                lights.display(t,state,MUTE.exists(),request,only,missing)
            except Exception as error:
                print('Indicator error:',error,flush=True)
                drive.permit(False,reason='Controller monitor exception')
                alarms.sync(set(active)|{'MON-002'})
                healthy=False
                STOP.wait(1)
            STOP.wait(.1)
    finally:
        ending.set()
        drive.permit(False,reason='Service stopping' if STOP.is_set() else 'Controller stopped')
        motor.join(timeout=1)
        lights.close()

def system():
    prev=None
    while True:
        a=list(map(int,read('/proc/stat').splitlines()[0].split()[1:9]))
        total,idle=sum(a),sum(a[3:5])
        if prev and total>prev[0]:
            update('cpu',round(100*(1-(idle-prev[1])/(total-prev[0]))))
        prev=total,idle
        m={s.split(':')[0]:int(s.split()[1]) for s in read('/proc/meminfo').splitlines()}
        update('ram',round(100*(1-m['MemAvailable']/m['MemTotal'])))
        try: update('temp',round(int(read('/sys/class/thermal/thermal_zone0/temp'))/1000,1))
        except Exception: pass
        try:
            s=next(s for s in read('/proc/net/wireless').splitlines() if 'wlan0:' in s)
            signal=float(s.split()[3])
            update('wifi',signal if signal<0 else None)
        except Exception: pass
        try:
            f=int(subprocess.check_output(['vcgencmd','get_throttled'],timeout=1,text=True).split('=')[1],16)
            update('power','Low now' if f&1 else 'Earlier dip' if f&65536 else 'No dips')
        except Exception: pass
        time.sleep(1)

def current():
    return {k:v if time.monotonic()-t<3 else None for k,(t,v) in data.copy().items() if k!='video'}

# Display-only instrumentation. No control path depends on these estimates.
from collections import deque
from statistics import median
import csv


LOW_V=7.1
HIGH_V=8.4
PACK_START=time.monotonic()
history_rows=[]

def voltage_log():
    global history_rows
    while True:
        rows=[]
        for path in sorted((Path.home()/'fuckstick/logs').glob('fcs-????-??-??.csv'),reverse=True)[:7]:
            try:
                values=[]
                with path.open(newline='') as src:
                    for rec in csv.DictReader(src):
                        try:v=float(rec['board_raw_v'])
                        except (KeyError,TypeError,ValueError):continue
                        if 5.5<=v<=HIGH_V:values.append(v)
                if values:rows.append([path.stem[4:],min(values),max(values),len(values)])
            except (OSError,csv.Error,UnicodeError):continue
        history_rows=rows
        time.sleep(300)

def endurance(samples):
    # Compare one-minute medians. Withhold data during weak, rising or erratic trends.
    if len(samples)<10 or samples[-1][0]-samples[0][0]<540:return None,'Learning · 10 min minimum'
    slopes=[(a-b)/(tb-ta) for i,(ta,a) in enumerate(samples)
            for tb,b in samples[i+1:] if tb-ta>=180]
    if not slopes:return None,'Learning'
    rate=median(slopes)
    if rate<.00004:return None,'Flat or rising voltage'
    off=median([v+rate*(t-samples[-1][0]) for t,v in samples])
    noise=median([abs(v+rate*(t-samples[-1][0])-off) for t,v in samples])
    if noise>.018 or noise>rate*140 or abs(samples[-1][1]-off)>.045:
        return None,'Variable load'
    remaining=(min(off,samples[-1][1])-LOW_V)/rate
    if not 0<remaining<=6*3600:return None,'Trend uncertain'
    return max(60,round(remaining/60)*60),'Trend to 7.10 V'

class Pack:
    def __init__(self):
        self.buf=deque(maxlen=60)
        self.minutes=deque(maxlen=15)
        self.trace=deque(maxlen=3601)
        self.last=None
        self.last_idle=None
        self.minute_start=None
        self.reserve=False
    def read(self,t,v,moving,armed=False):
        d=dict(seconds=int(t-PACK_START),mah=cfg('mah'),eta=None)
        if v is None or not 5.5<=v<=HIGH_V:
            self.__init__()
            d.update(state='No reading' if v is None else 'Check supply',reason='Outside pack model')
            return d
        if self.last is not None and t-self.last>3:self.__init__()
        self.last=t
        if self.minute_start is None:self.minute_start=t
        self.buf.append(v)
        if not moving:self.last_idle=(t,v)
        elif self.last_idle and t-self.last_idle[0]<=10:
            d['sag']=round(max(0,self.last_idle[1]-v),3)
        avg=sum(list(self.buf)[-10:])/min(10,len(self.buf))
        self.trace.append((t,round(avg,3),v,int(armed)))
        interval=cfg('window')*60
        recent=[z for z in self.trace if t-z[0]<=interval]
        # Keep a low point per time bucket plus the newest sample.
        stride=max(1,(len(recent)+239)//240)
        plot=[]
        for i in range(0,len(recent),stride):
            chunk=recent[i:i+stride]
            stamp,mean,raw,_=min(chunk,key=lambda z:z[2])
            plot.append([round(t-stamp),mean,raw,int(any(z[3] for z in chunk))])
        if plot[-1][0]!=0:plot.append([0,round(avg,3),v,int(armed)])
        if t-self.minute_start>=60:
            if len(self.buf)>=55:self.minutes.append((t,median(self.buf)))
            else:self.minutes.clear()
            self.minute_start=t
        if avg<=cfg('reserve')/100:self.reserve=True
        elif avg>=cfg('reserve')/100+.06:self.reserve=False
        left,reason=endurance(list(self.minutes))
        state='Low' if v<=LOW_V else 'Reserve' if self.reserve else 'Monitoring'
        if v<=LOW_V or avg<=LOW_V:left,reason=None,'At low threshold'
        if v<LOW_V:state='Low'
        d.update(state=state,avg=round(avg,3),trace=plot,
                 span=round(100*max(0,min(1,(avg-LOW_V)/(HIGH_V-LOW_V)))),
                 eta=left,reason=reason)
        return d

def battery_monitor():
    pack=Pack()
    while True:
        d=current()
        update('battery',pack.read(time.monotonic(),d.get('volts'),any(d.get('wheel_cmd') or []),drive.info()['armed']))
        time.sleep(1)

PAGE=r"""<!doctype html>
<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>FCS 01 · Pilot station</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#000;color:#f1f5f7;font:14px Arial,sans-serif;--a:#ffb536;--c:#68e4ff;--g:#75ed9d;--l:#39454d;--m:#a3b3bc}
main{margin:auto;max-width:2200px;padding:10px}
header,section,footer,.row,nav{display:flex;align-items:center;justify-content:space-between;gap:10px}
header{border-bottom:3px solid var(--a);padding:0 0 9px;flex-wrap:wrap}
strong{color:#000;background:var(--a);padding:2px 13px;font:bold italic 27px Arial;letter-spacing:-1px}
h1{font-size:16px;letter-spacing:1px;margin:0;flex:1}
small,section,footer,button,summary,nav,header{font:bold 12px Arial;letter-spacing:.7px;text-transform:uppercase}
time,output,#log,.hud{font:14px Consolas,monospace;font-variant-numeric:tabular-nums}
small,footer{color:var(--m)}b{color:var(--g)}.warn{color:var(--a)}.bad{color:#ff746e}
.grid{display:grid;grid-template-columns:minmax(190px,1fr) minmax(0,3.5fr) minmax(220px,1.15fr);gap:8px;margin:9px 0}
article,details,.panel{border:1px solid var(--l);min-width:0;background:#000}
section,summary{background:#192127;color:#eee;padding:9px;border-bottom:1px solid var(--l)}
section:before{content:'';height:12px;width:3px;background:var(--a)}
section span{flex:1}
button{background:#101619;color:#e8eff3;border:1px solid #52626a;padding:7px 10px;cursor:pointer}
button:hover,button[aria-pressed=true]{color:var(--c);border-color:var(--c)}
button:focus-visible,summary:focus-visible{outline:2px solid white}
.row{padding:12px 10px;border-bottom:1px solid #263138;flex-wrap:wrap}
output{font-size:clamp(16px,1.4vw,24px);font-weight:bold;color:var(--c)}
.gauge{height:5px;flex-basis:100%;background:repeating-linear-gradient(90deg,#253039 0 8px,#000 8px 10px)}
.gauge i{display:block;height:100%;background:var(--c)}
#screen{position:relative;flex:1;min-height:300px;display:grid;place-items:center;overflow:hidden;background:#000}
#camera{display:flex;flex-direction:column;min-width:0;min-height:clamp(470px,calc(100svh - 260px),1100px)}
#frame{position:absolute;width:100%;height:100%;object-fit:contain}
.hud{position:absolute;inset:6%;pointer-events:none;color:#fff;text-shadow:1px 1px 2px #000}
.hud svg{position:absolute;width:100%;height:100%;filter:drop-shadow(1px 1px 1px #000)}
#overlay{position:absolute;bottom:0;left:0;background:#000b;padding:6px;color:var(--c)}
nav{padding:6px;flex-wrap:wrap;border-top:1px solid var(--l)}
#camera:fullscreen{height:100vh;width:100vw;max-height:none}
#distance{padding:16px 10px 8px}
#range{font-size:clamp(30px,3vw,54px);letter-spacing:-2px}
#trace{width:100%;height:135px;display:block;margin:10px 0 4px;background:linear-gradient(#18272c 1px,transparent 1px),linear-gradient(90deg,#18272c 1px,transparent 1px);background-size:10% 25%}
#events{margin-bottom:8px}summary{cursor:pointer}
#log{height:102px;overflow:auto;font-size:13px;line-height:1.8;padding:4px 10px}
#log div{display:grid;grid-template-columns:80px 86px 1fr;border-bottom:1px solid #172025}
#log time{font-size:12px;color:var(--m);align-self:center}
footer{padding:6px 2px;flex-wrap:wrap}#power{font-size:16px}
@media(max-width:900px){.grid{grid-template-columns:1fr 1fr}#camera{grid-row:1;grid-column:1/-1;min-height:0}#screen{aspect-ratio:4/3;min-height:0;flex:auto;width:100%;max-height:70vh}h1{font-size:13px}#camera:fullscreen #screen{max-height:none;flex:1}}
@media(max-width:540px){main{padding:5px}.grid{grid-template-columns:1fr}header h1{min-width:60%}.row{padding:8px}.gauge{display:none}#solar{grid-row:2}#log div{grid-template-columns:70px 65px 1fr}#log{font-size:12px}section,small,button,nav{font-size:11px}}
#pilot{border:1px solid var(--l);margin-top:8px;display:flex;flex-wrap:wrap;align-items:center;gap:12px;padding:9px}
#pilot label{display:flex;align-items:center;gap:7px}
#pilot input{width:96px;accent-color:var(--a)}
#pilot output,#aim{font: bold 14px monospace;color:var(--c)}
#pilot button{border-color:var(--a);color:var(--a)}
#pilot button:disabled{opacity:.55}
#pilot .wheels{display:grid;grid-template-columns:1fr 1fr;gap:4px 14px;min-width:155px}
#pilot .wheels div{display:flex;justify-content:space-between;gap:5px}
#pilot .guide{flex:1;min-width:185px;line-height:1.65}
#travel{padding:7px;font:12px monospace}#travel input{background:black;color:var(--c);border:1px solid var(--l);padding:6px;width:68px}#travel label{display:inline-grid;gap:4px}#travel fieldset{display:flex;flex-wrap:wrap;gap:9px;border:0;margin:0;padding:8px 0}#travel fieldset:disabled{opacity:.55}
#frame{pointer-events:none}
#target{pointer-events:none;position:absolute;width:18px;height:18px;border-radius:100%;border:2px solid var(--a);transform:translate(-50%,-50%);box-shadow:0 0 2px black}
#aim{position:absolute;top:6px;left:6px;background:#000c;padding:5px;pointer-events:none}
#camera{min-height:clamp(460px,calc(100svh - 335px),1100px)}
@media(max-width:900px){#camera{min-height:0}}
#engineering{background:#070c10;color:#fff;border:1px solid #485a68;padding:0;width:min(850px,96vw);max-height:94vh;overflow:auto}
#engineering::backdrop{background:#000c}
#cfgBody{padding:14px}.cfgGrid{display:grid;grid-template-columns:1fr 1fr;gap:12px}
.cfgGrid fieldset{min-width:0;margin:0;border:1px solid var(--l);padding:14px}
.cfgGrid legend{color:var(--a);text-transform:uppercase;font-size:12px;font-weight:bold}
.cfgGrid p{line-height:1.5;color:#afc2cb;margin:8px 0;font-size:13px}
.cfgRows{display:grid;grid-template-columns:1fr 1fr;gap:10px}
.cfgRows label{display:grid;gap:5px;color:#c0d2de;font-size:13px}
.cfgRows input,.cfgRows select{width:100%;min-width:0;padding:7px;font:bold 16px monospace;color:var(--c);background:black;border:1px solid #405560}
#engineering table{width:100%;text-align:left;font:13px monospace}
#cfgMsg{margin:14px 0;color:var(--c)}#applyCfg{background:var(--a);color:black}
@media(max-width:650px){.cfgGrid{grid-template-columns:1fr}}
[hidden]{display:none!important}
body{--c:#70e3ff;--l:#30414c;--m:#adbfcb;--g:#76e6af}
main{padding:8px 10px;display:flex;flex-direction:column;gap:7px;min-height:100svh}
header{border:0;padding:0;gap:12px}
strong{font-size:23px;color:#07121b;background:var(--c);padding:5px 12px;clip-path:polygon(0 0,100% 0,88% 100%,0 100%)}
h1{font-size:14px;letter-spacing:1.5px}
#tabs{display:flex;gap:3px;flex-wrap:wrap}
#tabs button{background:#101920;color:#b6c7d1;padding:10px 15px;border:0;border-bottom:2px solid #32424c}
#tabs button[aria-pressed=true]{color:var(--c);background:#112734;border-color:var(--c)}
button:disabled{opacity:.53;cursor:default}
#pilot{margin:0;background:#0d151c;padding:6px 9px;gap:14px}
#pilot button{padding:9px 16px}
#sim{min-width:102px}
#pilot .guide{text-align:right}
#pilot input{accent-color:var(--c)}
.grid{flex:1;margin:0;gap:7px;grid-template-columns:clamp(214px,20vw,350px) minmax(0,1fr) clamp(216px,20vw,350px)}
article{background:#060b10}
#camera{min-height:0}
#screen{min-height:180px}
section,summary{background:linear-gradient(90deg,#1a2a36,#131d26);padding:8px 10px;color:#e3eef4}
section:before{background:var(--c);width:2px}
.row{padding:clamp(5px,1vh,14px) 11px;gap:6px}
.row output,#power{font-size:clamp(14px,1.23vw,19px)}
#distance{padding:8px 10px 0}
#trace{height:clamp(52px,11vh,190px)}
#leftBank,#solar{display:flex;flex-direction:column}
#chassis{display:grid;place-items:center;flex:1;min-height:135px;position:relative;background:radial-gradient(ellipse,#102432,transparent 72%);overflow:hidden}
#chassis svg{height:98%;width:96%;position:absolute}
.wheels{display:grid;grid-template-columns:1fr 1fr;width:100%;height:100%;align-items:center;padding:16% 5% 3%;position:absolute}
.wheels div:nth-child(even){text-align:right}
.wheels output{display:block;font-size:clamp(14px,1.25vw,20px);margin-top:4px}
#orient{padding:7px;text-align:center;color:var(--c);font:12px monospace}
#solar #stats{flex:1;display:flex;flex-direction:column}
#stats .row{flex:1}
#route{display:none}
#strip{display:flex;align-items:center;gap:14px;background:#0c151c;border:1px solid var(--l);padding:5px 9px;position:sticky;bottom:0;z-index:3;font:13px monospace}
#strip button{background:#17242e;border-color:#405766}
#alarmLine{flex:1;overflow:hidden;white-space:nowrap;text-overflow:ellipsis}
#transport{font:12px monospace;color:var(--c)}
#networkPane,#powerPane,#alertsPane{flex:1;min-height:0;overflow:auto}
#networkPane details,#alertsPane details,#powerPane details{margin-bottom:8px}
#networkPane details>div,#alertsPane details>div{padding:14px;line-height:1.8}
#networkPane #log{height:30vh}
#powerPane svg{height:clamp(130px,30vh,380px)!important}
#camera nav{padding:5px 8px}
#camera nav small{font-size:11px}
#savedInfo{display:none}
#camera:fullscreen #savedInfo{display:none}
@media(min-width:901px) and (min-height:650px){
 main{height:100svh;min-height:650px}
 .grid{min-height:0;grid-template-rows:minmax(0,1fr)}
 #leftBank,#solar{overflow:auto}
}
@media(max-height:790px){
 .row{padding:5px 9px}section{padding:6px 8px}#trace{height:8vh}
 #distance{padding-top:4px}#range{font-size:28px}
}
@media(max-width:1180px){h1{display:none}#tabs button{padding:9px}#pilot .guide{font-size:10px}}
@media(max-width:900px){
 .grid{grid-template-columns:1fr 1fr}#chassis{min-height:230px}
 #camera #screen{flex:auto;min-height:0}
 #pilot{position:sticky;top:0;z-index:4;gap:6px}
 #tabs{order:3;width:100%}#tabs button{flex:auto}
 #strip{gap:6px;flex-wrap:wrap}#transport{font-size:10px}
 #alarmLine{min-width:100px}#pilot .guide{display:none}
}
@media(max-width:540px){
 main{padding:4px}.grid{grid-template-columns:1fr}
 #pilot button{padding:8px}#pilot label{width:100%}#pilot input{flex:1}
 #tabs button{font-size:10px;padding:8px 5px}
 #camera nav small{font-size:9px}#transport{width:100%}
 #clock{margin-left:auto}#solar{grid-row:3}
}
#fsAlarm{display:none}
#camera:fullscreen #fsAlarm{display:flex;align-items:center;justify-content:space-between;padding:6px;background:#101920}
#fsStop{background:#861f1c;color:white}
#transport{max-width:48%;overflow-wrap:anywhere}
@media(max-width:900px){#transport{max-width:100%}}
#helpRows>div{display:flex;gap:6px;align-items:center;flex-wrap:wrap;padding:2px 0}
#helpRows span{flex:1;min-width:180px}#helpRows button{padding:6px;font-size:11px}
#strip #assistGo,#camera #assistFull{border-color:#ffb536;background:#382506;color:#ffca64}
#camera:not(:fullscreen) #assistFull{display:none}
#strip #assistGo[data-new="yes"],#camera #assistFull[data-new="yes"]{background:#ffb536;color:#090805}
#helpBox{flex-shrink:0}
@media(max-width:650px){#strip #assistGo{font-size:10px;padding:6px}#strip #transport{display:none}}
</style>
<dialog id="engineering" aria-labelledby="cfgTitle">
<form id="cfgForm">
<section><span id="cfgTitle">Engineering / Configuration & calibration</span><button type="button" id="closeCfg">Close</button></section>
<div id="cfgBody">
<div class="cfgGrid">
<fieldset><legend>Camera travel · µs from center</legend>
<div class="cfgRows" id="cLimits"></div>
<p id="pulses"></p>
<button type="button" id="importLimits">Load browser limits</button>
<p>Check clearance before increasing travel. Saving settings never moves the camera.</p></fieldset>
<fieldset><legend>Video &amp; control</legend><div class="cfgRows" id="cControl"></div>
<p>Throttle sets the starting slider value. The hard limit stays at 25%. Keyboard and camera commands are locked while this page is open.</p></fieldset>
<fieldset><legend>Energy &amp; history</legend><div class="cfgRows" id="cEnergy"></div>
<p>Capacity is the pack label. Endurance uses voltage trend. The reserve alert is visual. The 7.10 V lower drive limit stays fixed.</p></fieldset>
<fieldset><legend>Commissioned channels</legend>
<table><tr><th>Port</th><th>Wheel</th><th>Forward</th></tr><tr><td>M1</td><td>Front right</td><td>+</td></tr><tr><td>M2</td><td>Rear right</td><td>+</td></tr><tr><td>M3</td><td>Rear left</td><td>−</td></tr><tr><td>M4</td><td>Front left</td><td>−</td></tr></table>
<p>Tilt 1 · 1535 µs · positive up<br>Pan 2 · 1500 µs · positive left<br>Command timeout · 350 ms</p></fieldset>
</div>
<fieldset style="border:1px solid #39454d;margin:12px 0;padding:12px">
<legend style="color:#ffb536">DRIVE CALIBRATION</legend>
<div class="cfgRows" id="cDrive"></div>
<p style="color:#afc2cb;line-height:1.5">100% is neutral. Trim applies in both directions and stops at the pilot limit (25% maximum). At full duty, reduce the faster wheels to balance them.</p>
<p style="color:#afc2cb">Ramp values are duty points per 25 ms tick. Higher values change speed faster. Deceleration applies to speed changes and reversals. Releasing all drive keys still commands zero immediately.</p>
<button type="button" id="resetDrive">Reset drive only</button></fieldset>
<div id="cfgMsg" role="status"></div>
<footer><button type="button" id="defaults">Stage defaults</button><button type="button" id="revert">Discard edits</button><button id="applyCfg">Save to Pi</button></footer>
</div></form></dialog>
<main><header><strong>FCS</strong><h1>FUCKSTICK &nbsp; / &nbsp; 01</h1>
<div id="tabs"><button id="pilotTab" aria-pressed="true">Pilot</button><button id="alertsTab">Alarms</button><button id="powerTab">Power</button><button id="networkTab">Network</button><button id="editCfg" disabled>Engineering</button></div>
<b id="link">Connecting</b><time id="clock"></time></header>
<div id="linkFault" role="status" hidden style="padding:10px;color:#ffb548;background:#302207"></div>
<div id="sonarPanel" hidden style="padding:10px;background:#302207;color:#ffbd48;border:1px solid #b58532">
<b id="overrideNotice" role="status">SONAR UNAVAILABLE</b>
<label id="acceptLabel"><input type="checkbox" id="ackSonar" autocomplete="off"> I have direct sight of the robot and a clear path.</label>
<button id="overrideArm" type="button" disabled>Arm without sonar</button>
</div>
<div id="pilot">
<button type="button" id="arm" disabled>Arm drive</button>
<button id="stopAll" style="background:#861f1c;color:white;border-color:#ff8071">STOP</button><b id="sim" class="warn">DISARMED</b>
<label><small>Limit</small><input type="range" id="limit" min="5" max="25" value="25" step="5"><output id="percent">25%</output></label>
<small class="guide">WASD move · Q/E yaw · Arrows aim · C center · Space stop &amp; disarm</small>
</div><aside id="helpBox" hidden style="background:#1a1409;border-left:3px solid #ffb536;padding:6px 10px;max-height:18vh;overflow:auto">
<small class="warn">Roommate &nbsp; / &nbsp; <span id="helpTitle"></span></small><div id="helpRows"></div><small id="helpResult"></small></aside>
<div class="grid" id="pilotPane">
<article id="leftBank"><section><span>Wheel commands</span> M1–4</section>
<div id="chassis">
<svg viewBox="0 0 230 240" fill="none" aria-label="Top view of commanded wheel duty and pan target">
<defs><pattern id="tyre" width="8" height="8" patternUnits="userSpaceOnUse" patternTransform="rotate(35)"><rect width="8" height="8" fill="#192935"/><path d="M0 0H8" stroke="#7892a0" stroke-width="3"/></pattern></defs>
<g stroke="#305368"><circle cx="115" cy="127" r="94" stroke-dasharray="1 6"/><circle cx="115" cy="127" r="75"/><path d="M115 8V233M10 127H220" stroke-dasharray="3 5"/></g>
<g id="beam" stroke="#55ccea" fill="#113643"><path d="M115 83L75 22Q115 -1 155 22Z"/><path d="M87 41Q115 24 143 41M98 58Q115 47 132 58" fill="none"/></g>
<g stroke="#7894a4" stroke-width="1.6"><path d="M78 81L92 64H138L152 81V202L140 215H90L78 202Z" fill="#142530"/>
<rect x="85" y="99" width="60" height="92" rx="6" fill="#071116"/>
<path d="M88 107H142M88 182H142M98 205H132"/>
<g fill="url(#tyre)">
<rect id="tfl" x="57" y="81" width="18" height="47" rx="6"/><rect id="tfr" x="155" y="81" width="18" height="47" rx="6"/>
<rect id="trl" x="57" y="158" width="18" height="47" rx="6"/><rect id="trr" x="155" y="158" width="18" height="47" rx="6"/></g></g>
<path d="M115 122L100 153L115 147L130 153Z" fill="#70e3ff"/>
<g id="panNeedle" stroke="#ffb536"><circle cx="115" cy="82" r="13" fill="#0b161e"/><path d="M115 82V45M110 52L115 45L120 52" stroke-width="3"/></g>
</svg>
<div class="wheels"><div><small>FL</small><output id="fl">0%</output></div><div><small>FR</small><output id="fr">0%</output></div><div><small>RL</small><output id="rl">0%</output></div><div><small>RR</small><output id="rr">0%</output></div></div>

</div><div id="orient">CAMERA LOCKED</div>
<section><span>Power monitor</span></section>
<div class="row"><small>Board raw</small><output id="volts">—</output></div>
<div class="row"><small>Undervoltage</small><b id="power">—</b></div>
<div class="row"><small>10 s average</small><output id="packAvg">—</output></div>
<div class="row"><small>Voltage span</small><output id="spanV">—</output><div class="gauge"><i id="spanFill" style="width:0"></i></div></div>
<div class="row"><small>To 7.10 V · est.</small><output id="eta">—</output><small id="reason"></small></div>
</article>
<article id="camera"><div id="fsAlarm"><b id="fsLine"></b><button id="fsStop">STOP</button></div><button hidden id="assistFull"></button><section><span>CAM 01 &nbsp; / &nbsp; Forward</span><b id="cam">Standby</b></section>
<div id="screen"><small id="msg">Waiting for camera</small><img hidden id="frame" alt=""><div hidden id="target"></div><span id="aim">SIM · PAN 0° / TILT 0°</span>
<div id="hud" class="hud" hidden>
<svg viewBox="0 0 600 450" preserveAspectRatio="xMidYMid meet" fill="none" stroke="#fff" stroke-width="1.5">
<path d="M0 30V1H30 M570 1H599V30 M0 420V449H30 M570 449H599V420 M259 225H290 M310 225H341 M300 200V216 M300 234V250"/>
<circle cx="300" cy="225" r="3" stroke="#ffb536"/></svg>
<div id="overlay"></div></div></div>
<nav><button id="drivePT" disabled>Enable + center</button><button id="homePT" disabled>Center</button><small>Arrows aim · C center</small></nav>
<small id="savedInfo" style="padding:8px">Settings · commissioning defaults</small>
<nav><small>640 × 480 &nbsp; <span id="fps">— FPS</span></small><div><button id="toggle" aria-pressed="true">HUD</button> <button id="full">Full screen</button></div></nav></article>
<article id="solar"><section><span>Forward sonar</span><b id="sonar">Waiting</b></section>
<div id="distance"><output id="range">—</output> <small id="inches"></small>
<svg id="trace" viewBox="0 0 300 130" preserveAspectRatio="none" role="img" aria-label="Forward sonar distance over the past 30 seconds">
<path id="line" stroke="#68e4ff" fill="none" stroke-width="2" vector-effect="non-scaling-stroke"/></svg>
<div class="row" style="padding:6px 0 10px;border:0"><small>−30 s</small><small id="scale">0–2 m</small><small>Now</small></div></div>
<section><span>Vehicle systems</span>PI 5</section>
<div id="stats"></div>
<section><span>Station link</span></section>
<div class="row"><small>Telemetry RTT</small><output id="rtt">—</output></div>
<div class="row"><small>Controller</small><b id="uart">Waiting</b></div>
<div class="row"><small>Drive</small><span id="driveState" class="warn">LOCKED</span></div>
<div class="row"><small>Pan / tilt</small><span id="modePT" class="warn">LOCKED</span></div></article></div>
<div hidden id="alertsPane"><details open id="alarmDesk"><summary>Alarm management &nbsp; / &nbsp; <b id="faultCount">Waiting for data</b></summary>
<div style="padding:10px 14px;font:13px/1.65 monospace">
<div class="warn" id="firstOut"></div><div id="lastTrip"></div>
<div id="annunciator"></div><div role="status" id="ackState"></div>
<div id="writeAlert" class="bad"></div>
<details open><summary>Alarm &amp; drive history · Latest 30 · UTC</summary>
<div id="alarmsPast" style="max-height:260px;overflow:auto;white-space:pre-wrap"></div></details>
</div></details>
</div><div hidden id="powerPane"><details open id="energy"><summary>Battery trend &nbsp; / &nbsp; 2S &nbsp; <span id="cap"></span> &nbsp; · &nbsp; <b id="battery">Waiting</b></summary>
<div class="row"><small>Session <output id="elapsed">—</output></small><small>Recent sag <output id="sag">—</output></small><small>Reserve alert <output id="reserveV">7.30 V</output></small><small>Low <output>7.10 V</output></small></div>
<div style="padding:8px 14px"><small><b style="color:#68e4ff">10 s average</b> · White: sampled lows · Green: armed · <span id="latestPlot"></span></small>
<div style="display:grid;grid-template-columns:47px 1fr"><div style="display:flex;flex-direction:column;justify-content:space-between;font:12px monospace;color:#bccad0"><span>8.40 V</span><span>7.75 V</span><span>7.10 V</span></div><svg style="width:100%;height:115px;display:block" viewBox="0 0 600 100" preserveAspectRatio="none" role="img" aria-label="Pack voltage over time, orange reserve line and red line at 7.1 V">
<path stroke="#344049" d="M0 3H600M0 30H600M0 58H600M150 0V100M300 0V100M450 0V100"/>
<path id="armedBand" stroke="#75ed9d" stroke-width="4"/><path id="rawPlot" stroke="#acb8c1" fill="none" vector-effect="non-scaling-stroke"/><path id="reserveLine" stroke="#ffb536" stroke-dasharray="5 4" d="M0 80H600"/><path stroke="#ee5048" d="M0 94H600"/>
<path id="packpath" stroke="#68e4ff" fill="none" vector-effect="non-scaling-stroke" stroke-width="2"/></svg></div>
<div class="row" style="padding:4px 0"><small id="chartWindow">−15 min</small><small id="halfWindow">−7.5 min</small><small>Now</small></div>
<p style="color:#bccad0;margin:6px 0">Voltage span shows the margin between 7.10 and 8.40 V. It cannot measure charge or individual cells. Endurance assumes the recent voltage trend continues.</p></div></details>
<details><summary>Voltage history · last seven log files · UTC</summary><div id="history" style="white-space:pre-wrap;padding:12px;font:13px/1.8 monospace">Loading…</div></details>
</div><div hidden id="networkPane"><section id="routeInfo"></section><details open><summary>Sensor health &amp; link quality</summary>
<div id="sensorAge" style="display:flex;gap:12px;flex-wrap:wrap;padding:10px 0"></div>
<div id="pollQuality"></div><div id="pingQuality"></div>
<small>Age since last valid Pi sample. Router probes can be blocked. Browser statistics reset on reload.</small></details>
<details open id="events"><summary>Session events &nbsp; / &nbsp; UTC</summary><div id="log"></div></details>
</div><div id="strip"><button id="alarmGo">Alarms</button><button hidden id="assistGo">Assist</button><b id="alarmLine">Waiting for data</b><span id="transport"></span><small>FCS &nbsp; 0.16.1 &nbsp;</small></div></main>
<script>
const el=id=>document.getElementById(id),prev={},points=[];
const fields={cpu:['CPU load','%'],temp:['CPU temp',' °C'],ram:['RAM used','%'],wifi:['Wi-Fi',' dBm']};
for(const [k,[label]] of Object.entries(fields))el('stats').insertAdjacentHTML('beforeend','<div class="row"><small>'+label+'</small><output id="'+k+'">—</output>'+(['cpu','ram'].includes(k)?'<div class="gauge"><i id="'+k+'Bar" style="width:0"></i></div>':'')+'</div>');
const utc=()=>new Date().toISOString().slice(11,19);
function status(id,s,tone=''){
 if(prev[id]===s)return;
 prev[id]=s;el(id).textContent=s;el(id).className=tone;
 const row=document.createElement('div');
 for(const [tag,str] of [['time',utc()],['span',id.toUpperCase()],['b',s]]){
 const part=document.createElement(tag);part.textContent=str;if(tag==='b')part.className=tone;row.append(part)}
 const log=el('log');log.prepend(row);if(log.childElementCount>100)log.lastChild.remove()
}
function duration(n){
 if(n==null)return '—';
 return [Math.floor(n/3600),Math.floor(n/60)%60,n%60].map(i=>String(i).padStart(2,'0')).join(':')
}
function renderBattery(d){
 const b=d.battery||{},state=b.state||'No reading';
 status('battery',state,state==='Low'?'bad':state==='Monitoring'?'':'warn');
 const voltage=v=>v==null?'—':v.toFixed(3)+' V';
 el('cap').textContent=b.mah?b.mah+' mAh':'';
 el('packAvg').textContent=voltage(b.avg);
 el('sag').textContent=voltage(b.sag);
 el('elapsed').textContent=duration(b.seconds);
 el('spanV').textContent=b.span==null?'—':b.span+'%';
 el('spanFill').style.width=(b.span??0)+'%';
 el('spanFill').style.background=state==='Monitoring'?'var(--c)':state==='Low'?'#ff746e':'var(--a)';
 el('eta').textContent=b.eta==null?'—':'~'+duration(b.eta);
 el('reason').textContent=b.reason||'No telemetry';
 const path=(b.trace||[]).map(([age,v],i)=>(i?'L':'M')+Math.max(0,600-age*10/limits.window)+' '+Math.min(99,3+(8.4-v)*70)).join(' ');
 el('packpath').setAttribute('d',path);
 el('latestPlot').textContent=voltage(d.volts);
 const xAt=age=>Math.max(0,600-age*10/limits.window);
 el('rawPlot').setAttribute('d',(b.trace||[]).map(([age,avg,v],i)=>(i?'L':'M')+xAt(age)+' '+Math.min(99,3+(8.4-v)*70)).join(' '));
 el('armedBand').setAttribute('d',(b.trace||[]).map(([age,avg,v,on],i)=>on?'M'+xAt(age)+' 98H'+Math.min(600,i+1<b.trace.length?xAt(b.trace[i+1][0]):600):'').join(' '));
 el('history').textContent=(d.packLogs||[]).map(([date,low,high,count])=>date+'    '+voltage(low)+' – '+voltage(high)+'    '+count+' samples').join('\n')||'No pack readings in recent logs.';
}
let station='pilot';
el('fsStop').onclick=()=>el('stopAll').click();
function switchView(key){
 if(dialog.open||key===station)return;
 disarm();lockPT();station=key;
 for(const name of ['pilot','alerts','power','network']){
  el(name+'Pane').hidden=name!==key;
  el(name+'Tab').setAttribute('aria-pressed',String(name===key))
 }
 el('arm').hidden=el('drivePT').hidden=key!=='pilot';
 labels();window.scrollTo(0,0)
}
for(const name of ['pilot','alerts','power','network'])el(name+'Tab').onclick=()=>switchView(name);
el('alarmGo').onclick=()=>switchView(station==='alerts'?'pilot':'alerts');
let assistKey='';
async function focusAssist(){
 if(document.fullscreenElement)await document.exitFullscreen();
 el('helpBox').scrollIntoView({block:'nearest'});
}
el('assistGo').onclick=el('assistFull').onclick=focusAssist;
function showAssist(items){
 const box=el('helpBox'),rows=el('helpRows');
 const count=items?.length||0;
 const fresh=items?.filter(a=>a.state==='requested').length||0;
 const label='Assist '+count+(fresh?' · '+fresh+' new':' · seen');
 for(const id of ['assistGo','assistFull']){
  const btn=el(id);
  btn.hidden=!count;
  btn.setAttribute('data-new',fresh?'yes':'no');
  btn.textContent=label;
 }
 if(count){
  const text=items.map(x=>x.key+' · '+x.state).join(' / ');
  el('assistFull').textContent=label+' · '+text+' · Exit to review';
  el('assistGo').title=text;
 }
 box.hidden=!count;
 if(box.hidden){assistKey='';return}
 const key=items.map(x=>x.id).join();
 if(key===assistKey)return;
 assistKey=key;rows.textContent='';el('helpResult').textContent='';
 el('helpTitle').textContent=items.some(x=>x.state==='requested')?'Assist requested':'Assist status';
 for(const x of items){
  const row=document.createElement('div'),msg=document.createElement('span');
  msg.textContent=x.message+' · '+({ack:'Acknowledged',standby:'Standing by',requested:'Requested'})[x.state]+' · #'+x.count;
  row.append(msg);
  for(const [action,label] of [['ack','Acknowledge'],['standby','Stand by 5 min'],['resolved','Resolved']]){
   if(x.state===action)continue;
   const btn=document.createElement('button');btn.textContent=label;
   btn.onclick=async()=>{
    btn.disabled=true;
    try{
     const r=await fetch('/settings',{method:'POST',headers:{'X-FCS':'__FCS_TOKEN__','Content-Type':'application/json'},body:JSON.stringify({assist:x.id,action}),signal:AbortSignal.timeout(2500)});
     if(!r.ok)throw Error()
    }catch{el('helpResult').textContent='Update unconfirmed. Check the active request.';btn.disabled=false}
   };
   row.append(btn)
  }
  rows.append(row)
 }
}
function mimic(d,delay){
 showAssist(d.assists);
 const a=d.alarms,items=a?.active||[];
 const issue=items.find(x=>x.level==='CRITICAL')||items.find(x=>!x.ack)||items[0];
 el('alarmLine').textContent=!a?'TELEMETRY OFFLINE':issue?issue.code+' · '+issue.label+(issue.ack?' · ACK':''):'No active alarms';
 el('alarmLine').className=!a||issue?.level==='CRITICAL'?'bad':issue?'warn':'';
 el('fsLine').textContent=el('alarmLine').textContent;el('fsLine').className=el('alarmLine').className;
 el('alarmGo').textContent=a?'Alarms '+items.length+' / '+items.filter(x=>!x.ack).length+' new':'Alarms —';
 el('transport').textContent=delay==null?'OFFLINE':d.fcsNetwork?'HTTPS · '+d.fcsNetwork:'LOCAL · 5080';
 el('routeInfo').textContent=el('transport').textContent;
 el('beam').style.opacity=d.range==null?'.12':'1';
 wheelIds.forEach((id,i)=>{
  const v=d.wheel_cmd?.[i]||0;
  el('t'+id).style.fill=v>0?'#54d6ef':v<0?'#ffb536':'url(#tyre)'
 })
}
function render(d,delay){
 mimic(d,delay);
 cfgSync(d);renderBattery(d);
 canOverride=!!d.drive?.can_override && delay!=null;
 reportedOverride=!!d.drive?.override;
 readyDrive=!!d.drive?.ready || (manualOverride && canOverride);
 if((armed||pending)&&!readyDrive)disarm('lock');
 el('driveState').textContent=d.drive?.armed?'ARMED':readyDrive?'READY':'LOCKED';
 wheelIds.forEach((id,i)=>el(id).textContent=d.wheel_cmd?d.wheel_cmd[i]+'%':'—');
 if(delay==null || d.volts==null || d.power==='Low now') {
   lastGood=-Infinity;disarm('link')
 } else {lastGood=performance.now();el('arm').disabled=false}
 allowed=!!d.pt_ready && !img.hidden;
 if(!allowed&&live)lockPT();
 labels();
 const n=d.range,now=performance.now();
 status('link',delay==null?'Offline':'Connected',delay==null?'bad':'');
 status('uart',d.volts==null?'No data':'Receiving',d.volts==null?'warn':'');
 status('power',d.power??'Unknown',d.power==='No dips'?'':d.power==='Low now'?'bad':'warn');
 status('sonar',n==null?'No data':'Online',n==null?'warn':'');
 for(const [k,[label,u]] of Object.entries(fields))el(k).textContent=d[k]==null?'—':d[k]+u;
 for(const k of ['cpu','ram'])el(k+'Bar').style.width=(d[k]??0)+'%';
 el('volts').textContent=d.volts==null?'—':d.volts.toFixed(3)+' V';
 el('rtt').textContent=delay==null?'—':Math.round(delay)+' ms';
 el('range').textContent=n==null?'—':(n/10).toFixed(1)+' cm';
 el('inches').textContent=n==null?'':(n/25.4).toFixed(1)+' in';
 el('overlay').textContent='FWD  '+el('range').textContent;
 points.push([now,n]);while(points.length && points[0][0]<now-30000)points.shift();
 const max=Math.max(2,Math.ceil(Math.max(...points.map(p=>p[1]??0))/1000));
 el('scale').textContent='0–'+max+' m';
 let path='',last=-Infinity;
 for(const [t,v] of points){if(v==null){last=-Infinity;continue}
 path+=(t-last>1200?'M':'L')+(300-(now-t)/100)+' '+(128-v*126/(max*1000))+' ';last=t}
 el('line').setAttribute('d',path)
}
let alarmKey='',pollWindow=[];
async function acknowledge(uid){
 try{
  const r=await fetch('/settings',{method:'POST',headers:{'X-FCS':'__FCS_TOKEN__','Content-Type':'application/json'},body:JSON.stringify({ack:uid}),signal:AbortSignal.timeout(2500)});
  el('ackState').textContent=r.ok?'Acknowledged · Interlocks unchanged':r.status===409?'Alarm changed · Check active list':'Acknowledgment failed'
 }catch{el('ackState').textContent='Acknowledgment unconfirmed'}
}
function displayAlarms(d,ms){
 pollWindow.push(ms);if(pollWindow.length>60)pollWindow.shift();
 const sorted=pollWindow.filter(x=>x!=null).sort((a,b)=>a-b);
 const p95=sorted.length?Math.round(sorted[Math.ceil(sorted.length*.95)-1])+' ms':'—';
 el('pollQuality').textContent='Browser · RTT p95 '+p95+' · Missed polls '+(pollWindow.length-sorted.length)+' / '+pollWindow.length;
 const a=d?.alarms;
 if(!a){
  el('faultCount').textContent='STALE · last known alarms';
  el('faultCount').className='bad';el('sensorAge').textContent='No live data';
  el('pingQuality').textContent='Router · —';el('annunciator').hidden=true;alarmKey='';return
 }
 const list=a.active,n=list.filter(x=>!x.ack).length;
 el('faultCount').textContent=list.length+' active · '+n+' unacknowledged';
 el('faultCount').className=list.some(x=>x.level==='CRITICAL')?'bad':list.length?'warn':'';
 el('firstOut').textContent=a.first.length?'FIRST OUT · '+a.first.join(' + '):'';
 el('lastTrip').textContent=a.last?'Last disarm · UTC '+a.last:'No disarms logged';
 el('writeAlert').textContent=a.failed?'History save failed · RAM only':'';
 const key=JSON.stringify(list);
 const box=el('annunciator');box.hidden=false;
 if(key!==alarmKey){
  alarmKey=key;box.textContent='';el('ackState').textContent='';
  for(const x of list){
   const row=document.createElement('div');row.className='row';
   const label=document.createElement('span');label.className=x.level==='CRITICAL'?'bad':'warn';
   label.textContent=x.since+' UTC · '+x.level+' · '+x.code+' · '+x.label;
   const btn=document.createElement('button');btn.textContent=x.ack?'ACKED':'ACK';btn.disabled=x.ack;
   btn.onclick=()=>acknowledge(x.id);row.append(label,btn);box.append(row)
  }
 }
 el('alarmsPast').textContent=a.events.join('\n');
 const sensors=el('sensorAge');sensors.textContent='';
 for(const [k,[age,ok]] of Object.entries(d.ages||{})){
  const tag=document.createElement('span');tag.className=ok?'':'warn';
  tag.textContent=({range:'Sonar',video:'Camera',volts:'Board',power:'Supply',wifi:'Wi-Fi',cpu:'CPU',temp:'Temp'})[k]+(ok?' OK ':' MISSING ')+(age==null?'—':age.toFixed(1)+' s');
  sensors.append(tag)
 }
 const g=a.gateway;
 el('pingQuality').textContent=g?'Router · '+g[0]+' / '+g[1]+' · ICMP loss '+Math.round(100*g[2]/g[3])+'% ('+g[2]+'/'+g[3]+')':'Router · No probe data'
}
let lastWifi='';
async function poll(){
 const t=performance.now();
 let failure='Network unreachable';
 try{
  const res=await fetch('/data',{cache:'no-store',signal:AbortSignal.timeout(1800)});
  if(!res.ok){failure='HTTP '+res.status;throw Error()}
  failure='Invalid telemetry';
  const d=await res.json();
  displayAlarms(d,performance.now()-t);
  const addr=(d.fcsNetwork||'').match(/(?:WI-FI|FIELD AP) *[/] *([0-9.]+)/);
  if(d.fcsNetwork)lastWifi=addr?'https://'+addr[1]+':8443':'No Wi-Fi IP reported';
  failure='Dashboard render error';
  render(d,performance.now()-t);
  el('linkFault').hidden=true
 }catch(e){
  displayAlarms(null,null);
  if(e.name==='TimeoutError')failure='Timeout after 1.8 s';
  disarm('link');lockPT();
  try{render({},null)}catch(err){console.error(err)}
  el('linkFault').textContent='OFFLINE · /data · '+failure+(lastWifi?' · Last Wi-Fi report · '+lastWifi:'');
  el('linkFault').hidden=false
 }finally{setTimeout(poll,400)}
}
let show=true,count=0,start=performance.now(),url;
const img=el('frame');
function overlay(){el('hud').hidden=!show||img.hidden}
el('toggle').onclick=()=>{show=!show;overlay();el('toggle').setAttribute('aria-pressed',String(show))};
if(!document.fullscreenEnabled)el('full').hidden=true;
el('full').onclick=()=>document.fullscreenElement?document.exitFullscreen():el('camera').requestFullscreen();
document.onfullscreenchange=()=>el('full').textContent=document.fullscreenElement?'Exit full screen':'Full screen';
async function next(){
 let ok=false;
 try{
 const r=await fetch('/frame',{signal:AbortSignal.timeout(2000)});if(!r.ok)throw Error();
 const old=url;url=URL.createObjectURL(await r.blob());img.src=url;if(old)URL.revokeObjectURL(old);
 await img.decode();ok=true;count++;
 }catch{}
 if(!ok&&armed)disarm('video');img.hidden=!ok;el('msg').hidden=ok;overlay();status('cam',ok?'Live':'No video',ok?'':'warn');
 setTimeout(next,ok?75:1200)
}
function tick(){const now=performance.now();el('clock').textContent=utc()+' UTC';
 el('fps').textContent=Math.round(count*1000/Math.max(1,now-start))+' FPS';count=0;start=now}
const keys=new Set(),view=el('screen'),wheelIds=['fl','fr','rl','rr'];
let manualOverride=false,canOverride=false,reportedOverride=false;
let armed=false,lastGood=-Infinity,owner='',seq=0,pending=false,readyDrive=false;
const clamp=(v,n)=>Math.max(-n,Math.min(n,v));
function paint(){if(!live)el('aim').textContent='CAMERA LOCKED'}
async function postDrive(payload){
 const r=await fetch('/drive',{method:'POST',headers:{'X-FCS':'__FCS_TOKEN__','Content-Type':'application/json'},body:JSON.stringify(payload),keepalive:true,signal:AbortSignal.timeout(300)});
 if(!r.ok)throw Error('Drive rejected')
}
function disarm(reason='operator'){
 if(typeof reason!=='string')reason=reason?.type==='blur'?'blur':'hidden';
 const notify=!!owner;
 if(manualOverride)readyDrive=false;
 manualOverride=false;el('ackSonar').checked=false;
 owner='';keys.clear();armed=false;pending=false;
 if(notify)postDrive(reason==='operator'?['stop']:['stop',reason]).catch(()=>{});
 el('arm').textContent='Arm drive';el('sim').textContent='DISARMED';labels()
}
function safeLink(){return station==='pilot'&&readyDrive&&performance.now()-lastGood<1200&&!img.hidden&&!document.hidden}
function axes(){
 const axis=(a,b)=>Number(keys.has('Key'+a))-Number(keys.has('Key'+b));
 return [axis('W','S'),axis('D','A'),axis('E','Q')]
}
async function pulse(){
 if(!armed)return;
 if(!safeLink())return disarm(img.hidden?'video':'link');
 const session=owner;
 try{await postDrive([session,++seq,...axes(),Number(el('limit').value)])}
 catch{if(owner===session)disarm('command')}
}
el('ackSonar').onchange=()=>labels();
el('overrideArm').onclick=()=>armDrive(true);
el('arm').onclick=()=>armDrive(false);
async function armDrive(special){
 if(armed||pending)return disarm();
 if(dialog.open)return;
 if(special){
  if(!canOverride||!el('ackSonar').checked||remoteArmed)return;
  manualOverride=true;readyDrive=true
 }
 if(!safeLink())return disarm(img.hidden?'video':'link');
 keys.clear();seq=0;pending=true;
 const session=owner=crypto.randomUUID().replaceAll('-','');
 el('arm').textContent='Cancel';el('sim').textContent='ARMING';
 try{
  labels();
  await postDrive(special?[session,0,0,0,0,5,'sonar']:[session,0,0,0,0,5]);
  if(session!==owner)return;
  if(!safeLink())return disarm(img.hidden?'video':'link');
  pending=false;armed=true;el('arm').textContent='Disarm';el('sim').textContent=special?'SONAR OVERRIDE':'LIVE · HOLD TO DRIVE';labels()
 }catch{if(owner===session)disarm('command')}
};
el('limit').oninput=()=>el('percent').textContent=el('limit').value+'%';
window.addEventListener('keydown',e=>{
 if(dialog.open)return;
 if(e.code==='Space'||e.code==='Escape'){e.preventDefault();disarm();lockPT();return}
 if(!armed||e.repeat||e.ctrlKey||e.altKey||e.metaKey)return;
 if(['KeyW','KeyS','KeyA','KeyD','KeyQ','KeyE'].includes(e.code)){
  e.preventDefault();keys.add(e.code);pulse()
 }
});
window.addEventListener('keyup',e=>{if(keys.delete(e.code))pulse()});
window.addEventListener('blur',disarm);
window.addEventListener('pagehide',disarm);
document.addEventListener('visibilitychange',()=>{if(document.hidden)disarm('hidden')});
el('stopAll').onclick=()=>{disarm();lockPT();postDrive(['stop']).catch(()=>{})};
setInterval(pulse,100);
let live=false,allowed=false,px=0,py=0,busy=false,dirty=false,epoch=0;
const held=new Map(),dirs=['left','right','up','down'],storageKey='fcs06.ptLimits';
const spec={"left": [5, 500, 5, 200], "right": [5, 500, 5, 200], "up": [5, 365, 5, 200], "down": [5, 435, 5, 150], "tap": [1, 10, 1, 5], "slew": [5, 25, 5, 15], "quality": [45, 90, 1, 78], "duty": [5, 25, 5, 25], "mah": [500, 6000, 50, 2200], "reserve": [720, 770, 5, 730], "window": [5, 60, 5, 15],"m1": [80, 110, 1, 100], "m2": [80, 110, 1, 100], "m3": [80, 110, 1, 100], "m4": [80, 110, 1, 100], "accel": [1, 6, 1, 3], "decel": [2, 12, 1, 6]},defaults=Object.fromEntries(Object.entries(spec).map(([k,a])=>[k,a[3]]));
const limits={...defaults};
let rev=-1,editRev=-1,saving=false,remoteArmed=false;
const dialog=el('engineering');
function legacy(){
 try{
 const o=JSON.parse(localStorage.getItem(storageKey));
 if(dirs.every(k=>Number.isInteger(o?.[k])&&o[k]>=5&&o[k]<=spec[k][1]&&o[k]%5===0))return Object.fromEntries(dirs.map(k=>[k,o[k]]))
 }catch{}
 return null
}
function cfgSync(d){
 remoteArmed=!!d.drive?.armed;
 const s=d.settings;
 el('editCfg').disabled=!s||armed||pending||live||busy||remoteArmed;
 if(!s||s.rev===rev)return;
 if(rev>=0){disarm();lockPT()}
 rev=s.rev;Object.assign(limits,s.values);
 const old=legacy();
 if(!rev&&old){
   for(const k of dirs)limits[k]=Math.min(limits[k],old[k]);
   el('savedInfo').textContent='Review browser limits in Settings';
 }
 el('limit').value=limits.duty;el('limit').oninput();
 if(rev)el('savedInfo').textContent='Pi settings · R'+rev;
 el('reserveV').textContent=(limits.reserve/100).toFixed(2)+' V';
 const y=3+(8.4-limits.reserve/100)*70;
 el('reserveLine').setAttribute('d','M0 '+y+'H600');
 el('chartWindow').textContent='−'+limits.window+' min';
 el('halfWindow').textContent='−'+limits.window/2+' min'
}
const names={left:'Left',right:'Right',up:'Up',down:'Down',tap:'Tap · µs',slew:'Hold step · µs',quality:'JPEG quality',duty:'Startup duty · %',mah:'Capacity · mAh',reserve:'Reserve · V',window:'Plot · min',m1:'M1 · Front right %',m2:'M2 · Rear right %',m3:'M3 · Rear left %',m4:'M4 · Front left %',accel:'Acceleration · points / tick',decel:'Deceleration · points / tick'};
const driveFields=['m1','m2','m3','m4','accel','decel'];
el('resetDrive').onclick=()=>{
 for(const k of driveFields)el('cfg_'+k).value=defaults[k];
 el('cfgMsg').textContent='Drive defaults staged. Save to Pi to apply.'
};
for(const [key,[lo,hi,step]] of Object.entries(spec)){
 const div=el(driveFields.includes(key)?'cDrive':dirs.includes(key)?'cLimits':['reserve','window','mah'].includes(key)?'cEnergy':'cControl');
 const lab=document.createElement('label'),n=document.createElement(key==='window'?'select':'input');
 n.id='cfg_'+key;lab.textContent=names[key];n.required=true;
 if(key==='window'){for(const m of [5,15,30,60])n.add(new Option(m,m))}
 else{const a=key==='reserve'?100:1;n.type='number';n.min=lo/a;n.max=hi/a;n.step=step/a}
 lab.append(n);div.append(lab)
}
function staged(){return Object.fromEntries(Object.keys(spec).map(k=>[k,Math.round(Number(el('cfg_'+k).value)*(k==='reserve'?100:1))]))}
function preview(){
 const a=staged();
 el('pulses').textContent='Pan '+(1500-a.right)+' – '+(1500+a.left)+' µs  /  Tilt '+(1535-a.down)+' – '+(1535+a.up)+' µs'
}
function populate(a){for(const k in spec)el('cfg_'+k).value=k==='reserve'?(a[k]/100).toFixed(2):a[k];preview()}
el('cfgForm').oninput=preview;
el('editCfg').onclick=()=>{
 if(armed||pending||live||busy||remoteArmed||rev<0)return;
 editRev=rev;const old=legacy();populate(!rev&&old?{...limits,...old}:limits);
 el('importLimits').disabled=!old;
 el('cfgMsg').textContent=!rev&&old?'Your previous browser limits are staged. Check them, then save to the Pi.':'Saved values apply across devices.';
 dialog.showModal()
};
el('closeCfg').onclick=()=>{if(!saving)dialog.close()};
el('defaults').onclick=()=>{populate(defaults);el('cfgMsg').textContent='Defaults staged. Save to apply.'};
el('revert').onclick=()=>{editRev=rev;populate(limits);el('cfgMsg').textContent='Edits discarded.'};
el('importLimits').onclick=()=>{const a=legacy();if(a){populate({...staged(),...a});el('cfgMsg').textContent='Browser limits staged.'}};
dialog.oncancel=e=>{if(saving)e.preventDefault()};
el('cfgForm').onsubmit=async e=>{
 e.preventDefault();if(saving||remoteArmed||armed||pending||live)return;
 saving=true;el('applyCfg').disabled=true;
 try{
 const res=await fetch('/settings',{method:'POST',headers:{'X-FCS':'__FCS_TOKEN__','Content-Type':'application/json'},body:JSON.stringify({rev:editRev,values:staged()}),signal:AbortSignal.timeout(3500)});
 if(!res.ok)throw Error(res.status===409?'Controls busy or newer settings saved. Close and reopen settings.':res.status===403?'Refresh this page to renew the session.':'Settings rejected · HTTP '+res.status);
 el('cfgMsg').textContent='Saved to the Pi. Close to return to the pilot station.';editRev++;
 }catch(err){el('cfgMsg').textContent=err.message}
 finally{saving=false;el('applyCfg').disabled=false}
};
function labels(){
 const active=manualOverride||reportedOverride;
 const offer=station==='pilot'&&canOverride&&!active&&!armed&&!pending&&!remoteArmed;
 el('sonarPanel').hidden=!offer&&!active;
 el('overrideNotice').textContent=active?'SONAR OVERRIDE · MANUAL ONLY · SPACE TO DISARM':'SONAR UNAVAILABLE';
 el('acceptLabel').hidden=el('overrideArm').hidden=!offer;
 if(!offer)el('ackSonar').checked=false;
 el('overrideArm').disabled=!offer||!el('ackSonar').checked||document.hidden||img.hidden||performance.now()-lastGood>=1200;
 el('editCfg').disabled=rev<0||live||busy||armed||pending||remoteArmed;
 el('drivePT').textContent=live?'Lock camera':'Enable + center';
 el('drivePT').disabled=!live&&(!allowed||busy);
 el('homePT').disabled=!live;
 el('arm').disabled=!armed&&!pending&&!safeLink();
 el('modePT').textContent=live?'LIVE CAMERA':'LOCKED';
 el('orient').textContent=live?'PAN '+px+' / TILT '+py+' µs · CMD':'CAMERA LOCKED';
 el('panNeedle').style.opacity=live?'1':'0';
 el('panNeedle').setAttribute('transform','rotate('+(px*0.09)+' 115 82)');
 if(live)el('aim').textContent='LIVE TARGET · PAN '+(1500-px)+' / TILT '+(1535+py)+' µs';
}
function lockPT(){
 if(live){epoch++;live=false;dirty=false;held.clear();view.classList.remove('armed');paint()}
 labels()
}
function centerPT(){if(live){held.clear();px=py=0;dirty=true;labels()}}
el('drivePT').onclick=()=>{
 if(live)return lockPT();
 if(!allowed||busy||performance.now()-lastGood>1800)return;
 live=true;epoch++;view.classList.add('armed');centerPT();sendPT()
};
el('homePT').onclick=centerPT;
async function sendPT(){
 if(!live)return;
 if(performance.now()-lastGood>1800||!allowed||img.hidden)return lockPT();
 if(!dirty||busy)return;
 const id=epoch;
 busy=true;dirty=false;
 try{
  const r=await fetch('/pt',{method:'POST',headers:{'X-FCS':'__FCS_TOKEN__','Content-Type':'application/json'},body:JSON.stringify([px,py]),signal:AbortSignal.timeout(850)});
  if(!r.ok)throw Error();
 }catch{if(id===epoch){lockPT();el('modePT').textContent='CHECK LINK'}}
 finally{busy=false;el('drivePT').disabled=!live&&(!allowed)}
}
const vectors={ArrowLeft:[-1,0],ArrowRight:[1,0],ArrowUp:[0,1],ArrowDown:[0,-1]};
function nudge(dx,dy){
 const x=Math.min(limits.right,Math.max(-limits.left,px+dx));
 const y=Math.min(limits.up,Math.max(-limits.down,py+dy));
 if(live){
   if(x===px&&y===py)return;
   px=x;py=y;dirty=true;labels();sendPT()
 }
}
window.addEventListener('keydown',e=>{
 if(dialog.open)return;
 if(!live)return;
 if(e.code==='Space'||e.code==='Escape'){e.preventDefault();lockPT();held.clear();return}
 if(e.altKey||e.ctrlKey||e.metaKey)return;
 if(e.code==='KeyC'){held.clear();if(live&&!e.repeat)centerPT();return}
 const v=vectors[e.code];if(!v)return;
 e.preventDefault();
 if(e.repeat||held.has(e.code))return;
 held.set(e.code,performance.now()+300);
 nudge(v[0]*limits.tap,v[1]*limits.tap)
});
window.addEventListener('keyup',e=>held.delete(e.code));
function slew(){
 const t=performance.now();
 if(!live||t-lastGood>1800){held.clear();if(live)lockPT();return}
 if(live&&(busy||dirty))return;
 let dx=0,dy=0;
 for(const [key,due] of held){
   if(t<due)continue;
   held.set(key,t+130);dx+=vectors[key][0];dy+=vectors[key][1]
 }
 if(dx||dy)nudge(dx*limits.slew,dy*limits.slew)
}
setInterval(slew,35);
window.addEventListener('blur',lockPT);window.addEventListener('pagehide',lockPT);
document.addEventListener('visibilitychange',()=>{if(document.hidden)lockPT()});
setInterval(sendPT,140);

disarm();el('limit').oninput();

tick();setInterval(tick,1000);poll();next()
</script></html>"""

class Handler(BaseHTTPRequestHandler):
    protocol_version='HTTP/1.1'
    def log_message(self,*args): pass
    def do_POST(self):
        self.close_connection=True
        if (self.path not in ('/pt','/drive','/settings') or self.headers.get('X-FCS')!=TOKEN or
            self.headers.get('Origin') not in ('http://localhost:5080','http://127.0.0.1:5080')
            or self.headers.get('Host') not in ('localhost:5080','127.0.0.1:5080')):
            return self.send_error(403)
        try:
            size=int(self.headers.get('Content-Length','0'))
            if not 0<size<(1024 if self.path=='/settings' else 100): raise ValueError()
            self.connection.settimeout(1)
            msg=json.loads(self.rfile.read(size))
            if self.path=='/pt':x,y=msg
        except (ValueError,TypeError,OSError):
            return self.send_error(400)
        if self.path=='/settings':
            if isinstance(msg,dict) and set(msg)=={'ack'}:
                code=alarms.ack(msg['ack'])
            elif isinstance(msg,dict) and 'assist' in msg:code=assist.action(msg)
            else:code=save_settings(msg)
            if code!=204:return self.send_error(code)
        elif self.path=='/drive':
            if not drive.command(msg):return self.send_error(409)
        elif not pt_send(x,y): return self.send_error(409)
        self.send_response(204)
        self.end_headers()
    def do_GET(self):
        path=self.path.split('?')[0]
        if path=='/': body,mime=PAGE.replace('__FCS_TOKEN__',TOKEN).encode(),'text/html; charset=utf-8'
        elif path=='/data': body,mime=json.dumps(dict(current(),assists=assist.snapshot(),alarms=alarms.snapshot(),ages=sensor_ages(),settings=SETTINGS,packLogs=history_rows,drive=drive.info(),pt_ready=time.monotonic()<pt_ready)).encode(),'application/json'
        elif path=='/frame':
            t,body=data.get('video',(0,None))
            if not body or time.monotonic()-t>2: return self.send_error(503)
            mime='image/jpeg'
        else: return self.send_error(404)
        self.send_response(200)
        self.send_header('Content-Type',mime)
        self.send_header('Content-Length',str(len(body)))
        self.send_header('Cache-Control','no-store')
        self.end_headers()
        self.wfile.write(body)

def deploy(rollback=False):
    if os.geteuid()==0 or Path.home()!=Path('/home/ryan'):
        sys.exit('Use the ryan account without sudo.')
    root=Path.home()/'fuckstick'
    unit='/etc/systemd/system/fcs.service.d/96-fcs-0161.conf'
    def run(*args,**kwargs):return subprocess.run(args,check=True,**kwargs)
    def get(path):
        conn=http.client.HTTPConnection('127.0.0.1',5080,timeout=3)
        try:
            conn.request('GET',path)
            res=conn.getresponse()
            if res.status!=200:raise RuntimeError(res.status)
            return res.read()
        finally:conn.close()
    def idle():
        info=json.loads(get('/data'))
        if info['drive']['armed'] or any(info.get('wheel_cmd') or []):
            sys.exit('Disarm drive first.')
    def cycle(version):
        run('sudo','systemctl','daemon-reload')
        run('sudo','systemctl','restart','fcs.service')
        for _ in range(20):
            time.sleep(.5)
            try:
                if ('FCS &nbsp; '+version+' &nbsp;').encode() in get('/') and 'drive' in json.loads(get('/data')):
                    print('FCS',version,'responding. Refresh pilot station.')
                    return
            except (OSError,ValueError,RuntimeError,http.client.HTTPException):pass
        raise RuntimeError('FCS '+version+' did not respond')
    def undo():
        run('sudo','rm','-f',unit)
        cycle('0.16')
    run('sudo','-v')
    if rollback:
        if not Path(unit).exists():sys.exit('No 0.16.1 drop-in installed.')
        try:idle()
        except (ConnectionRefusedError,ConnectionResetError):
            if subprocess.run(['systemctl','is-active','--quiet','fcs.service']).returncode==0:raise
        return undo()
    if Path(__file__).resolve()!=root/'fcs_v0161.py':sys.exit('Copy to ~/fuckstick/fcs_v0161.py first.')
    if Path(unit).exists() or b'FCS &nbsp; 0.16 &nbsp;' not in get('/'):
        sys.exit('Expected running FCS 0.16 with no 0.16.1 drop-in.')
    idle()
    try:
        run('sudo','mkdir','-p',str(Path(unit).parent))
        run('sudo','tee',unit,input=b'[Service]\nExecStart=\nExecStart=/usr/bin/python3 -u /home/ryan/fuckstick/fcs_v0161.py\n',stdout=subprocess.DEVNULL)
        cycle('0.16.1')
    except BaseException:
        print('Restoring 0.16')
        undo()
        raise

def fallback(undo):
    timer='fcs-field.timer'
    folder=Path('/etc/systemd/system/fcs-field.timer.d')
    dest=str(folder/'91-fcs-012.conf')
    def sudo(*args,**kw):subprocess.run(['sudo',*args],check=True,**kw)
    if not undo:
        if not Path('/usr/local/sbin/fcs-field-check').is_file():
            sys.exit('Missing FCS field helper. Run field setup first.')
        subprocess.run(['nmcli','connection','show','FCS-Field'],check=True,stdout=subprocess.DEVNULL)
        subprocess.run(['systemctl','is-enabled','--quiet',timer],check=True)
        sudo('mkdir','-p',str(folder))
        sudo('tee',dest,input=b'[Timer]\nOnUnitActiveSec=30s\nAccuracySec=2s\n',stdout=subprocess.DEVNULL)
    else:
        sudo('rm','-f',dest)
    sudo('systemctl','daemon-reload')
    sudo('systemctl','restart',timer)
    print('Original boot timer restored.' if undo else 'Field check repeats every 30 seconds when timer is active.')
    subprocess.run(['systemctl','list-timers','--all',timer,'--no-pager'])

def patch_roommate(source):
    def edit(old,new):
        nonlocal source
        if source.count(old)!=1:raise ValueError('Expected Roommate 0.6. Original unchanged.')
        source=source.replace(old,new)
    edit('ROOMMATE / 06','ROOMMATE / 06 · ASSIST')
    edit("d['online']=True","d['online']=True\n        d['assists']=raw.get('assists',[])")
    edit("    t=q.lower().strip(' ?!.')","""    t=q.lower().strip(' ?!.')
    if t in ('assist','need help','do you need help','what do you need'):
        if not d.get('online'):return 'I lost contact with FCS.'
        if 'assists' not in d:return 'I need FCS 0.16 for assist requests.'
        return ' '.join(a['message']+' ('+a['state']+')' for a in d['assists']) or 'All good. Nothing pending.'""")
    edit("d['assists']=raw.get('assists',[])","if 'assists' in raw:d['assists']=raw['assists']")
    edit('async function refresh(){','let asked=new Set();\nasync function refresh(){')
    edit(" prior=d.range;setTimeout(refresh,2000)", """ if(d.online&&!d.quiet&&d.armed===false&&!busy&&!input.value&&!document.hidden){
  const need=(d.assists||[]).find(a=>a.state==='requested'&&!asked.has(a.id));
  if(need&&Date.now()-last>30000){
   last=Date.now();asked.add(need.id);
   say((need.count>1?'I need another hand. ':'')+need.message,false,true)
  }
 }
 prior=d.range;setTimeout(refresh,2000)""")
    compile(source,'roommate-assist.py','exec')
    return source

def roommate(undo):
    if os.geteuid()==0:sys.exit('Use your normal Pi account.')
    home=Path.home()
    unit='fcs-roommate05.service'
    folder=home/'fuckstick'/'roommate06'
    drop=home/'.config/systemd/user'/ (unit+'.d')/'70-fcs-assist.conf'
    def ctl(*args):
        subprocess.run(['systemctl','--user',*args],check=True)
    def restart():
        ctl('daemon-reload')
        ctl('restart',unit)
        time.sleep(2)
        ctl('is-active','--quiet',unit)
    if undo:
        drop.unlink(missing_ok=True)
        restart()
        return
    if drop.exists():sys.exit('Roommate assist already installed.')
    ctl('is-active','--quiet',unit)
    source=patch_roommate((folder/'roommate.py').read_text())
    dest=folder/'roommate-assist.py'
    dest.write_text(source)
    drop.parent.mkdir(parents=True,exist_ok=True)
    try:
        drop.write_text('[Service]\nExecStart=\nExecStart=/usr/bin/python3 -u %h/fuckstick/roommate06/roommate-assist.py\n')
        restart()
    except BaseException:
        drop.unlink(missing_ok=True)
        restart()
        raise
    print('Roommate assist installed. Refresh chat.')


if __name__=='__main__':
    if len(sys.argv)>1:
        if sys.argv[1] in ('--roommate','--undo-roommate'):
            roommate(sys.argv[1]=='--undo-roommate')
            sys.exit(0)
        if sys.argv[1] in ('--fallback','--undo-fallback'):
            fallback(sys.argv[1]=='--undo-fallback')
            sys.exit(0)
        if sys.argv[1] not in ('--install','--rollback'):sys.exit('Use --install or --rollback')
        deploy(sys.argv[1]=='--rollback')
        sys.exit(0)
    with ThreadingHTTPServer(('127.0.0.1',5080),Handler) as server:
        signal.signal(signal.SIGTERM,signal.default_int_handler)
        TEST.unlink(missing_ok=True)
        alarms.load()
        threading.Thread(target=help_loop,daemon=True).start()
        writer=threading.Thread(target=alarms.writer,daemon=True)
        writer.start()
        threading.Thread(target=probe_router,daemon=True).start()
        for key,fn in [('video',camera),('range',sonar),('volts',board),('cpu',system),('battery',battery_monitor),('history',voltage_log)]:
            thread=threading.Thread(target=worker,args=(key,fn),daemon=True)
            if key=='volts': serial_thread=thread
            thread.start()
        print('FCS ready on http://127.0.0.1:5080',flush=True)
        try: server.serve_forever()
        except KeyboardInterrupt: pass
        finally:
            STOP.set()
            serial_thread.join(timeout=2)
            writer.join(timeout=2)
            if not writer.is_alive():alarms.save()
