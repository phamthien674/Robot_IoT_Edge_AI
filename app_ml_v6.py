"""V6 LIVE dashboard with server-side advisory alerts. Same V5 model; no actuation."""
import argparse
import csv
import json
import math
import hashlib
import os
from telegram_alert import TelegramNotifier
import secrets
import threading
import time
import uuid
from collections import Counter, deque
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

import joblib
import numpy as np
import sklearn
from sklearn.ensemble import RandomForestClassifier
from simulate_motor import features, FS, N

ROOT = Path(__file__).resolve().parent
MODEL = ROOT / 'models_real_v5' / 'three_states_real_v5.joblib'
LABELS = ['IDLE', 'NORMAL', 'ABNORMAL']
FEATURES = ['rms', 'peak', 'dominant_hz']
MODEL_ID = 'rf_v5_'+hashlib.sha256(MODEL.read_bytes()).hexdigest()[:16]
FIELDS = ['session','timestamp','source','original_source','source_file','source_session','source_window','original_timestamp','reference_label','label_status','motor','axis','sampling_hz','window_samples','amplitude_unit','rms','peak','dominant_hz','prediction','confidence','inference_ms','model_status','model_version','hop_samples','boot_id','window_seq','span_ms','end_uptime_ms','receive_gap_ms','missing_before']

FIELDS += ['rpm_left','rpm_right','edge_prediction','edge_confidence','edge_rms','edge_peak','edge_dominant_hz','edge_feature_us','edge_inference_us','edge_model_id','server_prediction','server_confidence','agreement','inference_source']

ALERT_N = 2
CLEAR_N = 2
MAX_GAP = 2.5  # arrival guard, in addition to firmware sequence
STALE_AFTER = 4.0
ALERT_FIELDS = ['session','event_id','event','timestamp','started_at','confirmed_at','last_observed_at','observed_duration_s','reason','prediction','rms','peak','dominant_hz','confidence']


class AlertTracker:
    """Called under System.lock. One update per accepted new HTTP window, never per UI poll."""
    def __init__(self, session, path, notifier=None):
        self.notifier=notifier
        self.session=session; self.path=path; self.active=None; self.pending=None
        self.bad=0; self.good=0; self.count=0; self.events=deque(maxlen=30)
        self.last=None; self.last_d=None
        with path.open('x',encoding='utf-8-sig',newline='') as f:
            csv.DictWriter(f,fieldnames=ALERT_FIELDS).writeheader()

    def record(self, event, a, d, reason, stamp, duration):
        row=dict(session=self.session,event_id=a['event_id'],event=event,timestamp=stamp,
                 started_at=a['started_at'],confirmed_at=a['confirmed_at'],last_observed_at=d['timestamp'],
                 observed_duration_s=round(max(0,duration),3),reason=reason,
                 **{k:d[k] for k in ('prediction','rms','peak','dominant_hz','confidence')})
        with self.path.open('a',encoding='utf-8',newline='') as f:
            csv.DictWriter(f,fieldnames=ALERT_FIELDS).writerow(row)
        self.events.appendleft(row)
        if self.notifier: self.notifier.submit(row)

    def interrupt(self, reason):
        if self.active is not None:
            a=self.active
            self.record('INTERRUPTED',a,self.last_d,reason,datetime.now(timezone.utc).isoformat(),self.last-a['first_mono'])
        self.active=None; self.pending=None; self.bad=0; self.good=0

    def expire(self, now):
        if self.last is not None and now-self.last>STALE_AFTER and (self.active is not None or self.bad or self.good):
            self.interrupt('STALE_NO_DATA')

    def update(self, d, now):
        if self.last_d is not None and (d['boot_id']!=self.last_d['boot_id'] or d['window_seq']!=self.last_d['window_seq']+1):
            self.interrupt('DEVICE_RESTART' if d['boot_id']!=self.last_d['boot_id'] else 'SEQUENCE_GAP')
        elif self.last is not None and now-self.last>MAX_GAP:
            self.interrupt('STALE_NO_DATA' if now-self.last>STALE_AFTER else 'ARRIVAL_GAP')
        self.last=now; self.last_d=d
        if d['prediction']=='ABNORMAL':
            self.good=0
            if self.active is not None: return
            if not self.bad: self.pending=(d['timestamp'],now)
            self.bad+=1
            if self.bad>=ALERT_N:
                a=dict(event_id=f'{self.session}-{self.count+1}',started_at=self.pending[0],confirmed_at=d['timestamp'],first_mono=self.pending[1])
                self.record('START',a,d,'CONSECUTIVE_ABNORMAL',d['timestamp'],now-a['first_mono'])
                self.active=a; self.count+=1; self.pending=None
        else:
            self.bad=0; self.pending=None
            if self.active is None: self.good=0; return
            self.good+=1
            if self.good>=CLEAR_N:
                a=self.active
                self.record('CLEARED',a,d,'CONSECUTIVE_NON_ABNORMAL',d['timestamp'],now-a['first_mono'])
                self.active=None; self.good=0

    def snapshot(self, status):
        a=self.active
        level=status if status!='ONLINE' else 'ALERT' if a else 'WARNING' if self.bad else 'NORMAL'
        return dict(level=level,count=self.count,bad=self.bad,good=self.good,required=ALERT_N,clear_required=CLEAR_N,
                    active=None if a is None else {k:a[k] for k in ('event_id','started_at','confirmed_at')},events=list(self.events))


def load_model():
    meta = json.loads(MODEL.with_suffix('.json').read_text(encoding='utf-8-sig'))
    if (meta.get('version') != 'v5_real_scenario' or meta.get('status') != 'DEMO_ONLY'
        or meta.get('features') != FEATURES or set(meta.get('labels', [])) != set(LABELS)
        or meta.get('validation_status') != 'NOT_INDEPENDENTLY_VALIDATED'
        or meta.get('class_sources') != {k:'real_operator_reviewed' for k in LABELS}):
        raise ValueError('Unexpected V5 model metadata; use the V5 model and its matching JSON.')
    if meta.get('sklearn_version') != sklearn.__version__:
        raise ValueError('Use the same Python/scikit-learn version as training.')
    # Only load the local model you trained. Untrusted joblib files can execute code.
    model = joblib.load(MODEL)
    if not isinstance(model, RandomForestClassifier) or model.n_features_in_ != 3 or set(model.classes_) != set(LABELS) or (FS,N)!=(200,400):
        raise ValueError('Unexpected model or sampling configuration.')
    return model,meta


def parse_raw(p, edge_only=False):
    if not isinstance(p,dict) or p.get('motor')!='left' or p.get('axis')!='z' or p.get('sampling_hz')!=FS or p.get('amplitude_unit')!='m/s2':
        raise ValueError('Required: left, z, 200 Hz, m/s2')
    s=p.get('samples')
    if not edge_only and (not isinstance(s,list) or len(s)!=N or not all(type(x) in (int,float) and math.isfinite(x) and abs(x)<=4*9.80665+0.1 for x in s)):
        raise ValueError('Expected 400 finite acceleration samples.')
    if type(p.get('hop_samples')) is not int or p['hop_samples']!=200:
        raise ValueError('V6 requires matching firmware: hop_samples=200')
    for key in ('boot_id','window_seq','span_ms','end_uptime_ms'):
        if type(p.get(key)) is not int or not 0<=p[key]<=0xffffffff:
            raise ValueError('Missing or invalid V6 metadata: '+key)
    if p['window_seq']==0 or not 1850<=p['span_ms']<=2150:
        raise ValueError('Invalid window sequence or timing')

    return None if edge_only else s

def parse_edge(p, required=False):
    edge=p.get('edge')
    if edge is None and not required: return None
    if not isinstance(edge,dict) or edge.get('model_id')!=MODEL_ID or edge.get('prediction') not in LABELS:
        raise ValueError('Invalid or mismatched Edge model')
    for k,lo,hi in [('confidence',0,1),('rms',0,80),('peak',0,80),('dominant_hz',0.5,100),('feature_us',0,10000000),('inference_us',0,10000000)]:
        v=edge.get(k)
        if type(v) not in (int,float) or not math.isfinite(v) or not lo<=v<=hi: raise ValueError('Invalid edge '+k)
    return edge

def parse_rpm(p,k):
    v=p.get(k)
    if v is None: return None
    if type(v) not in (int,float) or not math.isfinite(v) or abs(v)>10000: raise ValueError('Invalid '+k)
    return v

class System:
    def __init__(self, model, meta, mode, notifier=None):
        self.notifier=notifier or TelegramNotifier()
        self.model=model; self.meta=meta; self.mode=mode; self.lock=threading.Lock()
        self.session=uuid.uuid4().hex[:12]; self.history=deque(maxlen=60); self.latest=None
        self.last=None; self.last_boot=None; self.last_seq=None; self.last_uptime=None; self.retired_boots=set(); self.counts=Counter(); self.total=0; self.alerts=deque(maxlen=15)
        out=ROOT/'logs_ml_v6'/mode; out.mkdir(parents=True,exist_ok=True)
        self.csvpath=out/f'v6_{mode}_{self.session}.csv'; self.rawpath=self.csvpath.with_suffix('.jsonl')
        with self.csvpath.open('x',encoding='utf-8',newline='') as f: csv.DictWriter(f,fieldnames=FIELDS).writeheader()
        self.rawpath.touch(exist_ok=False)
        self.alertpath=out/f'v6_alerts_{self.session}.csv'
        self.tracker=AlertTracker(self.session,self.alertpath,self.notifier)

    def ingest(self,p,edge_only=False):
        signal=parse_raw(p,edge_only)
        edge=parse_edge(p,edge_only)
        rpm_left=parse_rpm(p,"rpm_left"); rpm_right=parse_rpm(p,"rpm_right")
        provenance=dict(source='real',original_source='real',source_file=None,source_session=None,source_window=None,original_timestamp=None,reference_label=None,label_status='UNKNOWN_LIVE_LABEL')
        with self.lock:
            now_rx=time.monotonic()
            boot,seq,uptime=p['boot_id'],p['window_seq'],p['end_uptime_ms']
            if boot in self.retired_boots:
                raise ValueError('Retired device boot_id')
            same_boot=self.last_boot==boot
            if same_boot and seq<=self.last_seq:
                raise ValueError('Duplicate or out-of-order window')
            if same_boot and seq==self.last_seq+1:
                dt=(uptime-self.last_uptime)&0xffffffff
                if not 750<=dt<=1250:
                    raise ValueError('Invalid consecutive hop timing')
            missing=seq-self.last_seq-1 if same_boot else None
            gap_ms=round((now_rx-self.last)*1000,3) if self.last is not None else None
            timing={k:p[k] for k in ('hop_samples','boot_id','window_seq','span_ms','end_uptime_ms')}
            timing.update(receive_gap_ms=gap_ms,missing_before=missing)
            server_pred=server_score=None
            if signal is not None:
                start=time.perf_counter(); r,pk,h=features(signal); probs=self.model.predict_proba([[r,pk,h]])[0]
                idx=int(np.argmax(probs)); server_pred=str(self.model.classes_[idx]); server_score=float(probs[idx]); elapsed=(time.perf_counter()-start)*1000
            if edge is not None:
                r,pk,h=edge['rms'],edge['peak'],edge['dominant_hz']
                pred,score=edge['prediction'],edge['confidence']
                elapsed=(edge['feature_us']+edge['inference_us'])/1000
            else:
                pred,score=server_pred,server_score
            d=dict(session=self.session,timestamp=datetime.now(timezone.utc).isoformat(),**provenance,motor='left',axis='z',sampling_hz=FS,window_samples=N,amplitude_unit='m/s2',rms=r,peak=pk,dominant_hz=h,prediction=pred,confidence=score,inference_ms=elapsed,model_status='DEMO_ONLY',model_version='v5_real_scenario',**timing)
            d.update(rpm_left=rpm_left,rpm_right=rpm_right,server_prediction=server_pred,server_confidence=server_score,
                     agreement=None if edge is None or server_pred is None else pred==server_pred,
                     inference_source='ESP32-S3' if edge is not None else 'PC')
            d.update({('edge_'+k):edge.get(k) if edge else None for k in ('prediction','confidence','rms','peak','dominant_hz','feature_us','inference_us','model_id')})
            with self.csvpath.open('a',encoding='utf-8',newline='') as f: csv.DictWriter(f,fieldnames=FIELDS).writerow(d)
            with self.rawpath.open('a',encoding='utf-8') as f: f.write(json.dumps(dict(d,samples=signal if signal is not None else []),allow_nan=False)+'\n')
            self.tracker.update(d,now_rx)
            if self.last_boot is not None and not same_boot: self.retired_boots.add(self.last_boot)
            self.last_boot=boot; self.last_seq=seq; self.last_uptime=uptime
            self.latest=dict(d,samples=signal if signal is not None else []); self.history.append(d); self.last=now_rx; self.total+=1; self.counts[pred]+=1
            print(f"{self.mode.upper()} | ref={d['reference_label'] or '-'} | {pred} | RF score={score:.1%} | RMS={r:.4f} | Peak={pk:.4f} | FFT={h:.1f} Hz | seq={seq} | gap_ms={gap_ms} | missing={missing}",flush=True)
            return d

    def check_stale(self):
        with self.lock: self.tracker.expire(time.monotonic())

    def snapshot(self):
        with self.lock:
            now=time.monotonic(); self.tracker.expire(now)
            status='WAITING' if self.last is None else 'ONLINE' if now-self.last<=STALE_AFTER else 'STALE'
            return dict(mode=self.mode,model='Random Forest V5 Real',model_status='DEMO_ONLY',validation_status=self.meta['validation_status'],session=self.session,
                        status=status,latest=self.latest,history=list(self.history),counts={k:self.counts[k] for k in LABELS},total=self.total,
                        alert=self.tracker.snapshot(status),telegram=self.notifier.snapshot())


def handler(system,token,html):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args): pass
        def send_data(self,code,data,ctype,filename=None):
            self.send_response(code); self.send_header('Content-Type',ctype); self.send_header('Content-Length',str(len(data))); self.send_header('Cache-Control','no-store'); self.send_header('X-Content-Type-Options','nosniff')
            if filename: self.send_header('Content-Disposition',f'attachment; filename="{filename}"')
            self.end_headers(); self.wfile.write(data)
        def reply(self,code,data): self.send_data(code,json.dumps(data,allow_nan=False).encode(),'application/json')
        def do_GET(self):
            # UI and logs are local-only, including in LIVE mode.
            if self.client_address[0]!='127.0.0.1': return self.reply(403,{'error':'Dashboard is localhost only'})
            path=urlsplit(self.path).path
            if path=='/': return self.send_data(200,html,'text/html; charset=utf-8')
            if path=='/api/state': return self.reply(200,system.snapshot())
            if path in ('/download.csv','/download.jsonl','/alerts.csv'):
                f=system.alertpath if path=='/alerts.csv' else system.csvpath if path.endswith('.csv') else system.rawpath
                with system.lock: data=f.read_bytes()
                return self.send_data(200,data,'text/csv; charset=utf-8' if f.suffix=='.csv' else 'application/x-ndjson',f.name)
            return self.reply(404,{'error':'not found'})
        def do_POST(self):
            if self.path=='/api/replay': return self.reply(409,{'error':'V5 LIVE only; replay disabled'})
            if self.path not in ('/api/raw','/api/edge'): return self.reply(404,{'error':'not found'})
            if not secrets.compare_digest(self.headers.get('X-IoT-Token','').encode(),token.encode()): return self.reply(403,{'error':'invalid token'})
            try:
                if self.headers.get_content_type()!='application/json': raise ValueError('JSON required')
                size=int(self.headers.get('Content-Length','0'))
                if not 0<size<=65536: raise ValueError('Invalid content length')
                result=system.ingest(json.loads(self.rfile.read(size)),edge_only=self.path=='/api/edge')
            except (ValueError,TypeError,OverflowError) as e: return self.reply(400,{'error':str(e)})
            return self.reply(200,result)
    return Handler


def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('--mode',choices=['real'],default='real'); p.add_argument('--host'); p.add_argument('--port',type=int); p.add_argument('--token',default=os.environ.get('IOT_TOKEN',''))
    a=p.parse_args(); host=a.host or '0.0.0.0'; port=a.port or 8765
    if a.mode=='real' and len(a.token)<16: p.error('Real mode needs the same token as ESP32 (at least 16 characters).')
    try:
        notifier=TelegramNotifier(os.environ.get('TELEGRAM_BOT_TOKEN','').strip(),os.environ.get('TELEGRAM_CHAT_ID','').strip()); model,meta=load_model(); html=(ROOT/'dashboard_v6.html').read_bytes(); system=System(model,meta,a.mode,notifier); server=ThreadingHTTPServer((host,port),handler(system,a.token,html))
    except Exception as e: raise SystemExit(f'ERROR: {e}') from None
    print(f'{a.mode.upper()} | V6 SCADA ALERT | V5 REAL SCENARIO | LIVE ONLY | NO INDEPENDENT FAULT VALIDATION | NO ACTUATION',flush=True)
    print(f'Dashboard: http://127.0.0.1:{port}/ | Model: {MODEL.name} | sklearn: {sklearn.__version__}',flush=True)
    print(f'CSV: {system.csvpath}\nJSONL: {system.rawpath}\nALERTS: {system.alertpath}',flush=True)
    notifier.start()
    print('Telegram: ENABLED (waiting for alert)' if notifier.enabled else 'Telegram: DISABLED (local alerts still work)',flush=True)
    stop=threading.Event()
    def watch():
        while not stop.wait(.5): system.check_stale()
    watcher=threading.Thread(target=watch,daemon=True); watcher.start()
    try: server.serve_forever()
    except KeyboardInterrupt: pass
    finally:
        stop.set(); watcher.join(); server.server_close()
        with system.lock: system.tracker.interrupt('SERVER_STOP')
        notifier.close()

if __name__=='__main__': main()
