# Replacement adapter: original telegram_alert.py was beyond damaged archive.
# Optional credentials via environment; no credentials are bundled.
import json, queue, threading, urllib.request
class TelegramNotifier:
    def __init__(self,token='',chat_id=''):
        self.token=token; self.chat_id=chat_id; self.enabled=bool(token and chat_id)
        self.q=queue.Queue(maxsize=32); self.stop=threading.Event(); self.lock=threading.Lock()
        self.sent=self.failed=self.dropped=0; self.last_result='WAITING' if self.enabled else 'DISABLED';self.last_event=None;self.thread=None
    def start(self):
        if self.enabled and not self.thread:
            self.thread=threading.Thread(target=self._run,daemon=True);self.thread.start()
    def submit(self,row):
        if not self.enabled:return
        try:self.q.put_nowait(dict(row))
        except queue.Full:
            with self.lock:self.dropped+=1
    def _run(self):
        while not self.stop.is_set():
            try:r=self.q.get(timeout=.3)
            except queue.Empty:continue
            msg=f"Robot Left V6 | {r['event']} | {r['event_id']}\n{r['prediction']} | RMS={r['rms']:.4f} m/s²\n{r['reason']}"
            data=json.dumps({'chat_id':self.chat_id,'text':msg}).encode()
            try:
                req=urllib.request.Request('https://api.telegram.org/bot'+self.token+'/sendMessage',data=data,headers={'Content-Type':'application/json'})
                with urllib.request.urlopen(req,timeout=5) as resp:ok=json.load(resp).get('ok') is True
            except Exception:ok=False
            with self.lock:
                self.sent+=int(ok);self.failed+=int(not ok);self.last_result='API_OK' if ok else 'API_ERROR';self.last_event=r['event_id']
    def snapshot(self):
        with self.lock:return dict(enabled=self.enabled,sent=self.sent,failed=self.failed,dropped=self.dropped,pending=self.q.qsize(),last_result=self.last_result,last_event=self.last_event)
    def close(self):
        self.stop.set()
        if self.thread:self.thread.join(timeout=6)
