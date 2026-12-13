# Run on PC; requires g++ on PATH. Not an ESP32 benchmark.
from pathlib import Path
import csv, json, subprocess, tempfile, sys, joblib, numpy as np
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
sys.path.insert(0,str(ROOT))
from simulate_motor import features
def main():
    rows=[json.loads(s) for s in (HERE/'v54_reference.jsonl').read_text().splitlines()]
    X=np.array([r['samples'] for r in rows],dtype='<f4')
    model=joblib.load(ROOT/'models_real_v5/three_states_real_v5.joblib')
    py=np.array([features(r['samples']) for r in rows])
    ref=np.array([[r[k] for k in ('rms','peak','dominant_hz')] for r in rows])
    with tempfile.TemporaryDirectory() as d:
        exe=Path(d)/'test_edge.exe'
        subprocess.run(['g++','-std=c++11','-O2',str(HERE/'test_edge.cpp'),'-o',str(exe)],check=True)
        output=subprocess.check_output([str(exe)],input=X.tobytes()).decode().splitlines()
    cpp=list(csv.reader(output)); f=np.array([[float(v) for v in r[:3]] for r in cpp])
    label=model.predict(py); probs=model.predict_proba(py).max(axis=1)
    actual=np.array([r[3] for r in cpp])
    stats=dict(windows=len(rows),python_vs_recorded_feature_max_error=np.max(abs(py-ref),axis=0).tolist(),
               cpp_vs_python_feature_max_error=np.max(abs(f-py),axis=0).tolist(),
               prediction_matches=int(np.sum(actual==label)),label_agreement=float(np.mean(actual==label)),
               max_confidence_error=float(np.max(abs(np.array([float(r[4]) for r in cpp])-probs))),
               note='PC C++ verification on recovered V5.4 windows; not independent classification accuracy or ESP32 benchmark')
    (HERE/'validation_results.json').write_text(json.dumps(stats,indent=2))
    with (HERE/'prediction_comparison.csv').open('w',newline='') as file:
        w=csv.writer(file);w.writerow(['boot_id','window_seq','python','cpp','match','rms_error','peak_error','frequency_error'])
        for i,r in enumerate(rows):w.writerow([r['boot_id'],r['window_seq'],label[i],actual[i],actual[i]==label[i],*(f[i]-py[i])])
    print(json.dumps(stats,indent=2))
    if not np.all(actual==label): raise SystemExit('Review prediction mismatches before deployment')
if __name__=='__main__':main()
