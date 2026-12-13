from pathlib import Path
import hashlib, joblib, numpy as np, sklearn, json
ROOT=Path(__file__).resolve().parents[2]
MODEL=ROOT/'models_real_v5/three_states_real_v5.joblib'
OUT=ROOT/'edge_ai/firmware/Robot_Edge_V6/edge_model.h'
def main():
    meta=json.loads(MODEL.with_suffix('.json').read_text(encoding='utf-8-sig'))
    if sklearn.__version__!=meta['sklearn_version']: raise SystemExit('scikit-learn version mismatch')
    m=joblib.load(MODEL) # only load your own trusted model
    if meta['features']!=['rms','peak','dominant_hz'] or m.n_features_in_!=3: raise ValueError('Unsupported features')
    if list(m.classes_)!=['ABNORMAL','IDLE','NORMAL']: raise ValueError('Unexpected class order')
    nodes=[]; roots=[]; leaves=[]
    for est in m.estimators_:
        t=est.tree_; base=len(nodes); roots.append(base)
        for i in range(t.node_count):
            if t.children_left[i]<0:
                v=np.asarray(t.value[i]).ravel().astype(float); v=v/v.sum()
                j=len(leaves); leaves.append(v)
                nodes.append(f'{{-1,{j},0,0.0}}')
            else:
                nodes.append(f'{{{int(t.feature[i])},{base+int(t.children_left[i])},{base+int(t.children_right[i])},{float(t.threshold[i]):.17g}}}')
    if max(len(nodes),len(leaves))>=32768: raise ValueError('Index overflow')
    digest=hashlib.sha256(MODEL.read_bytes()).hexdigest()
    out=['#pragma once','#include <stdint.h>',
         f'static const char EDGE_MODEL_ID[] = "rf_v5_{digest[:16]}";',
         'static const char* const EDGE_LABELS[] = {"ABNORMAL","IDLE","NORMAL"};',
         'struct EdgeNode { int16_t feature, left, right; double threshold; };',
         'static const EdgeNode EDGE_NODES[] = {', ',\n'.join(nodes),'};',
         'static const double EDGE_LEAVES[][3] = {',
         ',\n'.join('{'+','.join(format(float(v),'.17g') for v in row)+'}' for row in leaves),'};',
         'static const uint16_t EDGE_ROOTS[] = {'+','.join(map(str,roots))+'};',
         '''static inline int edgePredict(const float x[3], double p[3]) {
  p[0]=p[1]=p[2]=0.0;
  const unsigned ntrees=sizeof(EDGE_ROOTS)/sizeof(EDGE_ROOTS[0]);
  for (unsigned i=0;i<ntrees;++i) {
    int j=EDGE_ROOTS[i];
    while (EDGE_NODES[j].feature>=0) {
      const EdgeNode &n=EDGE_NODES[j];
      j=(double(x[n.feature])<=n.threshold)?n.left:n.right;
    }
    const double *v=EDGE_LEAVES[EDGE_NODES[j].left];
    for (int k=0;k<3;++k) p[k]+=v[k];
  }
  for(int k=0;k<3;++k) p[k]/=ntrees;
  int best=0;
  for(int k=1;k<3;++k) if(p[k]>p[best]) best=k;
  return best;
}''']
    OUT.write_text('\n'.join(out)+'\n',encoding='utf-8')
    print(f'{len(roots)} trees; {len(nodes)} nodes; {len(leaves)} leaves; {digest}')
if __name__=='__main__': main()
