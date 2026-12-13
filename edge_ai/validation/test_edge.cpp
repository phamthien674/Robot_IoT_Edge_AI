#include <cstdio>
#include "../firmware/Robot_Edge_V6/edge_features.h"
#include "../firmware/Robot_Edge_V6/edge_model.h"
int main(){
 float s[400],x[3];double p[3];
 while(fread(s,sizeof(float),400,stdin)==400){
  edgeFeatures(s,x);int k=edgePredict(x,p);
  printf("%.9g,%.9g,%.9g,%s,%.12g\n",x[0],x[1],x[2],EDGE_LABELS[k],p[k]);
 }
}
