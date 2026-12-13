#pragma once
#include <math.h>
// 400 points, 200 Hz, mean removed, symmetric Hann; exact 400-bin DFT via Goertzel.
// Model inputs are m/s^2, m/s^2, Hz. No RPM in recovered V5 model.
static inline void edgeFeatures(const float s[400], float out[3]) {
  double mean=0, sum=0, peak=0, w[400];
  for(int i=0;i<400;++i) mean+=s[i];
  mean/=400;
  constexpr double PI2=6.2831853071795864769;
  for(int i=0;i<400;++i) {
    double z=double(s[i])-mean;
    sum+=z*z; if(fabs(z)>peak) peak=fabs(z);
    w[i]=z*(0.5-0.5*cos(PI2*i/399.0));
  }
  double best=-1; int bin=1;
  for(int k=1;k<=200;++k) {
    double c=2*cos(PI2*k/400.0), a=0,b=0;
    for(int i=0;i<400;++i){double t=w[i]+c*a-b; b=a; a=t;}
    double power=a*a+b*b-c*a*b;
    if(power>best){best=power;bin=k;}
  }
  out[0]=float(sqrt(sum/400)); out[1]=float(peak); out[2]=float(bin*0.5);
}
