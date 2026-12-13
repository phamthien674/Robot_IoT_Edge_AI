# Reconstructed V5 feature contract; verified against recovered live logs.
import numpy as np
FS,N=200,400
def features(samples):
    x=np.asarray(samples,dtype=float)
    if x.shape!=(N,): raise ValueError('400 samples required')
    z=x-x.mean()
    fft=np.abs(np.fft.rfft(z*np.hanning(N)))
    return float(np.sqrt(np.mean(z*z))),float(np.max(np.abs(z))),float((1+np.argmax(fft[1:]))*FS/N)
