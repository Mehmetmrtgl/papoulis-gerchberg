"""Düzeltme, öğrenilmediği sürüşte ham taramaların yön eğilimini azaltıyor mu? kalib_sina.py <dizi> <npz|yok> <çift> [yatay]"""
import sys; V="/home/mehmet/papoulis-gerchberg-version-claude"; sys.path.insert(0,V+"/vc/neden")
import numpy as np, kalib as k
dz,f,m=sys.argv[1],sys.argv[2],int(sys.argv[3]); c=None
if f!="yok":
    c=np.load(f)["c"]; c[24:,2]+=np.radians(0.205)-(c[:24,2].mean()+c[24:,2].mean())
    if "yatay" in sys.argv: c[:,1:]=0
N=k.ko.Dizi(dz).n; L=[(int(i),5) for i in np.linspace(7,N-13,m)]; _,_,n,I=k.is_((dz,L,c)); I=np.array(I); u=I[(I[:,0]>3)&(abs(I[:,1])<0.6)]; print(dz,f.rsplit("/",1)[-1]," ".join(sys.argv[4:]),"yön eğilimi %+.3f ± %.3f °/100 m"%(u[:,1].sum()/u[:,0].sum()*100,u[:,1].std()*np.sqrt(len(u))/u[:,0].sum()*100),"çift",len(u))
