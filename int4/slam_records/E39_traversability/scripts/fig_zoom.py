import os; HOME = os.path.expanduser("~")          # 기록 · 로그 위치는 홈 아래 (절대 경로를 저장소에 두지 않음)
import numpy as np, csv, json, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.colors import ListedColormap
fm.fontManager.addfont("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"); plt.rcParams["font.family"] = "Noto Sans CJK JP"
from scipy import ndimage as nd
R=0.05; X0,Y0=-52,-8
M=np.load('maps.npz'); H=M['H']; seen=M['seen']; cur65=M['cur65']; cur100=M['cur100']
V=np.load('variants.npz'); NEW=V[[k for k in V.files if k.startswith('높이_차만__0.15__p95p5')][0]]; SELF=np.load('variants_self.npz')['self_0.15_5']
TR={run:np.array([[float(r['x']),float(r['y'])] for r in csv.DictReader(open(f'{HOME}/ares_logs/night_1215/dwa/{run}/trace.csv')) if r['robot']=='robot1']) for run in ('full_D8','full_base')}
def disc(r): n=int(round(r/R)); y,x=np.mgrid[-n:n+1,-n:n+1]; return (x*x+y*y)<=(r/R)**2+1e-6
infl_cur=nd.binary_dilation(cur100,structure=disc(0.25)); infl_new=nd.binary_dilation(NEW,structure=disc(0.25)); infl_self=nd.binary_dilation(SELF,structure=disc(0.25))
def code(B,infl,c65=None):
    c=np.zeros(H.shape,np.uint8); c[seen]=1; c[seen&infl]=2
    if c65 is not None: c[c65]=3
    c[B]=4; return c
cm=ListedColormap(['#222222','#f4f4f4','#f2c4c4','#f0a030','#000000'])
zooms=[('의자 01a7 (-44.3, 31.3)',-44.34,31.29,1.6),('의자 01a13 (22.1, 18.9)',22.11,18.91,1.6),('계단 난간 끝 (-44, 4.6)',-43.6,4.6,1.6),('잔해 둔덕 (-40, 18.5)',-40,18.5,2.5)]
fig,axs=plt.subplots(4,4,figsize=(17,17))
for c,(t,x,y,w) in enumerate(zooms):
    i0,i1=round((y-w-Y0)/R),round((y+w-Y0)/R); j0,j1=round((x-w-X0)/R),round((x+w-X0)/R); ext=[X0+j0*R,X0+j1*R,Y0+i0*R,Y0+i1*R]
    a=axs[0,c]; im=a.imshow(np.clip(H[i0:i1,j0:j1],0,0.3),origin='lower',extent=ext,cmap='magma',vmin=0,vmax=0.3); a.set_title(f'{t}\n높이 (0~0.30 m)',fontsize=10)
    a=axs[1,c]; a.imshow(code(cur100,infl_cur,cur65)[i0:i1,j0:j1],origin='lower',extent=ext,cmap=cm,vmin=0,vmax=4,interpolation='nearest'); a.set_title('지금: 65 (주황) · 100 (검정) · A* 막힘 0.25 m (분홍)',fontsize=9)
    a=axs[2,c]; a.imshow(code(NEW,infl_new)[i0:i1,j0:j1],origin='lower',extent=ext,cmap=cm,vmin=0,vmax=4,interpolation='nearest'); a.set_title('안 A: 0.15 m 안 (상위95% − 하위5%) > 0.10',fontsize=9)
    a=axs[3,c]; a.imshow(code(SELF,infl_self)[i0:i1,j0:j1],origin='lower',extent=ext,cmap=cm,vmin=0,vmax=4,interpolation='nearest'); a.set_title('안 B: 자기 칸 − 0.15 m 안 하위5% > 0.10',fontsize=9)
    for a in axs[:,c]:
        for run,col in (('full_D8','#1f77b4'),('full_base','#2ca02c')):
            P=TR[run]; m=(abs(P[:,0]-x)<w)&(abs(P[:,1]-y)<w); a.plot(P[m,0],P[m,1],'.',ms=2.5,color=col)
        a.set_xlim(ext[:2]); a.set_ylim(ext[2:]); a.tick_params(labelsize=7)
fig.colorbar(im,ax=axs[0,:],shrink=0.8,label='높이 [m]')
fig.text(0.5,0.005,'점: 어젯밤 전체 주행 robot1 위치 (파랑 D8, 초록 base, 0.2 s 간격). 높이는 PhysX 광선 (완벽한 센서); 검정 = 100 (막힘), 분홍 = A* 가 몸 중심을 두지 않는 0.25 m',ha='center',fontsize=9)
plt.savefig('trav_zoom.png',dpi=85,bbox_inches='tight')
