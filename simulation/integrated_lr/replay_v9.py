"""Render actual sampled host trajectories; no invented motion or audio."""
import argparse,json,math,subprocess
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont
a=argparse.ArgumentParser()
a.add_argument('--suite',type=Path,required=True);a.add_argument('--candidate',default='ported-v9-fused:baseline');a.add_argument('--profile',default='lap-gyro-low');a.add_argument('--disturbance',default='real_d');a.add_argument('--output',type=Path,required=True);o=a.parse_args()
W,H=1320,956; SCALE=1.04; FPS=25; PLAY=5
fontpath='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
boldpath='/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
def f(n,b=False):return ImageFont.truetype(boldpath if b else fontpath,n,index=0)
F={n:f(n) for n in (15,17,19,21,23,25,28)}; F[32]=f(32,True)
base=Image.open(o.suite/'course.png').convert('RGB')
stage_labels={'red1_detected':'赤検知','red1_stopped':'赤丸で停止','pivot180':'180° 超信地旋回','reverse_trace':'低速バックトレース','red2_stopped':'赤再検知・停止','pivot90_grid':'格子方向へ90°旋回','entry_recovery_back':'格子進入位置の補正','entry_shift_interior':'格子進入位置の補正','entry_shift_restore':'格子進入位置の補正','entry_shift_turn':'格子進入位置の補正','x_measure':'横断線計測（4本）','x_remeasure':'横断線再計測','retry_back':'後退して再計測準備','retry_align':'停止・姿勢補正旋回','cross_accepted':'黒線受理','back_into_goal_column':'後退・ゴール方向準備','pivot90_goal':'ゴール方向へ90°旋回','y_measure':'横断線計測（3本）','y_remeasure':'横断線再計測','back_into_goal':'ゴール枠内に後退','complete':'完走','music':'完走'}
data=[]
for i,r in enumerate('LR'):
 p=o.suite/o.candidate/o.profile/f'{r}_80_80_{o.disturbance}'
 j=json.loads(p.with_suffix('.json').read_text()); z=np.genfromtxt(p.with_suffix('.csv'),delimiter=',',skip_header=1)
 assert j['success']; end=j['result']['time']; offset=j['stages'][-1]['time_us']/1e6-end
 z[:,0]=z[:,0]/1e6-offset; z[:,3]=np.unwrap(z[:,3]); stages=[(s['time_us']/1e6-offset,s) for s in j['stages'] if s['stage']!='gyro_recalibrated']
 data.append((r,j,z,stages,end,j['red']['time_us']/1e6-offset))
canvas=Image.new('RGB',(W,H),'#101c2c');d=ImageDraw.Draw(canvas)
d.text((36,14),'L/R 統合走行シミュレーション  V9',font=F[32],fill='#f5f8fd')
d.text((36,60),'実機ログ由来の外乱モデル  |  80 mm前方・24 mm間隔  |  実軌跡を5倍速再生',font=F[19],fill='#b9cbda')
panel=[]
for i,(r,j,z,stages,end,red) in enumerate(data):
 x0=25+i*650; y0=134; bw=550; bh=748
 d.rounded_rectangle((x0,99,x0+620,935),radius=14,fill='#1b2d42')
 d.text((x0+18,106),f'{r} コース',font=F[23],fill='#fff')
 d.text((x0+300,109),'前半軌跡:橙  格子軌跡:青',font=F[17],fill='#dbe8f2')
 bx=x0+35; by=144
 crop=base.crop((i*529,0,(i+1)*529,719)).resize((round(529*SCALE),round(719*SCALE)),Image.Resampling.LANCZOS)
 # Goal region indicated as a light border, using the actual course cell (not result coordinate).
 cd=ImageDraw.Draw(crop)
 gx=(304 if i==0 else 684-529)*SCALE;gy=51*SCALE
 if i==1:gx=(684-529)*SCALE
 cd.rectangle((gx+3,gy+3,gx+67*SCALE-3,gy+67*SCALE-3),outline='#45ab67',width=3)
 canvas.paste(crop,(bx,by))
 panel.append((bx,by,x0))
dur=max(t[4] for t in data)
def fmt(t):return f'{t:05.1f} s'
def drawframe(t):
 im=canvas.copy();dd=ImageDraw.Draw(im)
 for i,(r,j,z,stages,end,red) in enumerate(data):
  bx,by,x0=panel[i]; now=min(t,end)
  def mp(x,y):return bx+(x-i*529)*SCALE,by+y*SCALE
  def xy(f,l,x,y,th):return mp(x+(f*math.cos(th)-l*math.sin(th))/4,y-(f*math.sin(th)+l*math.cos(th))/4)
  iend=np.searchsorted(z[:,0],now,side='right');i0=np.searchsorted(z[:,0],0)
  front=z[i0:min(iend,np.searchsorted(z[:,0],red)),:][::3]
  post=z[max(i0,np.searchsorted(z[:,0],red)-1):iend,:][::3] if now>=red else []
  for rows,col in [(front,'#d9811d'),(post,'#2395d2')]:
   if len(rows)>1:dd.line([mp(row[1],row[2]) for row in rows],fill=col,width=2)
  vals=[float(np.interp(now,z[:,0],z[:,k])) for k in range(1,8)];x,y,th,vl,vr,B,D=vals
  def poly(a,b,c,e,color,outline):
   dd.polygon([xy(f,l,x,y,th) for f,l in [(a,c),(b,c),(b,e),(a,e)]],fill=color,outline=outline,width=2)
  poly(-68,100,-56,56,'#b9c9db','#3b5065')
  poly(-44,44,-84,-60,'#263745','#101824');poly(-44,44,60,84,'#263745','#101824')
  for side,v in [(12,B),(-12,D)]:
   poly(68,92,side-11.8,side+11.8,'#e9eef3','#34485b')
   k=xy(80,side,x,y,th);g=max(0,min(255,int(v*2.55)))
   dd.ellipse((k[0]-3,k[1]-3,k[0]+3,k[1]+3),fill=(g,g,g),outline='#526075')
  p0=xy(-35,0,x,y,th);p1=xy(54,0,x,y,th);dd.line([p0,p1],fill='#273e62',width=3)
  dd.polygon([p1,xy(37,11,x,y,th),xy(37,-11,x,y,th)],fill='#273e62')
  s=None
  for tt,ss in stages:
   if tt>now:break
   s=ss
  label=stage_labels.get(s['stage'],'格子走行') if s else 'ライントレース'
  speed=abs((vl+vr)/2)*math.pi*88/360
  nx,ny=(s['x_count'],s['y_count']) if s else (0,0)
  dd.text((x0+18,904),f'{fmt(now)}   {label}',font=F[19],fill='#82e3b1' if now>=end else '#ffffff')
  dd.text((x0+340,906),f'{speed:5.1f} mm/s   {nx}/4・{ny}/3',font=F[17],fill='#cadbea')
 return im
cmd=['ffmpeg','-y','-hide_banner','-loglevel','warning','-f','rawvideo','-pix_fmt','rgb24','-s',f'{W}x{H}','-r',str(FPS),'-i','-','-an','-c:v','libx264','-preset','fast','-crf','21','-pix_fmt','yuv420p','-movflags','+faststart',str(o.output)]
proc=subprocess.Popen(cmd,stdin=subprocess.PIPE)
for frame in range(round((dur/PLAY+1.5)*FPS)):
 t=min(frame/FPS*PLAY,dur)
 im=drawframe(t)
 if frame==int(dur/PLAY*FPS*.68):im.save('/tmp/v9-video-check.png')
 proc.stdin.write(im.tobytes())
proc.stdin.close();assert proc.wait()==0
