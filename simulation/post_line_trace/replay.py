"""Render the plant-generated trajectory logs. Requires Pillow and ffmpeg."""
import argparse, bisect, json, math, subprocess
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
from sim import Field,COURSE,S,F,HALF,TRACK,RED_R
def main():
 ap=argparse.ArgumentParser();ap.add_argument('input',type=Path);ap.add_argument('output',type=Path);ap.add_argument('--speed',type=float,default=2.0);a=ap.parse_args()
 W,H,FPS=1600,900,24
 fontpath='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc';boldpath='/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
 fonts={n:ImageFont.truetype(fontpath,n) for n in (14,16,18,20,22,24,28,32)}
 bold={n:ImageFont.truetype(boldpath,n) for n in (18,20,22,24,28,32)}
 INK='#24334a';MUT='#65758b';BLUE='#246eb6';GREEN='#258a56';ORANGE='#d58916';B='#11a49a';D='#935ccc'
 palette={'red':'#dc4540','green':'#2aaa63','blue':'#3189c6','yellow':'#d7ab12'}
 def text(dr,xy,s,size=20,c=INK,anchor=None,b=False):dr.text(xy,s,font=(bold if b else fonts)[size],fill=c,anchor=anchor)
 def rr(dr,b,c,r=12,outline=None):dr.rounded_rectangle(b,r,fill=c,outline=outline,width=2)
 def arrow(dr,p,q,c,w=3):
  dr.line([p,q],fill=c,width=w)
  th=math.atan2(q[1]-p[1],q[0]-p[0]);h=9
  dr.polygon([q,(q[0]-h*math.cos(th-.55),q[1]-h*math.sin(th-.55)),(q[0]-h*math.cos(th+.55),q[1]-h*math.sin(th+.55))],fill=c)
 def circle(dr,p,r,c,outline=None,w=2):
  x,y=p;dr.ellipse((x-r,y-r,x+r,y+r),fill=c,outline=outline,width=w)
 rows={r:json.loads((a.input/f'{r}_000_trajectory.json').read_text()) for r in 'LR'}
 ts={r:[q['t'] for q in rows[r]] for r in rows}
 results=json.loads((a.input/'results.json').read_text());cases={r:next(i for i in results['cases'] if i['route']==r) for r in 'LR'}
 for r in 'LR':
  assert cases[r]['success'],f'{r} case not successful'
 duration=max(v[-1] for v in ts.values())
 bg=Image.new('RGB',(W,H),'#edf2f7');dr=ImageDraw.Draw(bg)
 text(dr,(32,14),'後半競技の後半｜閉ループシミュレーション',32,b=True)
 text(dr,(1568,26),f'{a.speed:g}倍速｜センサー前方 {cases["L"]["case"].get("sensor_forward",35):g} mm（仮）',20,MUT,'ra')
 PAL={'red':'#dc4540','green':'#2aaa63','blue':'#3189c6','yellow':'#d0a511'}
 maps={}
 for ri,r in enumerate('LR'):
  sf=cases[r]['case'].get('sensor_forward',35.);f=Field(r,sf);ox=52+ri*804;oy=132;sc=1.73/S
  def T(x,y,ox=ox,oy=oy,f=f):
   return (ox+(x+(39*S if f.route=='L' else 361*S))*sc,oy+(235*S-y)*sc)
  maps[r]=(f,T)
  rr(dr,(32+ri*804,83,780+ri*804,686),'white',18)
  text(dr,(52+ri*804,94),r+' コース',28,b=True)
  text(dr,(758+ri*804,102),'緑：実際の積分軌跡',18,MUT,'ra')
  # white/green local bounds. Coordinate conversion is from verified approximate map.
  def rect(x1,y1,x2,y2,col,outline=None):
   p=T(x1,y1);q=T(x2,y2);dr.rectangle((min(p[0],q[0]),min(p[1],q[1]),max(p[0],q[0]),max(p[1],q[1])),fill=col,outline=outline,width=2)
  s=f.side
  rect(-39*S*s,235*S,361*S*s,-77*S,'#27894d')
  rect(-30*S*s,217*S,361*S*s,-77*S,'#fafbf9')
  rect(30*S*s,-45*S,361*S*s,-77*S,'#27894d')
  b0,b1,b2,b3=f.goal_bounds;rect(b0,b2,b1,b3,'#cce6fa','#4b9bd7')
  for x in f.xs:dr.line([T(x,f.ys[0]),T(x,f.ys[-1])],fill='#1c2329',width=6)
  for y in f.ys:dr.line([T(f.xs[0],y),T(f.xs[-1],y)],fill='#1c2329',width=6)
  for x,y,col in f.markers:circle(dr,T(x,y),6,'#fff',PAL[col],3)
  dr.line([T(0,-77*S),T(0,-RED_R)],fill='#1d252b',width=7)
  circle(dr,T(0,0),RED_R*sc,'#fff','#d83e3d',4)
  text(dr,T(28*S*s,22*S),'赤丸',16,'#d83e3d','mm',True if False else False)
  text(dr,T(f.goal[0],f.goal[1]+50),'停止マス',16,'#225f9e','mm')
  for i,x in enumerate(sorted(f.xs,reverse=r=='R'),1):text(dr,T(x,f.ys[0]-55),str(i),18,MUT,'mm',True)
  for i,y in enumerate([54*S,119*S,184*S],1):text(dr,T(s*330*S,y),str(i),18,MUT,'mm',True)
 text(dr,(800,699),'青：機首   橙：進行方向   緑：真値軌跡   走行制御には真値を使用していません',18,MUT,'mm')
 for ri,r in enumerate('LR'):rr(dr,(32+ri*804,720,780+ri*804,870),'white',12)
 text(dr,(35,879),'暫定モデル：カラー校正値・差動二輪・モーター遅れ・IMU/車輪誤差。紙コップ接触力、実寸、実機性能は未検証。',14,MUT)
 def phase_jp(p):
  if p=='gyro_calibration':return '静止ジャイロ校正'
  if p=='entry_trace':return '赤丸直前のライントレース'
  if p=='pivot180':return '180°超信地旋回'
  if p=='reverse_trace':return '低速後退ライントレース'
  if p=='pivot90_grid':return '格子方向へ90°旋回'
  if p=='entry_clearance_bias':return '交点回避の試験案：内側へ5°'
  if p=='back_into_goal_column':return 'ゴール列へ後退'
  if p=='pivot90_goal':return 'ゴール方向へ90°旋回'
  if p=='back_into_goal':return '奥側黒線から後退'
  if p=='music':return 'ゴール内停止・音楽再生条件成立'
  if p.startswith(('x','y')):
   prefix='縦線' if p[0]=='x' else '横線'
   return prefix+p[1]+('：後退' if 'back' in p else '：停止・角度補正' if 'align' in p else '：再計測' if 'retry' in p else '：直進計測')
  return p
 def pose_at(r,t):
  arr=rows[r];j=min(bisect.bisect_right(ts[r],t)-1,len(arr)-1);j=max(0,j);p=arr[j].copy()
  if j+1<len(arr):
   q=arr[j+1];u=max(0,min(1,(t-p['t'])/(q['t']-p['t'])))
   for k in ('x','y','heading_deg'):p[k]+=(q[k]-p[k])*u
  return p,j
 def render(t):
  im=bg.copy();dr=ImageDraw.Draw(im)
  text(dr,(800,63),f'シミュレーション時刻 {min(t,duration):05.1f} s',18,MUT,'mm')
  for ri,r in enumerate('LR'):
   f,T=maps[r];p,j=pose_at(r,t);th=math.radians(p['heading_deg']);co,si=math.cos(th),math.sin(th)
   if j>1:dr.line([T(q['x'],q['y']) for q in rows[r][:j+1]],fill='#5cae8e',width=3)
   def V(fw,lat):return T(p['x']+fw*co-lat*si,p['y']+fw*si+lat*co)
   def poly(f1,l1,f2,l2,c,stroke):
    ps=[V(f1,l1),V(f1,l2),V(f2,l2),V(f2,l1)];dr.polygon(ps,fill=c);dr.line(ps+[ps[0]],fill=stroke,width=2)
   for lat in (-72,72):poly(-44,lat-12,44,lat+12,'#29364a','#142236')
   sf=cases[r]['case'].get('sensor_forward',35.)
   front=max(63.,sf+15.)
   poly(-68,-56,front,56,'#dae4ed','#52647a')
   poly(front-8,-46,front,46,'#397dc1','#205485')
   arrow(dr,V(-35,0),V(13,0),BLUE)
   for lat,k,c in ((HALF,'b',B),(-HALF,'d',D)):
    color='#d83d39' if p['red_'+k] else '#191919' if p[k]>.47 else c
    circle(dr,V(sf,lat),6,color,'white',1)
   if abs(p['v'])>3:
    z=1 if p['v']>0 else -1;arrow(dr,V(-35*z,-105),V(36*z,-105),ORANGE)
   text(dr,(49+ri*804,733),phase_jp(p['phase']),24,b=True)
   text(dr,(758+ri*804,736),f'縦 {p["nx"]}/4   横 {p["ny"]}/3',20,GREEN,'ra',True)
   text(dr,(50+ri*804,771),'B',18,B,b=True);text(dr,(85+ri*804,771),'D',18,D,b=True)
   text(dr,(119+ri*804,772),'直近1.5秒の正規化黒さ（表示20 Hz）',16,MUT)
   xx0=51+ri*804;xx1=760+ri*804;yy0=804;yy1=853
   for y in (yy0,yy1):dr.line([(xx0,y),(xx1,y)],fill='#dfe6eb',width=1)
   lo=max(0,j-30)
   for key,col in [('b',B),('d',D)]:
    ps=[(xx0+(q['t']-(p['t']-1.5))/1.5*(xx1-xx0),yy1-max(0,min(1.1,q[key]))*(yy1-yy0)/1.1) for q in rows[r][lo:j+1]]
    ps=[(max(xx0,min(xx1,x)),y) for x,y in ps]
    if len(ps)>1:dr.line(ps,fill=col,width=3)
  return im
 out=a.output
 render(duration).resize((1120,630)).save(out.with_suffix('.png'))
 cmd=['ffmpeg','-hide_banner','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s',f'{W}x{H}','-r',str(FPS),'-i','-','-c:v','libx264','-preset','fast','-crf','21','-pix_fmt','yuv420p','-movflags','+faststart',str(out)]
 proc=subprocess.Popen(cmd,stdin=subprocess.PIPE)
 for i in range(math.ceil((duration/a.speed+1.5)*FPS)):proc.stdin.write(render(min(duration,i/FPS*a.speed)).tobytes())
 proc.stdin.close()
 if proc.wait()!=0:raise RuntimeError('ffmpeg failed')
 print(out)
if __name__=='__main__':main()
