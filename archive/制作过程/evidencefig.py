from pathlib import Path
from reportlab.pdfgen import canvas
from reportlab.lib.utils import ImageReader
from PIL import Image
import json,csv,statistics as st
root=Path('DL_CAR');base=root/'data/recognition';fig=root/'report/figures';fig.mkdir(exist_ok=True)
def load(f):return json.loads(f.read_text(encoding='utf8'))
def annotated(c,f,x,y,w,h,b):
 im=Image.open(f).convert('L');c.drawImage(ImageReader(im),x,y,w,h)
 l,t,r,bt=b['bbox'];sx=w/im.width;sy=h/im.height
 for val,width in ((0,2.8),(1,1.2)):
  c.setStrokeGray(val);c.setLineWidth(width);c.rect(x+l*sx,y+h-bt*sy,(r-l)*sx,(bt-t)*sy)
 label=f"bottle  {b['confidence']:.4f}";c.setFillGray(0);c.rect(x+l*sx-1,y+h-t*sy,68,13,stroke=0,fill=1);c.setFillGray(1);c.setFont('Helvetica-Bold',9);c.drawString(x+l*sx+2,y+h-t*sy+3,label)
c=canvas.Canvas(str(fig/'recognition.pdf'),pagesize=(480,176))
annotated(c,base/'photo.jpg',0,0,234,175.5,dict(bbox=[246,257,292,375],confidence=.6454))
r=load(base/'E05_table_run1/result.json')['confirmed'];row=next(a for a in load(base/'E05_table_run1/frames.json') if a['ns']==r['stamp_ns'])
print(row)
annotated(c,base/'E05_table_run1'/f"{row['ns']}.jpg",246,0,234,175.5,row['bottles'][0]);c.save()
def plot(name,points,xmax,ymin,ymax,xticks,yticks,labels):
 c=canvas.Canvas(str(fig/(name+'.pdf')),pagesize=(480,137));c.setFont('Helvetica',9)
 def xx(t):return 28+436*t/xmax
 def yy(v):return 18+(v-ymin)*101/(ymax-ymin)
 for y in yticks:
  c.setLineWidth(.35);c.setStrokeGray(.7);c.line(28,yy(y),464,yy(y));c.drawRightString(23,yy(y)-3,str(y))
 for x in xticks:c.drawCentredString(xx(x),4,str(x))
 c.setStrokeGray(0);c.setLineWidth(1.05);p=c.beginPath();p.moveTo(xx(points[0][0]),yy(points[0][1]))
 for t,v in points[1:]:p.lineTo(xx(t),yy(v))
 c.drawPath(p);c.setFont('Helvetica-Bold',9)
 for t,v,caption,dx,dy in labels:
  c.circle(xx(t),yy(v),2,fill=1);c.drawString(xx(t)+dx,yy(v)+dy,caption)
 c.save()
a=list(csv.DictReader((root/'data/trial/frames.csv').open(encoding='utf-8-sig')))
v=[((int(r['source_ns'])-int(a[0]['source_ns']))/1e9,float(r['max_bottle_confidence']))for r in a]
plot('confidence',v,96,.5,.9,list(range(0,97,8)),[.5,.6,.7,.8,.9],[(*v[207],'#208   0.5404',8,1)])
d=list(csv.DictReader((root/'data/robot/elbow-continuous.tsv').open(),delimiter='\t'));p=[(float(r['t']),float(r['deg']))for r in d]
plot('elbow',p,23,0,20,[0,3,6,9,12,15,18,21,23],[0,5,10,15,20],[(5.8452,16.2598,'16.26',-12,6),(*p[-1],'15.91',-28,6)])
print('peak',max(p,key=lambda k:k[1]))
for f in sorted(base.glob('E05*/frames.json')):
 a=load(f);print(f.parent.name,st.median([r['latency_ms']for r in a]),st.median([b['confidence'] for r in a for b in r['bottles']]))
print('reading',[(k,v['mode'],v['position']) for k,v in load(root/'data/robot/readback.json')['rounds'][0].items()])
