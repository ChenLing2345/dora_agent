import json, sys
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from matplotlib import font_manager
font = next((f.name for f in font_manager.fontManager.ttflist if 'Noto Sans CJK' in f.name),'DejaVu Sans')
plt.rcParams.update({'font.family':font,'axes.unicode_minus':False})
if len(sys.argv)!=2:
    raise SystemExit('usage: python plot_navigation.py RUN_DIRECTORY')
directory=Path(sys.argv[1])
world=ET.parse(directory/'scene.xml').find('worldbody')
events=[json.loads(line) for line in (directory/'physics-events.jsonl').read_text().splitlines()]
fig,ax=plt.subplots(figsize=(9,8))
for g in world.findall('geom'):
    if g.get('name') and g.get('type')=='box' and (g.get('name').endswith(('_shelf','_partition','_boundary','_table'))):
        x,y,_=map(float,g.get('pos').split());hx,hy,_=map(float,g.get('size').split())
        ax.add_patch(Rectangle((x-hx,y-hy),2*hx,2*hy,color='#ba9468' if 'table' in g.get('name') else '#63717c'))
        if 'table' in g.get('name'):
            ax.text(x,y+.26,{'point1':'1 开阀','point2':'2 读表','point3':'3 抓取','point4':'4 放置'}[g.get('name').split('_')[0]],ha='center',fontsize=12)
block=next((e for e in events if e['event']=='故障注入：通道出现实体障碍物'),None)
if block:
    bx,by=block.get('center',(-1.28,-1.55))
    ax.add_patch(Rectangle((bx-.14,by-.18),.28,.36,color='#e34b52',label='临时路障'))
colors=iter(['#ed8730','#2277bb','#8153b3','#25916c','#424551'])
metrics=[]
for e in events:
    if 'trace' not in e: continue
    pts=np.array(e['trace']);name=e.get('waypoint','stop')
    color=next(colors) if name!='stop' else '#e34b52'
    label={'point1':'去阀门','point2':'去仪表','point3':'去工具架','point4':'去放置篮','start':'返回起点','stop':'遇障停车'}[name]
    ax.plot(*pts.T,lw=2,alpha=.88,color=color,label=label)
    if name=='stop':
        ax.scatter(*pts[-1],color=color,s=60,marker='x',zorder=8)
    j=len(pts)//2
    if len(pts)>2:ax.annotate('',xy=pts[j+1],xytext=pts[j-1],arrowprops=dict(arrowstyle='->',color=color,lw=2))
    metrics.append(dict(leg=name,travel_m=float(np.linalg.norm(np.diff(pts,axis=0),axis=1).sum()),chord_m=float(np.linalg.norm(pts[-1]-pts[0]))))
sx,sy,_=map(float,world.find("body[@name='mobile']").get('pos').split())
ax.scatter(sx,sy,c='black',s=60,marker='*');ax.text(sx-.18,sy-.26,'起点')
ax.set(xlabel='x (m)',ylabel='y (m)',title='四工位任务 · 底盘实测轨迹',aspect='equal',xlim=(-2.9,2.9),ylim=(-2.75,2.9))
ax.legend(loc='upper center',bbox_to_anchor=(.5,-.09),ncol=4,frameon=False);ax.grid(alpha=.12)
fig.tight_layout();fig.savefig(directory/'navigation.png',dpi=150)
(directory/'route-distances.json').write_text(json.dumps(metrics,indent=2))
print(metrics)
