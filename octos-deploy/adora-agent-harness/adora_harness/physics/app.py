"""Visible, local-only MuJoCo mission UI. All robot commands stay in simulation."""
import argparse,json,threading,time,os
from pathlib import Path
from http.server import ThreadingHTTPServer,BaseHTTPRequestHandler

PAGE=r'''<!doctype html><meta charset="utf-8"><title>Adora · MuJoCo 物理仿真</title>
<style>body{background:#101924;color:#e6eef7;font:16px system-ui;margin:24px}h1{font-size:24px;margin:0 0 12px}small{color:#98afc5}.grid{display:grid;grid-template-columns:minmax(0,4fr) minmax(190px,1fr);gap:16px}img{width:100%;border-radius:10px;background:#1b2938}article{background:#1b2938;padding:14px;border-radius:12px}h2{font-size:17px;margin:0 0 10px}pre{white-space:pre-wrap;font-size:13px;max-height:240px;overflow:auto}.badge{background:#17625c;padding:6px 12px;border-radius:20px}button{padding:8px 15px;margin:5px;background:#c15d42;color:white;border:0;border-radius:6px}.numbers{display:flex;gap:25px;margin:15px 0}video{width:100%}</style>
<h1>Adora · Kimi 自主任务 / MuJoCo 物理仿真</h1><small>同一个物理世界：动力学、碰撞、关节反馈、胸口相机与腕部 RGB-D。所有动作均在仿真内。</small>
<div class="numbers"><span class="badge" id="status">连接中</span><span id="phase"></span><span id="clock"></span></div>
<div class="grid"><article><h2>全场画面</h2><div style="position:relative"><img id="overview"><canvas width="240" height="240" id="map" aria-label="导航地图：蓝色路线、绿色底盘、金色雷达回波" style="position:absolute;right:1%;top:1%;width:21%;background:#142632e8;border-radius:8px"></canvas></div><div id="metrics"></div><button onclick="fetch('/stop',{method:'POST'})">停止仿真任务</button><a href="/recording.mp4" style="color:#80d5ef">查看运行录像</a></article>
<article><h2>胸口相机 RGB</h2><img id="chest"><h2>腕部相机 RGB（控制同时读取深度）</h2><img id="wrist"></article>
<article><h2>Agent 决策、故障和恢复</h2><pre id="events"></pre></article><article><h2>物理反馈</h2><pre id="feedback"></pre></article></div>
<script>
let route=[];
function drawMap(s){
 const ctx=document.getElementById('map').getContext('2d');
 ctx.clearRect(0,0,240,240);
 const px=x=>120+40*x, py=y=>120-40*y;
 for(const e of s.events)if(e.event==='navigation_path')route=e.route;
 ctx.strokeStyle='#75cbff';ctx.lineWidth=2;ctx.beginPath();
 route.forEach(([x,y],i)=>i?ctx.lineTo(px(x),py(y)):ctx.moveTo(px(x),py(y)));ctx.stroke();
 ctx.fillStyle='#ffd98a';
 for(const [x,y] of s.lidar_points||[])ctx.fillRect(px(x),py(y),2,2);
 ctx.beginPath();ctx.fillStyle='#69e8ae';ctx.arc(px(s.base[0]),py(s.base[1]),4,0,Math.PI*2);ctx.fill();
}
async function refresh(){try{let s=await(await fetch('/state')).json();if(s.replay){location.reload();return}drawMap(s);statusEl.textContent=s.status;document.getElementById('phase').textContent=s.phase;document.getElementById('clock').textContent='仿真时间 '+s.sim_time.toFixed(1)+' s';document.getElementById('feedback').textContent=JSON.stringify({底盘:s.base,阀门角度:s.valve_angle_deg,螺丝刀位置:s.object_position,夹爪:s.gripper},null,2);document.getElementById('events').textContent=s.events.map(e=>e.event+' '+JSON.stringify(Object.fromEntries(Object.entries(e).filter(([k])=>!['event','at','sim_time','trace','route'].includes(k))))).join('\n');for(let c of ['overview','chest','wrist'])document.getElementById(c).src='/frame/'+c+'.jpg?t='+Date.now()}catch(e){document.getElementById('phase').textContent='等待仿真进程…'}}let statusEl=document.getElementById('status');setInterval(refresh,600);refresh();</script>'''


REPLAY_PAGE=r'''<!doctype html><meta charset="utf-8"><title>Adora · Kimi 物理仿真录像</title>
<style>body{background:#101924;color:#e6eef7;font:16px system-ui;max-width:1200px;margin:24px auto;padding:0 20px}h1{font-size:24px}video{width:100%;border-radius:12px}pre{white-space:pre-wrap;max-height:260px;overflow:auto;background:#1b2938;padding:16px}small{color:#98afc5}a{color:#80d5ef}</style>
<h1 id="run-title">MuJoCo 任务回放</h1>
<p>导航 → 开阀 → 读表 → 抓取与放置 → 返回起点 → 机械臂和腕部复位</p>
<small>这是已完成实验的录制回放。画面来自同一物理世界：左侧为全场，右上为胸口相机，右中为腕部相机。</small>
<div style="position:relative"><video controls autoplay muted playsinline src="/recording.mp4"></video>
<img src="/navigation.png" alt="本轮底盘轨迹总览" style="position:absolute;right:1%;top:1%;width:20%;pointer-events:none" onerror="this.hidden=true"></div>
<p id="result"></p><h2>这一轮的实际事件</h2><pre id="events"></pre>
<script>fetch('/state').then(r=>r.json()).then(s=>{document.getElementById('run-title').textContent=(s.planner==='kimi'?'Kimi':'控制器回归')+' · MuJoCo 任务回放';document.getElementById('result').textContent='结果 '+s.status+'；阀门 '+s.valve_angle_deg.toFixed(2)+'°；最终底盘位置 '+s.base.map(x=>x.toFixed(3)).join(', ');document.getElementById('events').textContent=s.events.map(e=>'t='+e.sim_time.toFixed(1)+'s '+e.event+' '+JSON.stringify(Object.fromEntries(Object.entries(e).filter(([k])=>!['event','at','sim_time','trace','route'].includes(k))))).join('\n')})</script>'''

class Replay:
    def __init__(self,directory):
        self.directory=Path(directory);self.stop_requested=False;self.replay=True;self.frames={}
        self.result=json.loads((self.directory/'mission-result.json').read_text())
    def state(self):
        state=dict(self.result['physics']);state['status']=self.result['state']['status'];state['phase']='已完成实验回放';state['planner']=self.result['planner'];state['replay']=True
        state['events']=[json.loads(line) for line in (self.directory/'physics-events.jsonl').read_text().splitlines()]
        return state
    def close(self):pass

def serve(world,port):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args):pass
        def do_GET(self):
            world=self.server.world
            path=self.path.split('?')[0]
            if path=='/':data=(REPLAY_PAGE if getattr(world,'replay',False) else PAGE).encode();mime='text/html; charset=utf-8'
            elif path=='/state':data=json.dumps(world.state(),ensure_ascii=False).encode();mime='application/json'
            elif path.startswith('/frame/'):
                name=path.split('/')[-1].split('.')[0];f=world.frames.get(name)
                if not f:self.send_error(503);return
                data=f['jpeg'];mime='image/jpeg'
            elif path=='/navigation.png' and (world.directory/'navigation.png').is_file():
                data=(world.directory/'navigation.png').read_bytes();mime='image/png'
            elif path=='/recording.mp4' and (world.directory/'recording.mp4').exists():
                data=(world.directory/'recording.mp4').read_bytes();mime='video/mp4'
            else:self.send_error(404);return
            self.send_response(200);self.send_header('Content-Type',mime);self.send_header('Cache-Control','no-store');self.send_header('Content-Length',str(len(data)));self.end_headers();self.wfile.write(data)
        def do_POST(self):
            world=self.server.world
            if self.path=='/stop':world.stop_requested=True;getattr(world,'request_stop',lambda:None)() if callable(getattr(world,'request_stop',None)) else None;self.send_response(200);self.end_headers();self.wfile.write(b'{"stop_requested":true}')
            else:self.send_error(404)
    server=ThreadingHTTPServer(('127.0.0.1',port),Handler)
    server.world=world
    threading.Thread(target=server.serve_forever,daemon=True).start();return server

def main():
    p=argparse.ArgumentParser();p.add_argument('--directory',required=True);p.add_argument('--port',type=int,default=8895);p.add_argument('--speed',type=float,default=1);p.add_argument('--preview',action='store_true');p.add_argument('--replay',action='store_true');p.add_argument('--exit-after-mission',action='store_true');p.add_argument('--faults',action='store_true');p.add_argument('--planner',choices=['kimi','fixture'],default='kimi')
    p.add_argument('--obstacle-seed',type=int,help='Replay a particular random obstacle placement')
    p.add_argument('--no-obstacle',action='store_true',help='Run without a temporary obstacle')
    p.add_argument('--obstacle-leg',choices=('point1','point4'),default='point1',help='Inject the temporary blocker en route to the valve or while carrying to the basket')
    p.add_argument('--manipulation',choices=('geometry','vla','wam'),default='geometry',help='Pick/place action provider')
    p.add_argument('--policy-url',help='Complete HTTP inference endpoint for the selected action provider')
    p.add_argument('--dock-seed',type=int,help='Perturb tool and basket docking positions by up to 6 mm per horizontal axis')
    args=p.parse_args()
    if args.manipulation!='geometry' and not args.policy_url:
        p.error('--policy-url is required for vla/wam')
    os.environ.setdefault('MUJOCO_GL','egl')
    if args.replay:
        world=Replay(args.directory);server=serve(world,args.port)
        print('Replay: http://127.0.0.1:%s'%args.port,flush=True)
        try:
            while not world.stop_requested:time.sleep(.1)
        finally:server.shutdown()
        return
    if args.dock_seed is not None:
        from .scene import shift_docks, offsets
        shift_docks(offsets(args.dock_seed))
    from .world import World
    world=World(args.directory,speed=args.speed);world.stop_requested=False;server=serve(world,args.port)
    print('Visualization: http://127.0.0.1:%s'%args.port,flush=True)
    try:
        if args.preview:
            while not world.stop_requested:world.advance(.02)
        else:
            from .mission import run_mission
            run_mission(world,args)
            if not args.exit_after_mission and not world.stop_requested:
                replay = Replay(args.directory)
                server.world = replay
                world.close()
                world = replay
                while not replay.stop_requested:
                    time.sleep(.2)
    except InterruptedError:
        if not world.stop_requested:raise
    finally:world.close();server.shutdown()

if __name__=='__main__':main()
