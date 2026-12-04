"""Local chat and live MuJoCo inspection console."""
import argparse
import getpass
import json
import os
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit,parse_qs


def conversation_history(prior):
    """Follow completed-session links so repeated reloads retain the conversation."""
    root=prior.resolve().parent
    current=prior.resolve()
    seen=set()
    segments=[]
    while current is not None:
        if current.parent!=root or current in seen:
            raise ValueError("续接会话目录无效或出现循环")
        seen.add(current)
        rows=[json.loads(line) for line in (current/"session.jsonl").read_text().splitlines()]
        segments.append([row["data"] for row in rows if row["kind"]=="对话"])
        links=[row["data"]["session"] for row in rows if row["kind"]=="续接已完成巡检"]
        current=(root/links[-1]).resolve() if links else None
    return [message for segment in reversed(segments) for message in segment]


def server(patrol,port):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args):pass

        def send(self,data,typ="application/json",status=200):
            if typ=="application/json":data=json.dumps(data,ensure_ascii=False).encode()
            self.send_response(status)
            self.send_header("Content-Type",typ)
            self.send_header("Content-Length",str(len(data)))
            self.send_header("Cache-Control","no-store")
            self.end_headers()
            try:self.wfile.write(data)
            except (BrokenPipeError,ConnectionResetError):pass

        def do_GET(self):
            url=urlsplit(self.path)
            if url.path=="/":
                self.send(Path(__file__).with_name("patrol.html").read_bytes(),"text/html; charset=utf-8")
            elif url.path=="/state":
                try:after=max(0,int(parse_qs(url.query).get("after",["0"])[0]))
                except ValueError:return self.send_error(400)
                self.send(patrol.snapshot(after))
            elif url.path.startswith("/frame/"):
                frame=patrol.w.frames.get(url.path.rsplit("/",1)[-1])
                if frame:self.send(frame["jpeg"],"image/jpeg")
                else:self.send_error(503)
            elif url.path.startswith("/artifact/"):
                name=url.path[len("/artifact/"):]
                if Path(name).name!=name or not name.endswith(".jpg"):return self.send_error(404)
                path=patrol.dir/name
                if not path.exists() and getattr(patrol,"previous_dir",None):path=patrol.previous_dir/name
                if path.is_file():self.send(path.read_bytes(),"image/jpeg")
                else:self.send_error(404)
            else:self.send_error(404)

        def do_POST(self):
            host=self.headers.get("Host")
            if host not in (f"127.0.0.1:{port}",f"localhost:{port}") or self.headers.get("Origin") not in (None,"http://"+host):
                return self.send_error(403)
            if self.path=="/stop":
                patrol.stop()
            elif self.path=="/layout":
                try:patrol.shuffle_layout()
                except ValueError as exc:return self.send({"error":str(exc)},status=409)
            elif self.path=="/chat":
                try:
                    size=int(self.headers.get("Content-Length",0))
                    if not 0<size<=20000:raise ValueError("指令大小不合法")
                    patrol.submit(json.loads(self.rfile.read(size))["text"])
                except (KeyError,ValueError,AttributeError,TypeError) as exc:return self.send({"error":str(exc)},status=400)
            else:return self.send_error(404)
            self.send({"accepted":True},status=202)
    return ThreadingHTTPServer(("127.0.0.1",port),Handler)

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--directory",required=True,help="Session data and persistent custom skills")
    p.add_argument("--continue-from",type=Path,help="Carry an idle, completed patrol and its settled world into this session")
    p.add_argument("--layout-seed",type=int,help="复现一组场内障碍的位置")
    p.add_argument("--port",type=int,default=8917)
    p.add_argument("--speed",type=float,default=0,help="0 steps on demand; positive values step continuously")
    p.add_argument("--without-meter",action="store_true",help="隐藏内置读表能力，保留技能研发和独立验收")
    p.add_argument("--faults",action="store_true")
    args=p.parse_args()
    if not os.environ.get("KIMI_API_KEY"):
        os.environ["KIMI_API_KEY"]=getpass.getpass("Kimi API key: ")
    os.environ.setdefault("MUJOCO_GL","egl")
    from .world import World
    from .patrol import Patrol
    directory=Path(args.directory)
    from uuid import uuid4
    run=directory/(time.strftime("%Y%m%d-%H%M%S")+"-"+uuid4().hex[:6])
    w=World(run,speed=args.speed,patrol_obstacles=3)
    w.stop_requested=False
    prior=None
    if args.continue_from:
        prior=args.continue_from.resolve()
        if prior.parent!=directory.resolve():raise ValueError("续接目录需要在当前工作空间内")
        history=[json.loads(line) for line in (prior/"session.jsonl").read_text().splitlines()]
        revisions=[row["data"] for row in history if row["kind"]=="任务修订"]
        completions=[row["data"] for row in history if row["kind"]=="巡检完成"]
        if revisions and (not completions or revisions[-1]["patrol"]!=completions[-1]["id"]):
            raise ValueError("只能续接已经结束的巡检")
        snapshots=sorted(prior.glob("*-physics.npz"),key=lambda path:path.stat().st_mtime_ns)
        if snapshots:
            import numpy as np
            import mujoco
            with np.load(snapshots[-1]) as saved, w.lock:
                w.data.qpos[:]=saved["qpos"]
                w.data.qvel[:]=saved["qvel"]
                w.data.ctrl[:]=saved["ctrl"]
                w.data.time=float(saved["sim_time"])
                mujoco.mj_forward(w.model,w.data)
            w.advance(.25)
    session=Patrol(w,run,directory/"skills.json",faults=args.faults,layout_seed=args.layout_seed,without_meter=args.without_meter)
    if prior:
        session.previous_dir=prior
        session.messages=conversation_history(prior)
        if completions:
            session.history.append(completions[-1])
            session.last_departure=revisions[-1]["origin"]
        session.event("续接已完成巡检",{"session":prior.name,"messages":len(session.messages),
                                        "valve_angle_deg":w.state()["valve_angle_deg"]})
    http=server(session,args.port)
    print(f"Patrol console: http://127.0.0.1:{args.port}/",flush=True)
    try:http.serve_forever()
    finally:
        session.stop()
        http.server_close()
        w.close()

if __name__=="__main__":main()
