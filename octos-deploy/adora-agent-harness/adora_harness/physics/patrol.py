"""Interactive, revision-aware patrol session over the physical skills and durable LangGraph executor."""
import base64
import json
import os
import threading
import time
import uuid
from collections import deque
from dataclasses import asdict
from pathlib import Path

import mujoco
import numpy as np
from jsonschema import validate, ValidationError

from ..contracts import Mission, Step
from ..runtime import Harness
from .mission import PhysicalBackend, VisualKimi
from .patrol_program import BASIC, CAPABILITIES, COMMAND, JOBS, STATIONS, expand, tools, validate_name
from .scene import WAYPOINTS, WALLS, STATIONS as FIXTURES
from .vision_skill import check_spec
from .skill_lab import propose, calibration_frames, fit_candidate, score

SYSTEM = """你是 MuJoCo 巡检车的任务编译器。用 patrol_command 函数回应中文对话。
地点名称、别名和实际坐标见 locations。仅要求前往某操作区域时使用 visit，不擅自执行该区域的抓取或操作。
用户查询进度、结果、位置、技能或原理时用 chat，依据输入中的实际测量回答。
动作要求用 task，program 为新指令要求的目标，保留用户顺序；不用重复旧任务和手动添加途经导航。
visit/photo 的 station 为 valve/meter/driver/basket/home/here。可用的读数技能自带读数及证据照片。
用户描述结果即可。结合当前指令、历史所指设备和 capabilities 推断实体与期望状态，历史中旧能力描述以当前目录为准。
例如关闭/关上/截断这路供给均可提交 {"skill":"set_state","object":"valve","target_state":"closed"}；恢复通流对应 open。
只查询或检查状态用 inspect_valve。set_state 自带到站后观测与条件判断，已达目标时直接复验。
取放要 pick 再 place。用户明确要求返航才填 finish=home，并用 finish_quote 逐字摘录本条指令中的返航要求；
若用户只请求返航，用 visit(home) 并提供 finish_quote，同时省略 finish 避免重复。默认完成后原地等待。未要求返航时不要生成 visit(home)。
追加任务未指定终点时省略 finish，保留原决定。所有任务都有物理验收。
当用户要执行某个未注册的可复用操作、且它可以拆成已有技能时，选 learn_recipe，填 name、description、program；它会先实际执行和验收各步，成功才登记。
仅编写已有能力的组合可用 define，name 为英文标识，description 中文，program 是由基础技能组成的声明式程序；
仅定义用 run=false，要求立即测试/执行用 run=true。调用已有技能用 task 和其注册名。
若用户要写新的颜色检测、颜色占比等视觉算法，用 define_vision 编写可执行像素程序。
vision_json 填 JSON 字符串，包含 camera(chest或wrist)、roi(归一化[x0,y0,x1,y1])、mask(RGB数组表达式，例如 (r > 100) & (r > 1.5*g))、min_fraction(0到1之间的非零阈值)、tests(如 [{"rgb":[240,30,20],"match":true},{"rgb":[60,60,60],"match":false}])；另填 name/description/station/run。调用新视觉技能用它的英文标识。输出为实际像素占比和比较结果。只在颜色特征足以支持时使用。
支持的观察条件是 valve_not_open/valve_open/valve_closed/valve_not_closed，需要同一程序中先 inspect_valve。
根据当前公开技能表择优复用已有技能。缺少高层动作时，优先尝试组合现有技能；缺少可从相机推导的新颜色测量时，自行 define_vision 并 run=true。
若任务需要仪表数值，内置读表已禁用且没有合适注册技能，主动提交 task 的 program=[{"skill":"learn_measurement","station":"meter"}]。这会到现场采图、编写和测试新技能。已有适用注册技能时直接提交其名字。仅查询能力时仍用 chat。其他缺少观测或验收的要求应说明具体缺口。
恢复暂停的任务用 resume；取消当前剩余任务用 cancel。只调用一次函数，参数用 JSON。
优先返回 API 工具调用；若接口以普通文本返回，必须是符合 patrol_command 参数定义的完整 JSON 对象，不加解释文字。"""

class CommandInterpretationError(ValueError):
    """No executable command after bounded model-side repair."""


def decode_command(message):
    calls=message.get("tool_calls") or []
    if calls:
        if len(calls)!=1 or calls[0]["function"]["name"]!="patrol_command":
            raise ValueError("请只调用一次 patrol_command，多个步骤放在它的 program 数组中")
        return json.loads(calls[0]["function"]["arguments"]), "tool_call"
    # Some compatible endpoints return the complete command as text. Validate it
    # identically below; never extract fragments or infer executable prose here.
    content=(message.get("content") or "").strip()
    if content.startswith("```json\n") and content.endswith("\n```"):
        content=content[8:-4].strip()
    elif content.startswith("```\n") and content.endswith("\n```"):
        content=content[4:-4].strip()
    try:
        return json.loads(content), "json_content"
    except ValueError as exc:
        raise ValueError("回复没有工具调用或完整任务 JSON；请调用 patrol_command，不要只描述计划") from exc


class TracedKimi(VisualKimi):
    def __init__(self, world, emit):
        super().__init__(world)
        self.emit=emit
        self.explain_choice=True
        self.client.event_hooks={"request":[self.request_log],"response":[self.response_log]}

    def request_log(self, request):
        payload=json.loads(request.content)
        ident=uuid.uuid4().hex[:12]
        request.extensions["trace_id"]=ident
        for msg in payload["messages"]:
            if isinstance(msg["content"],list):
                for i,part in enumerate(msg["content"]):
                    if part["type"]=="image_url":
                        name=f"kimi-{ident}-{i}.jpg"
                        (self.world.directory/name).write_bytes(base64.b64decode(part["image_url"]["url"].split(",",1)[1]))
                        part["image_url"]["url"]="/artifact/"+name
        self.emit("Kimi 请求",{"id":ident,"model":self.model,"endpoint":str(request.url),"body":payload})

    def response_log(self,response):
        response.read()
        body=response.json()
        msg=(body.get("choices") or [{}])[0].get("message",{})
        self.last_request_id=response.request.extensions["trace_id"]
        self.emit("Kimi 返回",{"id":response.request.extensions["trace_id"],"http":response.status_code,
                             "calls":msg.get("tool_calls",[]),"content":msg.get("content"),"error":body.get("error")})

    def choose(self,context,allowed):
        for attempt in range(3):
            try:
                return super().choose(context,allowed)
            except ValueError as exc:
                if attempt==2:raise
                self.emit("重新请求模型",{"error":str(exc),"attempt":attempt+2,"motion_dispatched":False})
                context={**context,"protocol_feedback":"上次回复没有有效 tool_call。请通过 API 的 choose_next 函数提交选择，勿在普通回复里打印 JSON。"}

    def interpret(self,context):
        messages=[{"role":"system","content":SYSTEM},{"role":"user","content":json.dumps(context,ensure_ascii=False)}]
        for attempt in range(3):
            response=self.client.post("chat/completions",json={"model":self.model,"max_tokens":3072,
                "reasoning_effort":"low","messages":messages,"tools":[{"type":"function","function":{
                    "name":"patrol_command","description":"编译任务、编写组合技能或回答对话","parameters":COMMAND}}],
                # Kimi Code rejects a named tool with thinking enabled (HTTP 400).
                # Keep auto, then normalize and validate both supported encodings.
                "tool_choice":"auto","parallel_tool_calls":False})
            response.raise_for_status()
            message={}
            try:
                message=response.json()["choices"][0]["message"]
                cmd,source=decode_command(message)
                validate(cmd,COMMAND)
                if cmd["kind"] in ("task","define","learn_recipe"):
                    expanded=expand(cmd.get("program",[]),context["registered"],definition=cmd["kind"]=="define",disabled=context.get("disabled",()))
                    direct_home=any(i.get("station")=="home" for i in cmd.get("program",[]))
                    if cmd["kind"] in ("task","learn_recipe") and (direct_home or cmd.get("finish")=="home"):
                        quote=(cmd.get("finish_quote") or "").strip()
                        if not quote or quote not in context["instruction"]:
                            raise ValueError("返回必须有本轮用户原话依据；没有要求就删除返航步骤和 finish=home")
                    if direct_home and expanded[-1].get("station")=="home" and cmd.get("finish")=="home":
                        cmd.pop("finish")
                    if cmd["kind"] in ("define","learn_recipe"):validate_name(cmd.get("name",""))
                if cmd["kind"]=="define_vision":
                    validate_name(cmd.get("name",""))
                    check_spec(json.loads(cmd["vision_json"]))
                self.emit("指令校验通过",{"source":source,"attempt":attempt+1,"command":cmd,"motion_dispatched":False})
                return cmd
            except (KeyError,IndexError,AttributeError,ValueError,TypeError,SyntaxError,ValidationError) as exc:
                self.emit("指令格式修复",{"attempt":attempt+1,"error":str(exc)[:700],"retry":attempt<2,"motion_dispatched":False})
                if attempt==2:
                    raise CommandInterpretationError("这条指令还没有生成可执行的任务参数，自动请求 3 次后仍未通过校验。本条指令未启动动作，原话和具体原因已保存在执行记录中。") from exc
                messages.append({"role":"user","content":json.dumps({
                    "instruction":context["instruction"],"previous_response":message,
                    "validation_error":str(exc)[:700],
                    "repair":"保持原目标，只修复工具调用及参数。调用一次 patrol_command；不能仅在文字中承诺执行。"
                },ensure_ascii=False)})

class ActionHarness(Harness):
    """One already selected action, with the original prepare/execute/verify/recover graph."""
    def __init__(self, *args, emit, restore=False, stop_event, **kwargs):
        self.emit=emit
        self.restore=restore
        self.stop_event=stop_event
        super().__init__(*args,**kwargs)

    def cancelled(self):
        return self.stop_event.is_set() or super().cancelled()

    def log(self,kind,value):
        super().log(kind,value)
        self.emit("Harness · "+kind,value)

    def plan(self,state):
        # The patrol planner has already selected this concrete tool and arguments.
        step=self.m.steps[0].id
        self.log("plan_selected",{"step":step,"source":"巡检规划器已选定"})
        return {"route":"prepare","failed_step":step,"turns":state["turns"]+1}

    def observe(self,state):
        outcome=super().observe(state)
        if state["completed"] and outcome["route"]=="prepare" and not self.restore:
            return {**outcome,"route":"end","status":"SUCCEEDED"}
        return outcome

    def halt(self,state):
        # Background units must not fold the arm or move a payload on failure.
        confirmed=self.backend.stop(state.get("error","halt"))
        self.log("halted",{"reason":state.get("error"),"stop_confirmed":confirmed})
        return {"route":"end","status":state.get("desired_terminal","BLOCKED"),"safe_stop_confirmed":confirmed}

class Patrol:
    def __init__(self,world,directory,registry_file,*,faults=False,layout_seed=None,without_meter=False):
        self.w=world
        self.dir=Path(directory)
        self.registry_file=Path(registry_file)
        self.registry=json.loads(self.registry_file.read_text()) if self.registry_file.exists() else {}
        self.backend=PhysicalBackend(world,faults,obstacle_leg="point4",obstacles=False)
        self.disabled=("read_meter",) if without_meter else ()
        self.backend.disabled_tools=("meter_detect",) if without_meter else ()
        self.lock=threading.RLock()
        self.wake=threading.Condition(self.lock)
        self.stop_event=threading.Event()
        self.queue=deque()
        self.log_rows=[]
        self.messages=[]
        self.goals=[]
        self.history=[]
        self.origin=world.base().tolist()
        self.patrol_id=None
        self.last_departure=None
        self.finish="stay"
        self.active=False
        self.paused=False
        self.status="等待指令"
        self.rev=0
        self.sequence=0
        self.recipe_drafts={}
        self.instructions=[]
        self.kimi=TracedKimi(world,self.event)
        self.layout={}
        self.shuffle_layout(layout_seed)
        self.worker=threading.Thread(target=self.loop,daemon=True)
        self.worker.start()

    def shuffle_layout(self,seed=None):
        with self.lock:
            if self.active or self.queue or self.status=="Kimi 读取指令":
                raise ValueError("巡检进行中，完成或取消后可重新布置")
            seed=int(np.random.SeedSequence().entropy) if seed is None else seed
            rng=np.random.default_rng(seed)
            origin=self.w.base()[:2]
            goals=[p[:2] for p in WAYPOINTS.values()]
            keep=[origin,*goals,*FIXTURES.values()]
            for _ in range(200):
                points=[]
                for x,y in rng.uniform([-2.15,-2.08],[2.15,2.08],(100,2)):
                    if any(abs(x-cx)<hx+.30 and abs(y-cy)<hy+.35 for cx,cy,hx,hy in WALLS.values()):
                        continue
                    if any(np.linalg.norm([x-cx,y-cy])<.84 for cx,cy in keep+points):
                        continue
                    points.append([float(x),float(y)])
                    if len(points)==3:break
                if len(points)!=3:continue
                try:
                    for goal in goals:self.backend.skills.path(origin,goal,obstacles=points)
                except RuntimeError:continue
                break
            else:raise ValueError("未找到保留所有工位通路的布局")
            with self.w.lock:
                for i,xy in enumerate(points):
                    idx=self.w.model.body(f'patrol_block_{i}').mocapid[0]
                    self.w.data.mocap_pos[idx]=[*xy,.25]
                mujoco.mj_forward(self.w.model,self.w.data)
                self.w.lidar.time=-1
                self.w.lidar.update(self.w.model,self.w.data)
            self.backend.skills.dynamic_obstacles.clear()
            self.layout={"seed":str(seed),"obstacles":points}
            self.event("现场布置",self.layout)

    def event(self,kind,data):
        with self.lock:
            row={"seq":len(self.log_rows)+1,"at":time.time(),"kind":kind,"data":data}
            self.log_rows.append(row)
            with (self.dir/"session.jsonl").open("a") as f:
                f.write(json.dumps(row,ensure_ascii=False)+"\n")
            return row

    def say(self,role,text):
        with self.lock:
            self.messages.append({"role":role,"text":text})
            self.event("对话",self.messages[-1])

    def submit(self,text):
        text=text.strip()
        if not 0<len(text)<=4000:raise ValueError("请输入 1 至 4000 个字符")
        with self.wake:
            self.say("你",text)
            self.queue.append(text)
            self.wake.notify()

    def stop(self):
        with self.wake:
            self.stop_event.set()
            self.paused=True
            self.status="已请求停止"
            self.event("停止请求",{"pending":len(self.queue)})
            self.wake.notify()

    def snapshot(self,after=0):
        with self.lock:
            return {"session":self.dir.name,"layout":self.layout,"finish":self.finish,"status":self.status,"paused":self.paused,"patrol":self.patrol_id,"revision":self.rev,
                    "origin":self.origin,"messages":self.messages.copy(),"goals":[dict(g) for g in self.goals],
                    "skills":self.registry.copy(),"disabled":list(self.disabled),"events":self.log_rows[after:after+80],
                    "queue":len(self.queue),"physics":self.w.state()}

    def command(self,text):
        capabilities=dict(CAPABILITIES)
        if self.disabled:capabilities["meter"]={"station":"meter","observation":"RGB-D","scale":[0,1],"test_bench":"带有独立验收的新视觉测量程序"}
        context={"instruction":text,"conversation":self.messages[-16:],"active":self.active,"paused":self.paused,
                 "goals":self.goals,"finish":self.finish,"history":self.history[-2:],
                 "observation":asdict(self.backend.observe()),"locations":self.locations(),"primitives":[s for s in BASIC if s not in self.disabled],"disabled":self.disabled,"capabilities":capabilities,"registered":self.registry}
        cmd=self.kimi.interpret(context)
        kind=cmd["kind"]
        if kind=="cancel":
            self.paused=False
            self.active=False
            self.stop_event.clear()
            for g in self.goals:
                if g["state"]=="pending":g["state"]="cancelled"
            self.status="已取消"
        elif kind=="resume":
            self.paused=False
            self.stop_event.clear()
            self.status="继续任务" if self.active else "等待指令"
        elif kind in ("define","define_vision","learn_recipe","task"):
            prog=cmd.get("program",[])
            if kind.startswith("define"):
                name=cmd["name"]
                definition={"description":cmd.get("description",name),"program":prog}
                if kind=="define_vision":
                    vision=json.loads(cmd["vision_json"])
                    check_spec(vision)
                    definition={"description":cmd.get("description",name),"station":cmd.get("station","here"),"vision":vision}
                    self.event("视觉技能测试通过",{"name":name,"mask":vision["mask"],"tests":vision["tests"]})
                    prog=[{"skill":name}]
                existing=self.registry.get(name)
                if existing and existing!=definition:raise ValueError("已有同名技能，请换名以保留现有版本")
                self.registry[name]=definition
                temp=self.registry_file.with_suffix(".tmp")
                temp.write_text(json.dumps(self.registry,ensure_ascii=False,indent=2))
                temp.replace(self.registry_file)
                self.event("注册技能",{"name":name,**definition})
            if kind=="learn_recipe" and cmd["name"] in self.registry:
                raise ValueError("已有同名技能："+cmd["name"])
            if kind in ("task","learn_recipe") or cmd.get("run",False):
                if not self.active:
                    if self.goals:self.history.append({"patrol":self.patrol_id,"goals":self.goals})
                    self.goals=[]
                    self.rev=0
                    self.instructions=[]
                    self.patrol_id="patrol-"+uuid.uuid4().hex[:12]
                    returning_only=all(i.get("skill")=="visit" and i.get("station")=="home" for i in prog)
                    self.origin=(self.last_departure if returning_only and self.last_departure else self.w.base().tolist())
                    self.last_departure=self.origin.copy()
                    WAYPOINTS["patrol_origin"]=tuple(self.origin)
                    self.active=True
                    self.finish="stay"
                    self.stop_event.clear()
                    self.paused=False
                self.instructions.append(text)
                self.rev+=1
                revision=self.rev
                if kind=="learn_recipe":
                    self.recipe_drafts[(self.patrol_id,revision)]=(cmd["name"],{
                        "description":cmd.get("description",cmd["name"]),
                        "program":expand(prog,self.registry,disabled=self.disabled)})
                    self.event("候选组合技能",{"name":cmd["name"],"revision":revision,"program":prog})
                if cmd.get("finish")=="stay":
                    self.finish="stay"
                elif cmd.get("finish")=="home":
                    quote=(cmd.get("finish_quote") or "").strip()
                    if quote and quote in text:
                        self.finish="home"
                for idx,item in enumerate(expand(prog,self.registry,disabled=self.disabled),1):
                    self.goals.append({**item,"id":f"r{revision}-{idx}","revision":revision,"state":"pending"})
                self.event("任务修订",{"patrol":self.patrol_id,"revision":revision,"instruction":text,
                        "program":prog,"finish":self.finish,"origin":self.origin})
        self.say("Kimi",cmd["reply"])

    def locations(self):
        aliases={"valve":["阀门","阀门操作区"],"meter":["仪表","读表区域"],
                 "driver":["螺丝刀","螺丝刀抓取区域","工具取货区"],"basket":["篮子","放置区"],
                 "home":["本轮起点","出发点"]}
        return [{"station":station,"aliases":aliases[station],"waypoint":point,
                 "pose_xy_yaw":list(self.origin if station=="home" else WAYPOINTS[point]),
                 "frame":"simulation_world","units":["m","m","rad"]}
                for station,point in STATIONS.items()]

    def candidate(self,g,held):
        action=g["skill"]
        station=g.get("station") or (JOBS[action][0] if action in JOBS else "here")
        waypoint=STATIONS.get(station)
        distance=float(np.linalg.norm(self.w.base()[:2]-WAYPOINTS[waypoint][:2])) if waypoint else 0.
        if waypoint and (distance>.025 or action=="visit"):
            return {"goal":g["id"],"tool":"navigate_to_waypoint","args":{"waypoint":waypoint,"carrying":held},
                    "evidence":["controller","localization"]+(["retention"] if held else []),"final":action=="visit"}
        if action=="visit":  # "here" is already satisfied; still record current camera evidence
            action="photo"
        if action=="place" and not held:raise ValueError("放置需要先抓住螺丝刀")
        if action=="pick" and held:raise ValueError("当前夹爪已有物体")
        if action in ("inspect_valve","set_state","read_meter","pick") and held:
            raise ValueError("请先放置手中的物体，再执行 "+action)
        if action=="learn_measurement":
            known=next((v for v in self.registry.values() if v.get("contract")=="meter_scale_0_1"),None)
            if known:
                tool,args,evidence="run_measurement",known["measurement"],["reading","camera"]
            else:
                return {"goal":g["id"],"tool":"learn_measurement","args":{},"final":True,"evidence":["reading","camera"]}
        elif action=="set_state":
            if not g.get("observation"):
                return {"goal":g["id"],"tool":"inspect_valve","args":{},"evidence":["camera"],"sense":True,"final":False}
            tool,args,evidence="valve_operate_loop",{"target_state":g["target_state"]},["camera","joint_feedback"]
        elif action in self.registry and "measurement" in self.registry[action]:
            tool,args,evidence="run_measurement",self.registry[action]["measurement"],["reading","camera"]
        elif action in self.registry and "vision" in self.registry[action]:
            tool,args,evidence="measure_visual",self.registry[action]["vision"],["camera"]
        else:
            tool,args,evidence=JOBS[action][1:] if action in JOBS else ("capture_scene",{},["camera"])
        return {"goal":g["id"],"tool":tool,"args":args,"evidence":evidence,"final":True}

    def execute(self,c,restore):
        self.sequence+=1
        ident=f"{self.patrol_id}-a{self.sequence}"
        tool=c["tool"]
        recoveries={"navigate_to_waypoint":("replan_route",),"object_operate_loop":("restore_grip_force","reobserve") if c["args"].get("phase")=="pick" else ("reobserve",)}.get(tool,("reobserve",))
        m=Mission(ident,"\n".join(self.instructions) or tool,self.backend.robot_id,
                  (Step("action",tool,c["args"],evidence=tuple(c["evidence"]),recoveries=recoveries,max_attempts=5 if tool=="navigate_to_waypoint" else 3),),evidence_max_age_s=15)
        h=ActionHarness(m,tools(self.backend.disabled_tools),self.backend,self.kimi,self.dir/"harness",emit=self.event,restore=restore,stop_event=self.stop_event)
        try:
            result=h.run()
            if result["status"]!="SUCCEEDED":raise RuntimeError(result.get("error") or result["status"])
            proof=result["completed"]["action"]
            report=self.dir/("verification-"+proof["operation_id"].replace(":","_")+".json")
            data=json.loads(report.read_text())
            return {"operation":proof["operation_id"],"measurements":data["measurements"],
                    "images":{k:"/artifact/"+Path(v).name for k,v in data["camera_images"].items()}}
        finally:
            self.w.cancelled=lambda:False
            h.close()

    def step(self):
        held=self.w.holds_screwdriver()
        pending=[g for g in self.goals if g["state"]=="pending"]
        # Instructions keep their internal ordering. Independent revisions can interleave.
        ready={}
        for g in pending:ready.setdefault(g["revision"],g)
        options={}
        errors=[]
        for g in ready.values():
            guard=g.get("when","always")
            if guard!="always":
                prior=[x for x in self.goals[:self.goals.index(g)] if x["revision"]==g["revision"]
                       and x["skill"]=="inspect_valve" and x["state"]=="done"]
                if not prior:raise ValueError("缺少同一修订中已验证的阀门观测")
                observed=prior[-1]["proof"]["measurements"]["valve_state"]
                if ((observed==guard.split("_")[-1]) != ("not" not in guard.split("_"))):
                    g.update(state="skipped",reason=f"相机观测 {observed}，条件 {guard} 不成立")
                    self.event("条件跳过",dict(g))
                    return
            try:options[g["id"]]=self.candidate(g,held)
            except ValueError as exc:errors.append(str(exc))
        closing=not pending
        if closing and self.finish=="stay":
            self.complete()
            return
        if closing:
            options["home"]={"goal":"home","tool":"navigate_to_waypoint","args":{"waypoint":"patrol_origin","carrying":held},
                             "evidence":["localization","controller"]+(["retention"] if held else []),"final":True}
        if not options:raise ValueError("；".join(errors))
        context={"goal":"执行用户当前巡检目标，优先继续已到达工位的动作，兼顾追加任务，减少折返。",
                 "instructions":self.instructions,
                 "goals":self.goals,"origin":self.origin,"revision":self.rev,"options":options,
                 "observation":asdict(self.backend.observe())}
        self.status="Kimi 选择动作"
        selected=self.kimi.choose(context,list(options))
        with self.lock:
            if self.queue or self.stop_event.is_set():return
        c=options[selected]
        self.status="执行 "+c["tool"]
        c={**c,"decision_request":self.kimi.last_request_id,"action_id":f"{self.patrol_id}-a{self.sequence+1}",
           "instruction":self.instructions[-1] if closing else self.instructions[next(g["revision"] for g in pending if g["id"]==selected)-1]}
        if c["tool"]=="navigate_to_waypoint":c["resolved_pose"]=list(WAYPOINTS[c["args"]["waypoint"]])
        self.event("派发技能",c)
        if c["tool"]=="learn_measurement":
            proof=self.learn_and_run(c)
        else:
            proof=self.execute(c,restore=closing and not held)
        self.event("动作验收",{"goal":selected,"action_id":c["action_id"],**proof})
        if closing:
            with self.lock:
                if self.queue:return
                self.complete()
        elif c.get("sense"):
            goal=next(x for x in pending if x["id"]==selected)
            goal["observation"]=proof["measurements"]
            self.event("目标与现场",{"goal":selected,"target":goal["target_state"],"observed":goal["observation"]})
        elif c["final"]:
            g=next(x for x in pending if x["id"]==selected)
            g.update(state="done",proof=proof)
            self.say("Harness",g["skill"]+" 已验收 · "+json.dumps(proof["measurements"],ensure_ascii=False))

    def learn_and_run(self,action):
        feedback=None
        for attempt in range(1,4):
            if self.stop_event.is_set():raise InterruptedError("技能学习已停止")
            self.status="Kimi 编写候选技能"
            try:
                draft=propose(self.kimi,self.w,action["instruction"],feedback)
                name=draft["name"]
                if name in self.registry:raise ValueError("注册名已存在")
                self.event("候选技能",{"attempt":attempt,**draft})
                source,calibration=fit_candidate(self.w,draft["source"],self.stop_event.is_set)
                self.event("候选参数标定",{"name":name,**calibration})
                if not all(t["pass"] for t in calibration["cases"]):raise ValueError("开发样本未通过 "+json.dumps(calibration))
                trials=score(source,calibration_frames(self.w,self.stop_event.is_set))
                self.event("技能盲测",{"name":name,"trials":trials})
                if not all(t["pass"] for t in trials):raise ValueError("盲测未通过 "+json.dumps(trials))
                spec={"source":source}
                run={**action,"tool":"run_measurement","args":spec}
                self.status="现场复验新技能"
                proof=self.execute(run,restore=False)
            except InterruptedError:
                raise
            except (ValueError,TypeError,KeyError,IndexError,SyntaxError,ArithmeticError,RuntimeError) as exc:
                feedback={"source":draft["source"] if "draft" in locals() else "", "failure":str(exc)}
                self.event("候选未注册",{"attempt":attempt,**feedback})
                continue
            item={"description":draft["description"],"station":"meter","measurement":spec,
                  "contract":"meter_scale_0_1","validation":{"calibration":calibration,"trials":trials,"field":proof}}
            self.save_verified(name,item)
            self.event("已验证并注册技能",{"name":name,**item})
            self.say("Harness",f"已保存新技能 {name}，下次可直接调用。")
            return proof
        raise ValueError("三次候选均未通过验收："+str(feedback))

    def save_verified(self,name,item):
        updated={**self.registry,name:item}
        temp=self.registry_file.with_suffix(".tmp")
        temp.write_text(json.dumps(updated,ensure_ascii=False,indent=2))
        temp.replace(self.registry_file)
        self.registry=updated

    def complete(self):
        for revision in {g["revision"] for g in self.goals}:
            draft=self.recipe_drafts.pop((self.patrol_id,revision),None)
            if not draft:continue
            steps=[g for g in self.goals if g["revision"]==revision]
            if all(g["state"] in ("done","skipped") for g in steps) and any(g.get("proof") for g in steps):
                name,item=draft
                item["validation"]={"patrol":self.patrol_id,"steps":steps}
                self.save_verified(name,item)
                self.event("已验证并注册组合技能",{"name":name,**item})
                self.say("Harness",f"已保存验收通过的组合技能 {name}。")
        self.active=False
        self.status="巡检完成"
        self.say("Harness","本轮巡检完成。"+("已回到本轮出发位姿。" if self.finish=="home" else "已按要求留在当前位置。"))
        self.event("巡检完成",{"id":self.patrol_id,"revision":self.rev,"finish":self.finish,"goals":self.goals})

    def loop(self):
        while True:
            with self.wake:
                self.wake.wait_for(lambda:self.queue or self.active and not self.paused)
                text=self.queue.popleft() if self.queue else None
            try:
                if text is not None:
                    self.status="Kimi 读取指令"
                    self.command(text)
                    if self.paused:self.status="已暂停，可发送“继续”"
                    elif not self.active:self.status="等待指令"
                else:self.step()
            except Exception as exc:
                self.event("错误",{"type":type(exc).__name__,"message":str(exc)[:1000]})
                if text is None:
                    self.paused=True
                    self.status="已暂停，可追加修正或发送“继续”"
                else:self.status="指令未生效"
                self.say("Harness",str(exc)[:500])
