"""Development and blind RGB-D trials in a private copy of the scene."""
import ast
import base64
import json
import math

import mujoco
import numpy as np

from .measurement import run_program, sensor_points
from .patrol_program import validate_name

AUTHOR = """你在给移动机器人编写一个新的视觉测量程序。只能处理胸前相机 RGB-D 还原的三维点。
以 write_measurement 工具交付 name (英文标识)、description (中文)、source (可执行代码)。
语言：每行一个赋值，以 result = 数值 结束。允许四则运算、负数和常数索引 [0],[1],[2]。没有 import/分支/库对象。
points("red"/"dark"/"white") 取同色三维点；ends(点集) 用主轴拟合其两个端点；
directed(端点对, 参考点集, 半径米) 比较两端周围参考点数，返回由参考点密集端指向另一端的三维向量；
空间邻域可用变量 scale（米），运行时由验收台用开发标定帧自动拟合；无需猜半径。
near(点集,三维中心,半径米)、median(点集)、norm(向量)、degrees(弧度)、atan2(y,x)。
本工位设备标定：表针红色，旋转轴心黑色；YZ 为表面，+Z 对应角度零，朝 +Y 转为正。
表的量程 0 到 1，对应角度 -120 到 +120 度。量程端点是设备规格，当前读数未知。
请根据图像和需求组合算子写程序，缺少指针或轴心应让算子返回观测失败。禁止硬编码当前读数。
即使请求中含其他任务，也只为当前标量测量编写技能。
"""

def propose(kimi,world,goal,feedback):
    f=world.frame("chest")
    url="data:image/jpeg;base64,"+base64.b64encode(f["jpeg"]).decode()
    schema={"type":"object","required":["name","description","source"],"additionalProperties":False,
            "properties":{k:{"type":"string"} for k in ("name","description","source")}}
    context={"goal":goal,"previous_trial":feedback,
             "point_counts":{k:len(v) for k,v in sensor_points(f,world.base()).items()}}
    response=kimi.client.post("chat/completions",json={"model":kimi.model,"reasoning_effort":"low",
        "messages":[{"role":"system","content":AUTHOR},{"role":"user","content":[
            {"type":"text","text":json.dumps(context,ensure_ascii=False)},{"type":"image_url","image_url":{"url":url}}]}],
        "tools":[{"type":"function","function":{"name":"write_measurement","description":"提交待测试的测量程序","parameters":schema}}],
        "tool_choice":"auto","parallel_tool_calls":False,"max_tokens":2600})
    response.raise_for_status()
    calls=response.json()["choices"][0]["message"].get("tool_calls") or []
    if len(calls)!=1 or calls[0]["function"]["name"]!="write_measurement":raise ValueError("候选未通过工具接口提交")
    obj=json.loads(calls[0]["function"]["arguments"])
    from jsonschema import validate
    validate(obj,schema)
    validate_name(obj["name"])
    return obj

def calibration_frames(world,cancelled,*,development=False):
    model=mujoco.MjModel.from_xml_path(str(world.directory/"scene.xml"))
    data=mujoco.MjData(model)
    with world.lock:
        data.qpos[:]=world.data.qpos
        data.mocap_pos[:]=world.data.mocap_pos
        base=world.base().copy()
    cid=model.camera("chest").id
    needle=model.geom("meter_needle")
    hub=model.geom("meter_hub").pos.copy()
    x=needle.pos[0]
    half=needle.size[1]
    rng=np.random.default_rng()
    centers=(.12,.25,.39,.52,.66,.79,.90) if development else (.18,.43,.84)
    values=[float(center+rng.uniform(-.035,.035)) for center in centers]+[None]
    rows=[]
    with mujoco.Renderer(model,height=480,width=640) as renderer:
        for value in values:
            if cancelled():raise InterruptedError("技能试验已停止")
            if value is None:
                needle.pos[2]=-3
            else:
                theta=math.radians(240*value-120)
                axis=np.array([0,math.sin(theta),math.cos(theta)])
                needle.pos[:]=np.array([x,hub[1],hub[2]])+half*axis
                mujoco.mju_quatZ2Vec(needle.quat,axis)
            mujoco.mj_forward(model,data)
            renderer.disable_depth_rendering()
            renderer.update_scene(data,camera="chest")
            rgb=renderer.render().copy()
            renderer.enable_depth_rendering()
            renderer.update_scene(data,camera="chest")
            frame={"rgb":rgb,"depth":renderer.render().copy(),"fovy":model.cam_fovy[cid],
                   "rot":data.cam_xmat[cid].reshape(3,3),"pos":data.cam_xpos[cid]}
            rows.append((value,sensor_points(frame,base)))
    return rows

def score(source,frames):
    rows=[]
    for value,clouds in frames:
        try:measured=run_program(source,clouds)
        except ValueError:measured=None
        ok=(measured is None) if value is None else measured is not None and abs(measured-value)<.025
        rows.append({"reference":value,"measured":measured,"pass":ok})
    return rows


def fit_candidate(world,source,cancelled):
    """Select a spatial scale on development frames; freeze before testing other images."""
    tree=ast.parse(source)
    # A literal radius proposed for the generic direction operator is also calibratable.
    if not any(isinstance(n,ast.Name) and n.id=="scale" for n in ast.walk(tree)):
        for n in ast.walk(tree):
            if isinstance(n,ast.Call) and isinstance(n.func,ast.Name) and n.func.id=="directed" and len(n.args)==3 and isinstance(n.args[2],ast.Constant):
                n.args[2]=ast.Name(id="scale",ctx=ast.Load())
    if any(isinstance(n,ast.Name) and isinstance(n.ctx,ast.Load) and n.id=="scale" for n in ast.walk(tree)):
        tree.body=[s for s in tree.body if not (isinstance(s,ast.Assign) and len(s.targets)==1 and isinstance(s.targets[0],ast.Name) and s.targets[0].id=="scale" and isinstance(s.value,ast.Constant))]
    template=ast.unparse(tree)
    tune=any(isinstance(n,ast.Name) and n.id=="scale" for n in ast.walk(tree))
    frames=calibration_frames(world,cancelled,development=True)
    best=None
    for radius in ([.009,.012,.015,.018,.021,.024,.028,.035,.045,.055] if tune else [None]):
        if cancelled():raise InterruptedError("技能试验已停止")
        program=template if radius is None else f"scale = {radius}\n"+template
        rows=score(program,frames)
        rank=(sum(t["pass"] for t in rows),-sum(abs(t["reference"]-t["measured"]) for t in rows if t["reference"] is not None and t["measured"] is not None))
        if best is None or rank>best[0]:best=(rank,program,radius,rows)
    return best[1],{"scale_m":best[2],"cases":best[3]}
