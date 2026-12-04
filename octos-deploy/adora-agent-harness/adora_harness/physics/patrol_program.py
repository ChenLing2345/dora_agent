"""Declarative patrol skills. Programs expand to goals; each motion still goes through Harness."""
import re
from jsonschema import validate
from ..contracts import Tool
from .measurement import SPEC as MEASUREMENT_SPEC
from .vision_skill import SPEC
from .mission import TOOLS
from .scene import WAYPOINTS

STATIONS = {"valve":"point1", "meter":"point2", "driver":"point3", "basket":"point4", "home":"patrol_origin"}
JOBS = {
    "inspect_valve": ("valve","inspect_valve",{},["camera"]),
    "set_state": ("valve","valve_operate_loop",{},["camera","joint_feedback"]),
    "read_meter": ("meter","meter_detect",{},["camera","reading"]),
    "pick": ("driver","object_operate_loop",{"phase":"pick","backend":"geometry"},["camera","joint_feedback","retention"]),
    "place": ("basket","object_operate_loop",{"phase":"place","backend":"geometry"},["camera","joint_feedback"]),
}
BASIC = [*JOBS,"photo","visit","learn_measurement"]
CAPABILITIES = {
    "valve": {"station":"valve","observe":"inspect_valve","property":"position",
              "values":{"open":"阀柄向下，通流位置","closed":"阀柄接近水平，截断位置"},
              "set":{"skill":"set_state","object":"valve","target_state":["open","closed"]},
              "verification":"工位 RGB-D 阀柄角度和仿真铰链反馈"},
    "meter":{"station":"meter","observe":"read_meter","result":"读数和照片"},
    "driver":{"station":"driver","take":"pick"},"basket":{"station":"basket","release":"place"}
}
ACTION = {
    "type":"object","additionalProperties":False,"required":["skill"],
    "properties":{"skill":{"type":"string"},"object":{"type":"string","enum":["valve"]},"target_state":{"type":"string","enum":["open","closed"]},"station":{"type":"string","enum":[*STATIONS,"here"]},
                  "when":{"type":"string","enum":["always","valve_not_open","valve_open","valve_not_closed","valve_closed"]}}
}
PROGRAM = {"type":"array","items":ACTION,"maxItems":32}
COMMAND = {"type":"object","additionalProperties":False,"required":["kind","reply"],
           "properties":{"kind":{"type":"string","enum":["task","define","define_vision","learn_recipe","chat","resume","cancel"]},"reply":{"type":"string"},
                         "program":PROGRAM,"name":{"type":"string"},"description":{"type":"string"},
                         "vision_json":{"type":"string"},"station":{"type":"string","enum":[*STATIONS,"here"]},"run":{"type":"boolean"},"finish":{"type":"string","enum":["home","stay"]},"finish_quote":{"type":"string"}}}

def expand(program, registry, *, definition=False, disabled=()):
    validate(program, PROGRAM)
    if not program:
        raise ValueError("任务没有可执行的技能")
    result=[]
    for item in program:
        name=item["skill"]
        if name in disabled:raise ValueError("本场实验禁用 "+name+"，请选择 learn_measurement 或已经验证的新技能")
        if name in ("open_valve","close_valve"):
            item={**item,"skill":"set_state","object":"valve","target_state":"open" if name=="open_valve" else "closed"}
            name="set_state"
        if name=="set_state" and (item.get("object")!="valve" or item.get("target_state") not in ("open","closed")):
            raise ValueError("set_state 需要被控对象和期望状态")
        if name!="set_state" and ("target_state" in item or "object" in item):
            raise ValueError("此动作不接受对象状态参数")
        if name in registry and ("vision" in registry[name] or "measurement" in registry[name]):
            station=item.get("station",registry[name].get("station","here"))
            if station not in (*STATIONS,"here"):raise ValueError("未知观测工位")
            result.append({**item,"station":station})
            continue
        if name in registry and not definition:
            if set(item)!={"skill"}:
                raise ValueError("调用组合技能只需填写 skill")
            result.extend(expand(registry[name]["program"],registry,definition=True,disabled=disabled))
            continue
        if name not in BASIC:
            raise ValueError("未知技能 "+name)
        station=item.get("station")
        if name=="learn_measurement":
            if station!="meter":raise ValueError("当前数值技能试验台支持 meter 工位")
        elif name in ("visit","photo"):
            if station not in STATIONS and station!="here":
                raise ValueError("visit/photo 需要指定 station")
        elif station is not None and station!=JOBS[name][0]:
            raise ValueError("技能与工位不匹配")
        if item.get("when","always")!="always" and not any(x["skill"]=="inspect_valve" for x in result):
            raise ValueError("条件动作之前需要 inspect_valve 取得相机读数")
        result.append(dict(item))
    if len(result)>96:
        raise ValueError("任务展开过长")
    return result

def validate_name(name):
    if not re.fullmatch(r"[A-Za-z][A-Za-z_0-9]{0,47}",name) or name in BASIC:
        raise ValueError("自定义技能需要唯一的英文标识")

def tools(disabled=()):
    nav=Tool("navigate_to_waypoint","导航到本次巡检工位",{
        "type":"object","required":["waypoint","carrying"],"additionalProperties":False,
        "properties":{"waypoint":{"type":"string","enum":[*set(WAYPOINTS)|{"patrol_origin"}]},"carrying":{"type":"boolean"}}})
    empty={"type":"object","additionalProperties":False}
    available={k:v for k,v in TOOLS.items() if k not in disabled}
    return {**available,"run_measurement":Tool("run_measurement","执行相机测量程序",MEASUREMENT_SPEC),nav.name:nav,"measure_visual":Tool("measure_visual","运行已验证的像素程序",SPEC),"inspect_valve":Tool("inspect_valve","双相机测量阀柄倾角",empty),
            "capture_scene":Tool("capture_scene","采集胸口和腕部照片",empty)}
