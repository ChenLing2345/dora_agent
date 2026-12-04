"""Evaluate a model-authored measurement on sensor points; no access to the simulator or shell."""
import ast
import math
import operator
import numpy as np

from .world import World

SPEC={"type":"object","required":["source"],"additionalProperties":False,
      "properties":{"source":{"type":"string","minLength":1,"maxLength":2400}}}

def ends(points):
    if len(points)<8:raise ValueError("目标像素不足")
    axis=np.linalg.svd(points-points.mean(axis=0),full_matrices=False)[2][0]
    along=points@axis
    return np.array([np.median(points[along<=np.quantile(along,.1)],axis=0),
                     np.median(points[along>=np.quantile(along,.9)],axis=0)])

def near(points,center,radius):
    return points[np.linalg.norm(points-center,axis=1)<radius]

def directed(endpoints, landmarks, radius):
    a,b=endpoints
    votes=[len(near(landmarks,p,radius)) for p in (a,b)]
    if max(votes)<3 or votes[0]==votes[1]:raise ValueError("参考物不足，无法辨别方向")
    return b-a if votes[0]>votes[1] else a-b

def run_program(source,clouds):
    namespace={}
    def points(color):
        value=clouds[color]
        if len(value)<5:raise ValueError(color+" 可用点太少")
        return value
    functions={"points":points,"ends":ends,"near":near,"directed":directed,
               "median":lambda p:np.median(p,axis=0),"norm":np.linalg.norm,
               "degrees":math.degrees,"atan2":math.atan2}
    ops={ast.Add:operator.add,ast.Sub:operator.sub,ast.Mult:operator.mul,ast.Div:operator.truediv}
    def expr(n):
        if isinstance(n,ast.Constant):
            if isinstance(n.value,str):return n.value
            if type(n.value) in (int,float) and abs(n.value)<=10000:return float(n.value)
        if isinstance(n,ast.Name) and n.id in namespace:return namespace[n.id]
        if isinstance(n,ast.Subscript) and isinstance(n.slice,ast.Constant) and n.slice.value in (0,1,2):
            return expr(n.value)[n.slice.value]
        if isinstance(n,ast.UnaryOp) and isinstance(n.op,ast.USub):return -expr(n.operand)
        if isinstance(n,ast.BinOp) and type(n.op) in ops:
            a,b=expr(n.left),expr(n.right)
            if isinstance(a,str) or isinstance(b,str):raise ValueError("算术只接收数值")
            return ops[type(n.op)](a,b)
        if isinstance(n,ast.Call) and isinstance(n.func,ast.Name) and n.func.id in functions and not n.keywords:
            return functions[n.func.id](*(expr(a) for a in n.args))
        raise ValueError("不支持的表达式："+ast.unparse(n))
    if len(source)>2400:raise ValueError("程序过长")
    tree=ast.parse(source)
    if len(list(ast.walk(tree)))>180:raise ValueError("程序过长")
    for stmt in tree.body:
        if not isinstance(stmt,ast.Assign) or len(stmt.targets)!=1 or not isinstance(stmt.targets[0],ast.Name):
            raise ValueError("仅接受变量赋值")
        namespace[stmt.targets[0].id]=expr(stmt.value)
    result=float(namespace["result"])
    if not math.isfinite(result):raise ValueError("输出不是有限标量")
    return result

def sensor_points(frame,base):
    return {color:World.points_from_frame(frame,color,base) for color in ("red","dark","white")}

def evaluate_live(world,source):
    return run_program(source,sensor_points(world.frame("chest"),world.base()))

def dial_reference(world):
    with world.lock:
        delta=world.data.geom("meter_needle").xpos-world.data.geom("meter_hub").xpos
        return (math.degrees(math.atan2(delta[1],delta[2]))+120)/240
