"""Small executable image-skill language: RGB array expressions, no Python eval."""
import ast
import operator
import math

import numpy as np
from jsonschema import validate

EXAMPLE={"type":"object","required":["rgb","match"],"additionalProperties":False,
         "properties":{"rgb":{"type":"array","minItems":3,"maxItems":3,"items":{"type":"integer","minimum":0,"maximum":255}},
                       "match":{"type":"boolean"}}}
SPEC={"type":"object","required":["mask","camera","roi","min_fraction","tests"],"additionalProperties":False,
      "properties":{"camera":{"type":"string","enum":["chest","wrist"]},
                    "roi":{"type":"array","minItems":4,"maxItems":4,"items":{"type":"number","minimum":0,"maximum":1}},
                    "mask":{"type":"string","maxLength":256},"min_fraction":{"type":"number","exclusiveMinimum":0,"maximum":1},
                    "tests":{"type":"array","minItems":2,"maxItems":12,"items":EXAMPLE}}}
OPS={ast.BitAnd:operator.and_,ast.BitOr:operator.or_,ast.Mult:operator.mul,
     ast.Sub:operator.sub,ast.Add:operator.add,ast.Gt:operator.gt,ast.Lt:operator.lt,
     ast.GtE:operator.ge,ast.LtE:operator.le,ast.Eq:operator.eq}

def mask_array(source,rgb):
    channels={c:rgb[:,:,i].astype(np.float32) for i,c in enumerate("rgb")}
    def read(node):
        if isinstance(node,ast.Name) and node.id in channels:return channels[node.id]
        if isinstance(node,ast.Constant) and type(node.value) in (int,float) and math.isfinite(node.value) and abs(node.value)<=1024:return node.value
        if isinstance(node,ast.BinOp) and type(node.op) in OPS:return OPS[type(node.op)](read(node.left),read(node.right))
        if isinstance(node,ast.Compare) and len(node.ops)==1 and type(node.ops[0]) in OPS:
            return OPS[type(node.ops[0])](read(node.left),read(node.comparators[0]))
        raise ValueError("只支持 RGB 数组上的比较、四则中的加减乘、& 和 |")
    tree=ast.parse(source,mode="eval")
    if len(list(ast.walk(tree)))>96:raise ValueError("视觉表达式过长")
    result=read(tree.body)
    if not isinstance(result,np.ndarray) or result.shape!=rgb.shape[:2] or result.dtype!=bool:
        raise ValueError("表达式必须生成布尔像素掩码")
    return result

def check_spec(spec):
    validate(spec,SPEC)
    x0,y0,x1,y1=spec["roi"]
    if x1-x0<.01 or y1-y0<.01:raise ValueError("图像区域太小")
    if {t["match"] for t in spec["tests"]}!={True,False}:raise ValueError("需要正例和反例")
    for t in spec["tests"]:
        if bool(mask_array(spec["mask"],np.uint8([[t["rgb"]]]))[0,0])!=t["match"]:
            raise ValueError("生成的视觉程序未通过像素测试："+str(t["rgb"]))

def measure(world,spec):
    rgb=world.frame(spec["camera"])["rgb"]
    h,w=rgb.shape[:2]
    x0,y0,x1,y1=np.rint(np.array(spec["roi"])*[w,h,w,h]).astype(int)
    mask=mask_array(spec["mask"],rgb[y0:y1,x0:x1])
    fraction=float(mask.mean())
    return {"camera":spec["camera"],"roi_pixels":[int(n) for n in (x0,y0,x1,y1)],
            "matched_pixels":int(mask.sum()),"total_pixels":int(mask.size),"fraction":fraction,
            "above_threshold":fraction>=spec["min_fraction"],"threshold":spec["min_fraction"]}
