"""Run an ADORA fine-tuned PI0.5 policy as the harness VLA endpoint."""
import argparse
import base64
import io

import numpy as np
from PIL import Image

from examples.serve_policy import serve
from .model import AdoraPi05, resize


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('base','tokenizer','head'):
        p.add_argument('--'+k,required=True)
    p.add_argument('--port',type=int,default=8950)
    args=p.parse_args()
    policy=AdoraPi05(args.base,args.tokenizer)
    policy.load_head(args.head)

    def predict(request):
        if request['backend']!='vla' or request['version']!=1:
            raise ValueError('PI0.5 requires vla protocol v1')
        rgb=[]
        for name in ('chest','wrist'):
            with Image.open(io.BytesIO(base64.b64decode(request['images'][name]))) as image:
                rgb.append(resize(image))
        q=np.array(request['q_rad'],dtype=np.float32)
        target=policy.act(*rgb,q,request['instruction'])
        return {'id':request['id'],'backend':'vla','actions':[target.tolist()]}

    serve(predict,args.port)


if __name__=='__main__':
    main()
