"""Fit the native output projection on training episodes; select ridge strength on held-out episodes."""
import argparse
import json
from pathlib import Path

import numpy as np
from model import AdoraPi05, TASKS


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for k in ['base','tokenizer','data','output']:
        p.add_argument('--'+k,required=True,type=Path)
    p.add_argument('--validation-seed',type=int,default=9)
    p.add_argument('--batch-size',type=int,default=4)
    args=p.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    policy=AdoraPi05(str(args.base),str(args.tokenizer))
    train_x=[];train_y=[];val_x=[];val_y=[]
    for path in sorted(args.data.glob('ep*-*.npz')):
        with np.load(path) as ep:
            phase=str(ep['phase']);seed=int(ep['seed'])
            q=ep['q'];ctrl=ep['action'];chest=ep['chest'];wrist=ep['wrist']
        # The skill already verifies lift/release and handles the trip to the carry/home pose.
        if phase=='pick':
            # Exclude the subsequent move into carry pose, where task control has handed off.
            close=np.flatnonzero(ctrl[:,-1]<0)
            last=len(q) if not len(close) else min(len(q),close[0]+29)
        else:
            opened=np.flatnonzero(ctrl[:,-1]>.4)
            last=len(q) if not len(opened) else min(len(q),opened[0]+10)
        idx=np.arange(0,last,2)
        features=[]
        for j in range(0,len(idx),args.batch_size):
            take=idx[j:j+args.batch_size]
            features.append(policy.forward(chest[take],wrist[take],q[take],[TASKS[phase]]*len(take),features=True))
        target=ctrl[np.minimum(idx+2,last-1)]
        x,y=(train_x,train_y) if seed<args.validation_seed else (val_x,val_y)
        x.append(np.concatenate(features));y.append(target)
        print(path.name,len(idx),flush=True)
    x,y,v,t=map(np.concatenate,(train_x,train_y,val_x,val_y))
    x=x.astype(np.float64);v=v.astype(np.float64)
    center=y.mean(0);scale=y.std(0).clip(.05)
    y=(y-center)/scale
    mu=x.mean(0);z=x-mu
    # One Euler step with zero noise gives action = -head(hidden).
    # Solve the regularized least-squares problem for the six used output rows.
    s,u=np.linalg.eigh(z.T@z)
    rhs=u.T@z.T@y
    trials=[]
    for reg in [.01,.1,1.,10.,100.]:
        weight=u@(rhs/(s.clip(0)[:,None]+reg))
        prediction=(v-mu)@weight*scale+center
        mae=np.abs(prediction-t).mean(axis=0)
        trials.append((float((mae/scale).mean()),reg,weight,mae))
    _,reg,weight,mae=min(trials,key=lambda a:a[0])
    np.savez(args.output/'pi05-head.npz',weight=-weight.T.astype('float32'),bias=(mu@weight).astype('float32'),center=center,scale=scale)
    report=dict(training_frames=len(x),validation_frames=len(t),validation_first_seed=args.validation_seed,
                ridge=reg,validation_mae_rad=mae.tolist(),updated_parameters=int(weight.size+len(center)),
                method='native PI0.5 output projection, zero noise, one Euler step')
    (args.output/'fit.json').write_text(json.dumps(report,indent=2))
    print(report,flush=True)


if __name__=='__main__':
    main()
