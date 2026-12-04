"""A one-step PI0.5 policy with its native six output rows adapted to ADORA."""
import numpy as np
import torch
from PIL import Image
from transformers import AutoTokenizer
from lerobot.policies.pi05.modeling_pi05 import PI05Policy
from lerobot.configs.policies import PreTrainedConfig

TASKS = {'pick':'Grasp the red and yellow screwdriver by its handle and lift it.',
         'place':'Release the screwdriver inside the green basket.'}
LIMITS = np.array([[-1.91986,1.91986],[-1.74533,1.74533],[-1.69,1.69],
                   [-1.65806,1.65806],[-2.74385,2.84121],[-.17453,1.74533]])
PER_STEP = np.array([.14]*5+[.28])


def resize(img):
    return np.array(img.convert('RGB').resize((224,168),Image.Resampling.BILINEAR))


class AdoraPi05:
    def __init__(self, base, tokenizer):
        cfg = PreTrainedConfig.from_pretrained(base)
        cfg.device='cuda'
        cfg.dtype='bfloat16'
        self.policy=PI05Policy.from_pretrained(base,config=cfg,local_files_only=True).eval().cuda()
        self.tokenizer=AutoTokenizer.from_pretrained(tokenizer,local_files_only=True)
        self.head=self.policy.model.action_out_proj

    @torch.inference_mode()
    def forward(self, chest, wrist, q, tasks, features=False):
        # Fixed physical joint limits define state bins identically in training and serving.
        norm=(q-LIMITS[:,0])/(LIMITS[:,1]-LIMITS[:,0])*2-1
        norm=np.pad(norm.clip(-1,1),((0,0),(0,26)))
        bins=np.digitize(norm,np.linspace(-1,1,257)[:-1])-1
        prompts=[f"Task: {task}, State: {' '.join(map(str,row))};\nAction: " for task,row in zip(tasks,bins)]
        tokens=self.tokenizer(prompts,return_tensors='pt',padding=True).to('cuda')
        keys=['observation.images.base_0_rgb','observation.images.left_wrist_0_rgb']
        batch={k:torch.as_tensor(x,device='cuda').permute(0,3,1,2).float()/255 for k,x in zip(keys,(chest,wrist))}
        images,masks=self.policy._preprocess_images(batch)
        noise=torch.zeros(len(q),self.policy.config.chunk_size,self.policy.config.max_action_dim,device='cuda')
        hidden=[]
        hook=self.head.register_forward_pre_hook(lambda _,args:hidden.append(args[0][:,0].detach().float().cpu())) if features else None
        try:
            with torch.autocast('cuda',dtype=torch.bfloat16):
                action=self.policy.model.sample_actions(images,masks,tokens.input_ids,tokens.attention_mask.bool(),noise=noise,num_steps=1)
        finally:
            if hook: hook.remove()
        return hidden[0].numpy() if features else action[:,0,:6].float().cpu().numpy()

    def load_head(self, filename):
        with np.load(filename) as data, torch.no_grad():
            self.head.weight[:6].copy_(torch.from_numpy(data['weight']))
            self.head.bias[:6].copy_(torch.from_numpy(data['bias']))
            self.scale=data['scale']
            self.center=data['center']

    def act(self,chest,wrist,q,task):
        out=self.forward(chest[None],wrist[None],q[None],[task])[0]
        target=out*self.scale+self.center
        return (q+np.clip(target-q,-PER_STEP,PER_STEP)).clip(LIMITS[:,0],LIMITS[:,1])
