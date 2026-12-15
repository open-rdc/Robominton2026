"""Optional Florence-2 adapter for offline evaluation, not a real-time controller."""
import re
from pathlib import Path

import cv2
import numpy as np

from .core import Ball


class FlorenceDetector:
    def __init__(self,model_path,threads=2,task='grounding',query='a ball'):
        import torch
        from transformers import AutoModelForCausalLM,AutoProcessor
        torch.set_num_threads(threads)
        if not Path(model_path).is_dir():
            raise ValueError('Download the pinned Florence model first')
        self.torch = torch
        # transformers 4.41 import discovery treats the upstream conditional
        # flash_attn import as mandatory. CPU eager attention never imports it.
        from unittest.mock import patch
        from transformers.dynamic_module_utils import get_imports
        def cpu_imports(filename):
            imports = get_imports(filename)
            return [value for value in imports if value != 'flash_attn'] if Path(filename).name == 'modeling_florence2.py' else imports
        with patch('transformers.dynamic_module_utils.get_imports',cpu_imports):
            self.model = AutoModelForCausalLM.from_pretrained(model_path,trust_remote_code=True,
                             torch_dtype=torch.float32,attn_implementation='eager').eval()
        self.processor = AutoProcessor.from_pretrained(model_path,trust_remote_code=True)
        self.task = '<CAPTION_TO_PHRASE_GROUNDING>' if task == 'grounding' else '<OD>'
        self.query = query if task == 'grounding' else ''
        self.last_raw = None
    def __call__(self,image,previous=None):
        from PIL import Image
        rgb = Image.fromarray(cv2.cvtColor(image,cv2.COLOR_BGR2RGB))
        inputs = self.processor(text=self.task+self.query,images=rgb,return_tensors='pt')
        with self.torch.inference_mode():
            ids = self.model.generate(input_ids=inputs['input_ids'],pixel_values=inputs['pixel_values'],
                                      max_new_tokens=256,num_beams=1,do_sample=False)
        text = self.processor.batch_decode(ids,skip_special_tokens=False)[0]
        parsed = self.processor.post_process_generation(text,task=self.task,image_size=rgb.size)[self.task]
        self.last_raw = dict(text=text,parsed=parsed,generated_tokens=int(ids.shape[-1]),
                             generation_capped=int(ids.shape[-1]) >= 256)
        height,width = image.shape[:2]
        for box,label in zip(parsed.get('bboxes',[]),parsed.get('labels',[])):
            if self.task == '<OD>' and not re.search(r'\bball\b',label.lower()):
                continue
            x1,y1,x2,y2 = map(float,box)
            w,h = x2-x1,y2-y1
            if not np.all(np.isfinite(box)) or not 0 < x1 < x2 < width or not 0 < y1 < y2 < height:
                continue
            if min(w,h)<5 or not .5<=w/h<=2:
                continue
            return Ball((x1+x2)/2,(y1+y2)/2,(w+h)/2),dict(backend='florence2',label=label,
                bbox_xyxy=list(map(float,box)),confidence=None,task=self.task,query=self.query)
        return None,dict(backend='florence2',task=self.task,query=self.query)
