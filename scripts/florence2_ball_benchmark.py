#!/usr/bin/env python3
"""Benchmark a local Florence-2 checkpoint on a camera or synthetic ball frames."""

import argparse
import math
import statistics
import sys
import threading
import time
from pathlib import Path
from unittest.mock import patch


TASK = '<CAPTION_TO_PHRASE_GROUNDING>'
DEFAULT_MODEL = Path.home() / 'florence2_jetson/florence2_work/Florence2-base-ms'


class LatestCamera:
    def __init__(self, capture):
        self.capture = capture
        self.condition = threading.Condition()
        self.sequence = 0
        self.latest = None
        self.stopped = False
        self.thread = threading.Thread(target=self.read, daemon=True)
        self.thread.start()

    def read(self):
        try:
            while not self.stopped:
                ok, frame = self.capture.read()
                if not ok:
                    break
                with self.condition:
                    self.sequence += 1
                    self.latest = self.sequence, time.perf_counter(), frame
                    self.condition.notify_all()
        finally:
            self.capture.release()
            with self.condition:
                self.stopped = True
                self.condition.notify_all()

    def next(self, previous):
        with self.condition:
            self.condition.wait_for(lambda: self.stopped or self.sequence > previous, timeout=5)
            if self.stopped or self.sequence <= previous:
                raise RuntimeError('Camera stopped delivering frames')
            return self.latest

    def close(self):
        self.stopped = True
        self.thread.join(timeout=1)


def synthetic_frame(index):
    from PIL import Image, ImageDraw

    # Match the fixture's resolution and colors, with targets at several scales.
    image = Image.new('RGB', (640, 480), (25, 45, 35))
    if index % 5 == 4:
        return image, None
    radius = (3, 6, 12, 24)[index % 5]
    x = (230, 300, 370, 440)[index % 5]
    y = 220 + 20 * (index % 3)
    box = (x - radius, y - radius, x + radius + 1, y + radius + 1)
    ImageDraw.Draw(image).ellipse((box[0], box[1], box[2] - 1, box[3] - 1), fill=(245,) * 3)
    return image, box


def box_iou(a, b):
    intersection = (max(0, min(a[2], b[2]) - max(a[0], b[0]))
                    * max(0, min(a[3], b[3]) - max(a[1], b[1])))
    return intersection / ((a[2] - a[0]) * (a[3] - a[1])
                           + (b[2] - b[0]) * (b[3] - b[1]) - intersection)


def benchmark(args):
    import torch
    from PIL import Image
    from transformers import AutoModelForCausalLM, AutoProcessor
    from transformers.dynamic_module_utils import get_imports

    device = ('cuda' if torch.cuda.is_available() else 'cpu') if args.device == 'auto' else args.device
    if device == 'cuda' and not torch.cuda.is_available():
        raise RuntimeError('CUDA is unavailable in this environment')
    dtype = torch.float16 if device == 'cuda' else torch.float32
    print(f'Loading {args.model} on {device} ({dtype})', flush=True)
    # The legacy Microsoft checkpoint lists flash_attn even with eager attention.
    def eager_imports(filename):
        return [name for name in get_imports(filename) if name != 'flash_attn']

    with patch('transformers.dynamic_module_utils.get_imports', eager_imports):
        # On Jetson's PyTorch, some initialization ops require FP32 on CPU.
        model = AutoModelForCausalLM.from_pretrained(
            args.model, trust_remote_code=True, local_files_only=True, use_safetensors=True,
            attn_implementation='eager', torch_dtype=torch.float32).to(device=device, dtype=dtype).eval()
    processor = AutoProcessor.from_pretrained(args.model, trust_remote_code=True, local_files_only=True)

    camera = None
    if args.camera:
        import cv2

        capture = cv2.VideoCapture(args.camera, cv2.CAP_V4L2)
        if not capture.isOpened():
            capture.release()
            raise RuntimeError(f'Cannot open {args.camera}')
        capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
        capture.set(cv2.CAP_PROP_FPS, 30)
        capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        print(f'Camera reports {capture.get(cv2.CAP_PROP_FPS):g} FPS', flush=True)
        camera = LatestCamera(capture)

    sequence = 0
    samples = []
    camera_reads = []
    try:
        for index in range(-args.warmup, args.frames):
            if camera:
                sequence, captured_at, frame = camera.next(sequence)
            else:
                image, truth = synthetic_frame(index)
            started = time.perf_counter()
            if camera:
                image = Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
            inputs = processor(text=TASK + args.prompt, images=image, return_tensors='pt')
            # One unpadded prompt. The legacy model adds image tokens during generate().
            inputs.pop('attention_mask', None)
            inputs = inputs.to(device, dtype)
            with torch.inference_mode():
                ids = model.generate(**inputs, max_new_tokens=args.max_new_tokens,
                                     num_beams=args.beams, do_sample=False,
                                     early_stopping=args.beams > 1, synced_gpus=False)
            raw = processor.batch_decode(ids, skip_special_tokens=False)[0]
            result = processor.post_process_generation(raw, task=TASK, image_size=image.size)
            finished = time.perf_counter()
            if index < 0:
                continue
            boxes = [box for box in result[TASK]['bboxes']
                     if box[2] > box[0] and box[3] > box[1]]
            match = None if camera or truth is None else max(
                (box_iou(box, truth) for box in boxes), default=0.0)
            age_ms = (finished - captured_at) * 1000 if camera else None
            elapsed_ms = (finished - started) * 1000
            samples.append((started, finished, elapsed_ms, age_ms, bool(boxes), match))
            if camera:
                camera_reads.append((sequence, captured_at))
            detail = f'age={age_ms:.1f} ms' if camera else (
                'no ball' if truth is None else f'ball={truth[2] - truth[0]} px IoU={match:.2f}')
            capped = ' token-limit' if ids.shape[-1] - 1 >= args.max_new_tokens else ''
            print(f'{index + 1:3d}  {elapsed_ms:8.1f} ms  {detail}  boxes={boxes}{capped}', flush=True)
    finally:
        if camera:
            camera.close()

    elapsed = samples[-1][1] - samples[0][0]
    latencies = sorted(sample[2] for sample in samples)
    candidates = sum(sample[4] for sample in samples)
    print(f'Input {image.width}x{image.height}, {args.beams} beam(s), prompt={args.prompt!r}')
    print(f'{len(samples) / elapsed:.2f} Hz, median {statistics.median(latencies):.1f} ms, '
          f'p95 {latencies[math.ceil(.95 * len(latencies)) - 1]:.1f} ms')
    print(f'Frames with candidates: {candidates}/{len(samples)} ({candidates / elapsed:.2f} Hz)')
    if camera:
        print(f'Median camera read-to-result: {statistics.median(s[3] for s in samples):.1f} ms')
        if len(camera_reads) > 1:
            first_sequence, first_read = camera_reads[0]
            last_sequence, last_read = camera_reads[-1]
            print(f'Observed camera rate: {(last_sequence - first_sequence) / (last_read - first_read):.2f} FPS')
    else:
        positives = [sample[5] for sample in samples if sample[5] is not None]
        negatives = [sample[4] for sample in samples if sample[5] is None]
        matches = sum(iou >= .5 for iou in positives)
        print(f'Synthetic ball matches (IoU >= 0.5): {matches}/{len(positives)} ({matches / elapsed:.2f} Hz); '
              f'blank frames with candidates: {sum(negatives)}/{len(negatives)}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', type=Path, default=DEFAULT_MODEL, help='Local safetensors checkpoint')
    parser.add_argument('--camera', help='V4L2 path such as /dev/video0; omitted for synthetic frames')
    parser.add_argument('--device', choices=('auto', 'cuda', 'cpu'), default='auto')
    parser.add_argument('--width', type=int, default=1280, help='Requested camera width')
    parser.add_argument('--height', type=int, default=720, help='Requested camera height')
    parser.add_argument('--prompt', default='A small white ball.')
    parser.add_argument('--frames', type=int, default=30)
    parser.add_argument('--warmup', type=int, default=2)
    parser.add_argument('--beams', type=int, default=1)
    parser.add_argument('--max-new-tokens', type=int, default=32)
    args = parser.parse_args()
    if min(args.width, args.height, args.frames, args.beams, args.max_new_tokens) < 1 or args.warmup < 0:
        parser.error('Dimensions, frames, beams and tokens must be positive; warmup must be nonnegative')
    if not args.model.is_dir():
        parser.error(f'Local checkpoint directory does not exist: {args.model}')
    try:
        benchmark(args)
    except RuntimeError as exc:
        print(exc, file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
