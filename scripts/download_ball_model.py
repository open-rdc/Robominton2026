#!/usr/bin/env python3
"""Download the pinned tennis-ball YOLO ONNX weights and verify SHA256."""
import argparse
import hashlib
from pathlib import Path
import urllib.request

URL = 'https://huggingface.co/Maxwelli/tennis-ball-detection/resolve/6602c9e44b7962dc462ab0939c1fb16b62d49b78/best.onnx'
SHA256 = '0020f0356923712947d223fcbbe053748ee862f5642c963041a6dc67ca8f910d'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', default='models/tennis_ball.onnx')
    args = parser.parse_args()
    target = Path(args.output)
    if target.exists():
        if hashlib.sha256(target.read_bytes()).hexdigest() != SHA256:
            raise ValueError('Existing file differs; choose another output filename')
        print('Verified:', target)
        return
    target.parent.mkdir(parents=True, exist_ok=True)
    with urllib.request.urlopen(URL, timeout=60) as response:
        data = response.read()
    if hashlib.sha256(data).hexdigest() != SHA256:
        raise ValueError('Downloaded model checksum mismatch')
    with target.open('xb') as stream:
        stream.write(data)
    print('Downloaded and verified:', target)


if __name__ == '__main__':
    main()
