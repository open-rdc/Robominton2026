#!/usr/bin/env python3
"""Download the official pinned Florence-2-base-ft weights and remote model code."""
from huggingface_hub import snapshot_download

if __name__ == '__main__':
    print(snapshot_download('microsoft/Florence-2-base-ft',
          revision='f6c1a25888ffc1d945ee8a1a77ac833c7303d46e',
          local_dir='models/florence2_base_ft',allow_patterns=['*.json','*.py','*.safetensors','merges.txt']))
