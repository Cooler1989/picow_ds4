#!/usr/bin/env python3
"""embed_file.py IN OUT.h NAME: make a C array of a file."""
import sys
from pathlib import Path

source, out, name = sys.argv[1:]
data = Path(source).read_bytes()
rows = ["\t" + " ".join(f"{b}," for b in data[i:i + 20]) for i in range(0, len(data), 20)]
Path(out).write_text(f"// Made from {Path(source).name} by {Path(__file__).name}\n"
                     f"static const char {name}[{len(data)}] = {{\n" + "\n".join(rows) + "\n};\n")
