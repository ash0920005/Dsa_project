#!/usr/bin/env python3
import json
import sys

def pretty_print_inplace(filename):
    with open(filename, "r") as f:
        data = json.load(f)

    with open("g.json", "w") as f:
        json.dump(data, f, indent=4)
        f.write("\n")

if __name__ == "__main__":
    if len(sys.argv) != 2:
        print("Usage: python pretty_print_json.py <file.json>")
        sys.exit(1)

    pretty_print_inplace(sys.argv[1])
    print(f"Pretty-printed: {sys.argv[1]}")
