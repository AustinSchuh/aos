"""Generates the Rust for flatbuffer_rust_library.

flatc writes a file for each type in the schemas it's given, in a directory for
the type's namespace.  This writes the mod.rs that puts those in a module for
each namespace.  flatc can write one too, but it only has the types from the
last schema, and it expects the included types to be in the same crate.

The included types are in other crates.  So each module also re-exports what
the other crates have in that namespace.  The generated code can then refer to
every type as if they were all in this crate, and every crate that uses a type
uses the same one.
"""

import argparse
import json
import subprocess
from pathlib import Path


def write_module(out, files, crates, namespace=(), indent=""):
    """Writes what is in the module for `namespace`.

    Args:
        out: The file to write to.
        files: The generated files in each namespace, without their .rs.
        crates: The other crates that have types in each namespace.
        namespace: The names of the module and the ones it's in.
        indent: What to start each line with.
    """
    for file in sorted(files.get(namespace, [])):
        out.write(f"{indent}mod {file};\n")
        out.write(f"{indent}pub use self::{file}::*;\n")
    for crate in crates.get(namespace, []):
        path = "::".join((crate, ) + namespace)
        out.write(f"{indent}pub use ::{path}::*;\n")

    depth = len(namespace)
    children = {
        other[depth]
        for other in [*files, *crates]
        if len(other) > depth and other[:depth] == namespace
    }
    for child in sorted(children):
        out.write(f"{indent}pub mod {child} {{\n")
        # The generated code finds types in the namespaces around its own
        # through this.
        out.write(f"{indent}  use super::*;\n")
        write_module(out, files, crates, namespace + (child, ), indent + "  ")
        out.write(f"{indent}}}\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out",
                        type=Path,
                        required=True,
                        help="The directory to write the Rust to")
    parser.add_argument("--namespaces",
                        type=Path,
                        required=True,
                        help="Where to write the namespaces in this crate, " +
                        "for the crates that depend on it")
    parser.add_argument("--dep",
                        nargs=2,
                        action="append",
                        default=[],
                        metavar=("CRATE", "NAMESPACES"),
                        help="A crate that has included types, and the file " +
                        "that --namespaces wrote for it")
    parser.add_argument("flatc",
                        nargs=argparse.REMAINDER,
                        help="The flatc command, without its -o")
    args = parser.parse_args()

    # flatc needs its options before the schemas.
    flatc, *flatc_args = args.flatc
    subprocess.run([flatc, "-o", args.out, *flatc_args], check=True)

    files = {}
    for path in args.out.rglob("*_generated.rs"):
        namespace = path.parent.relative_to(args.out).parts
        files.setdefault(namespace, []).append(path.stem)

    crates = {}
    for crate, namespaces in args.dep:
        for namespace in json.loads(Path(namespaces).read_text()):
            crates.setdefault(tuple(namespace), []).append(crate)

    with open(args.out / "mod.rs", "w") as out:
        write_module(out, files, crates)
    args.namespaces.write_text(json.dumps(sorted({*files, *crates})))


if __name__ == "__main__":
    main()
