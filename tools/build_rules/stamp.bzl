"""What a build was made from, as a file to deploy beside what it built."""

def _stamp_json_impl(ctx):
    out = ctx.actions.declare_file(ctx.attr.out or (ctx.label.name + ".json"))

    ctx.actions.run(
        inputs = [ctx.info_file],
        outputs = [out],
        executable = ctx.executable._stamp,
        arguments = [ctx.info_file.path, out.path],
        mnemonic = "StampJson",
        progress_message = "Stamping %{output}",
    )
    return [DefaultInfo(files = depset([out]))]

stamp_json = rule(
    implementation = _stamp_json_impl,
    doc = """A JSON file of the git branch and commit built, and whether the
tracked files differed from that commit:

    {"branch": "main", "commit": "<40 hex digits>", "modified": false}

From tools/workspace_status.sh, whether or not --stamp is given: it's one small
file, rebuilt only when what it says changes, and a build without it can't say
what it's from.  "unknown" for the branch and commit outside a git checkout.""",
    attrs = {
        "out": attr.string(doc = "The file's name; the rule's name and .json by default."),
        "_stamp": attr.label(
            default = "//tools/build_rules:stamp",
            cfg = "exec",
            executable = True,
        ),
    },
)
