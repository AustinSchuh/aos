"""What a build was made from, as a file to deploy beside what it built."""

def _stamp_json_impl(ctx):
    out = ctx.actions.declare_file(ctx.attr.out or (ctx.label.name + ".json"))

    # Branch names may hold a " (git allows it), so it's escaped; the others
    # are a hex hash and true or false.
    ctx.actions.run_shell(
        inputs = [ctx.info_file],
        outputs = [out],
        command = """
          awk '
            function quote(s) {
              gsub(/\\\\/, "\\\\\\\\", s)
              gsub(/"/, "\\\\\\"", s)
              return "\\"" s "\\""
            }
            { key = $1; sub(/^[^ ]* /, ""); value[key] = $0 }
            END {
              printf "{\\"branch\\": %s, \\"commit\\": %s, \\"modified\\": %s}\\n",
                quote(value["STABLE_GIT_BRANCH"]),
                quote(value["STABLE_GIT_COMMIT"]),
                value["STABLE_GIT_MODIFIED"] == "true" ? "true" : "false"
            }
          ' "$1" > "$2"
        """,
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
    },
)
