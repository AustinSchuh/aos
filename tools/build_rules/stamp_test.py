import json
import unittest

from tools.build_rules.stamp import stamp


class StampTest(unittest.TestCase):

    def test_stamp(self):
        self.assertEqual(
            stamp("BUILD_EMBED_LABEL \n"
                  "STABLE_GIT_BRANCH main\n"
                  "STABLE_GIT_COMMIT 0123abcd\n"
                  "STABLE_GIT_MODIFIED true\n"),
            '{"branch": "main", "commit": "0123abcd", "modified": true}\n')

    def test_escapes_the_branch(self):
        # Git allows quotes in a branch's name.
        branch = 'a"b/c'
        self.assertEqual(
            json.loads(stamp(f"STABLE_GIT_BRANCH {branch}\n"))["branch"],
            branch)

    def test_no_status(self):
        # Another repo that uses this rule may not set
        # --workspace_status_command.
        self.assertEqual(json.loads(stamp("")), {
            "branch": "unknown",
            "commit": "unknown",
            "modified": False
        })


if __name__ == "__main__":
    unittest.main()
