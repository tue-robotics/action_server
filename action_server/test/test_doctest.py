"""
The examples in the docstrings of action_server's modules, run in CI (catkin_add_nosetests runs the test files only),
with test_tools' runner as robot_skills and robot_smach_states use it.
"""

import os
import unittest

os.environ.setdefault("ROBOT_ENV", "impuls")  # the knowledge some modules load

from test_tools.doctest_unittest import _TestDocTests  # noqa: E402


class DocTestsActionServer(_TestDocTests):
    def __init__(self, method_name="test_doctests"):
        super(DocTestsActionServer, self).__init__(pkg_name="action_server", method_name=method_name)


if __name__ == "__main__":
    suite = unittest.TestSuite()
    suite.addTest(DocTestsActionServer())
    unittest.TextTestRunner(verbosity=2).run(suite)
