"""Reads the test results Gradle wrote and turns them into two things:

  1. A small file (tests.json) listing every test and whether it passed.
     The dashboard on the team website is built from this file.
  2. A table on the run's summary page on GitHub (the page you see when you
     click a run in the Actions tab).

How to run it by hand, from the top folder of the repo:

    python3 .github/scripts/test_summary.py build/test-results/test build/ci/tests.json

A third argument is optional: a file with what Gradle printed. If the test
code did not compile, the compile errors are read from it.

This script never fails the build. The Gradle step already does that when a
test fails. This one only reports.
"""

import glob
import json
import os
import re
import sys
import xml.etree.ElementTree as ET

import html

from build_summary import code_link, find_compile_errors, fold_out, read_text, write_summary

# Long error text is cut to this many characters, so one huge error cannot
# fill the whole page.
MAX_MESSAGE_CHARS = 500
MAX_DETAILS_CHARS = 4000

# Where the team's Java files live. Test files are looked for first.
SOURCE_FOLDERS = ["src/test/java", "src/main/java"]


def shorten(text, max_chars):
    """Cuts text that is too long and marks where it was cut."""
    text = (text or "").strip()
    if len(text) <= max_chars:
        return text
    return text[:max_chars] + "\n... (cut here, the full text is in the run log)"


def source_path(class_name, file_name=""):
    """Finds the Java file of a class. Returns "" if it is not one of the team's files.

    frc.robot.subsystems.mech.IntakeRollerTest
      -> src/test/java/frc/robot/subsystems/mech/IntakeRollerTest.java
    """
    # A class written inside another class is named Outer$Inner. It lives in Outer's file.
    parts = class_name.split("$")[0].split(".")
    file_name = file_name or parts[-1] + ".java"
    for folder in SOURCE_FOLDERS:
        path = "/".join([folder] + parts[:-1] + [file_name])
        if os.path.isfile(path):
            return path
    return ""


def method_line(path, test_name):
    """Finds the line where a test method starts. Returns 0 if it cannot tell."""
    method_name = test_name.split("(")[0]
    if not path or not re.fullmatch(r"\w+", method_name):
        return 0
    with open(path, encoding="utf-8", errors="replace") as java_file:
        for number, line in enumerate(java_file, start=1):
            if re.search(r"\b%s\s*\(" % method_name, line):
                return number
    return 0


def suspect_links(error_text, test_class):
    """Picks the lines of the team's code that an error points at.

    A Java error lists the methods that were running, newest first, like
      at frc.robot.subsystems.mech.IntakeSubsystem.periodic(IntakeSubsystem.java:88)
    The first one in the team's code is where it went wrong. The first one in
    the test's own class is the line of the test that led there.
    """
    where_it_failed = None
    in_the_test = None
    for line in (error_text or "").splitlines():
        match = re.match(r"^\s*at (?:[\w.@-]*/+)?([\w.$]+)\.[\w$<>]+\(([\w$]+\.java):(\d+)\)", line)
        if not match:
            continue
        class_name, file_name, line_number = match.group(1), match.group(2), int(match.group(3))
        path = source_path(class_name, file_name)
        if not path:
            continue
        link = {"path": path, "line": line_number}
        if where_it_failed is None:
            where_it_failed = dict(link, label="Where it failed")
        if in_the_test is None and class_name.split("$")[0] == test_class.split("$")[0]:
            in_the_test = dict(link, label="The line of the test")
    links = []
    if where_it_failed:
        links.append(where_it_failed)
    if in_the_test and (in_the_test["path"], in_the_test["line"]) != (links[0]["path"], links[0]["line"]):
        links.append(in_the_test)
    return links


def read_test_case(case):
    """Turns one <testcase> from Gradle's XML into a plain dictionary."""
    class_name = case.get("classname", "")
    path = source_path(class_name)
    test = {
        "class": class_name,
        "name": case.get("name", ""),
        "seconds": float(case.get("time", "0") or 0),
        "status": "passed",
        "message": "",
        "details": "",
        # The test's own file and line, and for a failure the suspected lines.
        "path": path,
        "line": method_line(path, case.get("name", "")),
        "links": [],
    }
    # A failed assert is a <failure>. A crash (an exception) is an <error>.
    problem = case.find("failure")
    if problem is None:
        problem = case.find("error")
    if problem is not None:
        test["status"] = "failed"
        test["message"] = shorten(problem.get("message"), MAX_MESSAGE_CHARS)
        test["details"] = shorten(problem.text, MAX_DETAILS_CHARS)
        test["links"] = suspect_links(problem.text, class_name)
    elif case.find("skipped") is not None:
        test["status"] = "skipped"
    return test


def read_all_tests(results_folder):
    """Reads every XML file in the folder and returns one list of tests."""
    tests = []
    unreadable_files = []
    for path in sorted(glob.glob(os.path.join(results_folder, "*.xml"))):
        try:
            root = ET.parse(path).getroot()
        except ET.ParseError:
            unreadable_files.append(os.path.basename(path))
            continue
        for case in root.iter("testcase"):
            tests.append(read_test_case(case))
    return tests, unreadable_files


def count_tests(tests):
    """Counts how many tests passed, failed and were skipped."""
    counts = {"total": len(tests), "passed": 0, "failed": 0, "skipped": 0}
    for test in tests:
        counts[test["status"]] += 1
    return counts


def short_class_name(full_name):
    """frc.robot.subsystems.mech.IntakeRollerTest -> IntakeRollerTest"""
    return full_name.split(".")[-1]


def test_name(test):
    """IntakeRollerTest rollersRunAtIntakeSpeed(), with the class name in bold."""
    return "<b>%s</b> %s" % (html.escape(short_class_name(test["class"])), html.escape(test["name"]))


def failed_test_lines(test):
    """What one failed test shows when it is opened: the error, then links to the code."""
    message = test["message"] or "The test failed without a message."
    lines = ["<pre>%s</pre>" % html.escape(message), ""]
    for link in test["links"]:
        lines.append("- %s: %s" % (link["label"], code_link(link["path"], link["line"])))
    if test["path"]:
        lines.append("- The test: %s" % code_link(test["path"], test["line"]))
    if test["details"]:
        lines.append("")
        lines += fold_out("Show the full error", ["<pre>%s</pre>" % html.escape(test["details"])], False)
    return lines


def test_list_lines(tests):
    """A plain list of tests, each with a link to its code."""
    lines = []
    for test in sorted(tests, key=lambda item: (item["class"], item["name"])):
        line = "- " + test_name(test)
        if test["path"]:
            line += " (%s)" % code_link(test["path"], test["line"])
        lines.append(line)
    return lines


def headline(counts, compile_errors):
    """The heading of the Test Code section, with its overall result."""
    if counts["failed"] > 0:
        return "## Test Code: ❌ %d failed" % counts["failed"]
    if compile_errors:
        return "## Test Code: ❌ The tests could not run"
    if counts["total"] == 0:
        return "## Test Code: ⚠️ No tests ran"
    return "## Test Code: ✅ %d passed" % counts["passed"]


def write_github_summary(tests, counts, compile_errors, unreadable_files, dashboard_url):
    """Writes the Test Code section of the run's summary page: failed tests first."""
    lines = [headline(counts, compile_errors), "", "On your computer: `WPILib: Test Robot Code`", ""]
    if counts["total"] > 0:
        lines.append(
            "%d passed, %d failed, %d skipped" % (counts["passed"], counts["failed"], counts["skipped"])
        )
        lines.append("")
    elif not compile_errors:
        lines.append("Either the build stopped before the tests, or tests are not turned on")
        lines.append("in `build.gradle` on this branch.")
        lines.append("")

    if compile_errors:
        lines += ["The code does not compile, so the tests could not run:", ""]
        for error in compile_errors:
            lines.append("- %s: `%s`" % (code_link(error["path"], error["line"]), error["message"]))
        lines.append("")

    # Failed tests first, each one opened. Then skipped and passed, folded away.
    for test in [test for test in tests if test["status"] == "failed"]:
        lines += fold_out("❌ Failed: " + test_name(test), failed_test_lines(test), True)
    skipped_tests = [test for test in tests if test["status"] == "skipped"]
    if skipped_tests:
        lines += fold_out("⏭️ %d skipped" % len(skipped_tests), test_list_lines(skipped_tests), False)
    passed_tests = [test for test in tests if test["status"] == "passed"]
    if passed_tests:
        lines += fold_out("✅ %d passed" % len(passed_tests), test_list_lines(passed_tests), False)

    if unreadable_files:
        lines += ["Could not read these result files: " + ", ".join(unreadable_files), ""]
    if dashboard_url:
        lines += ["Team dashboard (results on `main`): " + dashboard_url, ""]
    write_summary(lines)


def main():
    results_folder = sys.argv[1]
    output_path = sys.argv[2]

    gradle_log_path = sys.argv[3] if len(sys.argv) > 3 else ""

    tests, unreadable_files = read_all_tests(results_folder)
    counts = count_tests(tests)
    compile_errors = find_compile_errors(read_text(gradle_log_path))

    os.makedirs(os.path.dirname(output_path) or ".", exist_ok=True)
    with open(output_path, "w", encoding="utf-8") as output_file:
        json.dump({"counts": counts, "tests": tests, "compile_errors": compile_errors}, output_file, indent=1)

    write_github_summary(tests, counts, compile_errors, unreadable_files, os.environ.get("DASHBOARD_URL", ""))


main()
