"""Reads the test results Gradle wrote and turns them into two things:

  1. A small file (tests.json) listing every test and whether it passed.
     The dashboard on the team website is built from this file.
  2. A table on the run's summary page on GitHub (the page you see when you
     click a run in the Actions tab).

How to run it by hand, from the top folder of the repo:

    python3 .github/scripts/test_summary.py build/test-results/test build/ci/tests.json

This script never fails the build. The Gradle step already does that when a
test fails. This one only reports.
"""

import glob
import json
import os
import sys
import xml.etree.ElementTree as ET

# Long error text is cut to this many characters, so one huge error cannot
# fill the whole page.
MAX_MESSAGE_CHARS = 500
MAX_DETAILS_CHARS = 4000


def shorten(text, max_chars):
    """Cuts text that is too long and marks where it was cut."""
    text = (text or "").strip()
    if len(text) <= max_chars:
        return text
    return text[:max_chars] + "\n... (cut here, the full text is in the run log)"


def read_test_case(case):
    """Turns one <testcase> from Gradle's XML into a plain dictionary."""
    test = {
        "class": case.get("classname", ""),
        "name": case.get("name", ""),
        "seconds": float(case.get("time", "0") or 0),
        "status": "passed",
        "message": "",
        "details": "",
    }
    # A failed assert is a <failure>. A crash (an exception) is an <error>.
    problem = case.find("failure")
    if problem is None:
        problem = case.find("error")
    if problem is not None:
        test["status"] = "failed"
        test["message"] = shorten(problem.get("message"), MAX_MESSAGE_CHARS)
        test["details"] = shorten(problem.text, MAX_DETAILS_CHARS)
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


def markdown_cell(text):
    """Makes text safe to put inside one cell of a Markdown table."""
    return (text or "").replace("|", "\\|").replace("\n", " ").replace("\r", " ")


def write_github_summary(tests, counts, unreadable_files, dashboard_url):
    """Writes the table shown on the run's summary page on GitHub."""
    lines = ["## Test results", ""]
    if counts["total"] == 0:
        lines.append("No tests ran. Either the build stopped before the tests,")
        lines.append("or tests are not turned on in `build.gradle` on this branch.")
    else:
        lines.append(
            "**%d passed, %d failed, %d skipped** (%d tests)"
            % (counts["passed"], counts["failed"], counts["skipped"], counts["total"])
        )

    failed_tests = [test for test in tests if test["status"] == "failed"]
    if failed_tests:
        lines += ["", "### Failed tests", "", "| Test | What went wrong |", "|---|---|"]
        for test in failed_tests:
            name = "%s: %s" % (short_class_name(test["class"]), test["name"])
            lines.append("| %s | %s |" % (markdown_cell(name), markdown_cell(test["message"])))

    if unreadable_files:
        lines += ["", "Could not read these result files: " + ", ".join(unreadable_files)]
    if dashboard_url:
        lines += ["", "Team dashboard (results on `main`): " + dashboard_url]
    lines.append("")

    # GitHub gives the path of the summary file in this variable. When the
    # script runs on a laptop the variable is missing, so print instead.
    summary_path = os.environ.get("GITHUB_STEP_SUMMARY")
    if summary_path:
        with open(summary_path, "a", encoding="utf-8") as summary_file:
            summary_file.write("\n".join(lines))
    else:
        print("\n".join(lines))


def main():
    results_folder = sys.argv[1]
    output_path = sys.argv[2]

    tests, unreadable_files = read_all_tests(results_folder)
    counts = count_tests(tests)

    os.makedirs(os.path.dirname(output_path) or ".", exist_ok=True)
    with open(output_path, "w", encoding="utf-8") as output_file:
        json.dump({"counts": counts, "tests": tests}, output_file, indent=1)

    write_github_summary(tests, counts, unreadable_files, os.environ.get("DASHBOARD_URL", ""))


main()
