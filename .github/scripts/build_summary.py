"""Reads what Gradle printed during Build Code and picks out the useful parts:

  - which files failed the formatting check
  - each compile error, with its file and line number

It writes them to a small file (build.json) for the dashboard, and to the
run's summary page on GitHub.

How to run it by hand, from the top folder of the repo:

    python3 .github/scripts/build_summary.py format.log compile.log build/ci/build.json

This script never fails the build. It only reports.
"""

import json
import os
import re
import sys

# Lists longer than this are cut, so one bad commit cannot fill the page.
MAX_ITEMS = 50


def read_text(path):
    """Reads a log file. A missing file counts as empty."""
    if not os.path.isfile(path):
        return ""
    with open(path, encoding="utf-8", errors="replace") as log_file:
        return log_file.read()


def find_format_files(log_text):
    """Finds the files Spotless complained about, and the first line that is wrong in each.

    Spotless prints the file name on its own line, then the changes it wants,
    each starting with a line like "@@ -39,7 +39,8 @@" (39 is the line number).
    """
    files = []
    for line in log_text.splitlines():
        file_match = re.match(r"^\s+(src/\S+)$", line)
        if file_match:
            files.append({"path": file_match.group(1), "line": 0})
            continue
        line_match = re.match(r"^\s+@@ -(\d+)", line)
        if line_match and files and files[-1]["line"] == 0:
            files[-1]["line"] = int(line_match.group(1))
    return files[:MAX_ITEMS]


def find_compile_errors(log_text):
    """Finds Java compile errors. Java prints them as "<file>:<line>: error: <message>"."""
    errors = []
    for line in log_text.splitlines():
        match = re.match(r"^(?:.*?/)?(src/[^:\s]+\.java):(\d+): error: (.*)$", line.strip())
        if not match:
            continue
        error = {"path": match.group(1), "line": int(match.group(2)), "message": match.group(3)}
        # Gradle prints each error twice (once as it happens, once in its
        # closing summary), so skip one we already have.
        if error not in errors:
            errors.append(error)
    return errors[:MAX_ITEMS]


def code_link(path, line):
    """A Markdown link to one line of a file on GitHub, as it was in this commit."""
    repo_url = os.environ.get("GITHUB_SERVER_URL", "https://github.com") + "/" + os.environ.get("GITHUB_REPOSITORY", "")
    url = "%s/blob/%s/%s" % (repo_url, os.environ.get("COMMIT_SHA", "main"), path)
    text = os.path.basename(path)
    if line:
        url += "#L%d" % line
        text += ", line %d" % line
    return "[%s](%s)" % (text, url)


def result_mark(result):
    """Turns a result word from GitHub into a mark and a word for the summary page."""
    marks = {"success": "✅ Passed", "failure": "❌ Failed"}
    return marks.get(result, "⏭️ Did not run")


def fold_out(heading, body_lines, start_open):
    """A line you can click to show more underneath (GitHub draws <details> this way)."""
    opening = "<details open>" if start_open else "<details>"
    return [opening, "<summary>%s</summary>" % heading, ""] + body_lines + ["", "</details>", ""]


def format_lines(format_result, format_files):
    """What the Formatting row shows when it is opened."""
    if format_result == "success":
        return ["Every file is spaced the way the team's formatter (Spotless) wants."]
    if format_result != "failure":
        return ["This check did not run."]
    lines = [
        "Some files are not spaced the way the team's formatter (Spotless) wants.",
        "",
        "**How to fix:** run `WPILib: Build Robot Code` on your computer.",
        "It fixes the spacing for you. Then commit the files that changed and push again.",
        "",
    ]
    if format_files:
        lines.append("Files to fix:")
        lines.append("")
        lines += ["- " + code_link(item["path"], item["line"]) for item in format_files]
    else:
        lines.append('The list of files is in the log of the "Check formatting" step.')
    return lines


def compile_lines(compile_result, compile_errors):
    """What the Compiles row shows when it is opened."""
    if compile_result == "success":
        return ["Java can read the code and build the robot program."]
    if compile_result != "failure":
        return ["This check did not run."]
    lines = ["The code has a mistake that Java cannot read past (a compile error).", ""]
    if compile_errors:
        for error in compile_errors:
            lines.append("- %s: `%s`" % (code_link(error["path"], error["line"]), error["message"]))
    else:
        lines.append('The error is at the end of the log of the "Compile the code" step.')
    return lines


def write_summary(lines):
    """Adds lines to the run's summary page on GitHub."""
    # GitHub gives the path of the summary file in this variable. When the
    # script runs on a laptop the variable is missing, so print instead.
    summary_path = os.environ.get("GITHUB_STEP_SUMMARY")
    if summary_path:
        with open(summary_path, "a", encoding="utf-8") as summary_file:
            summary_file.write("\n".join(lines) + "\n")
    else:
        print("\n".join(lines))


def write_github_summary(format_files, compile_errors):
    """Writes the Build Code section of the run's summary page: failed checks first."""
    format_result = os.environ.get("FORMAT_RESULT", "")
    compile_result = os.environ.get("COMPILE_RESULT", "")
    build_passed = format_result == "success" and compile_result == "success"
    rows = [
        (format_result, "Formatting", format_lines(format_result, format_files)),
        (compile_result, "Compiles", compile_lines(compile_result, compile_errors)),
    ]
    # Failed rows go first, and start opened.
    rows.sort(key=lambda row: row[0] != "failure")
    lines = ["## Build Code: %s" % ("✅ Passed" if build_passed else "❌ Failed"), ""]
    lines += ["On your computer: `WPILib: Build Robot Code`", ""]
    for result, name, body_lines in rows:
        heading = "%s: <b>%s</b>" % (result_mark(result), name)
        lines += fold_out(heading, body_lines, result == "failure")
    write_summary(lines)


def main():
    format_log_path = sys.argv[1]
    compile_log_path = sys.argv[2]
    output_path = sys.argv[3]

    format_files = find_format_files(read_text(format_log_path))
    compile_errors = find_compile_errors(read_text(compile_log_path))

    os.makedirs(os.path.dirname(output_path) or ".", exist_ok=True)
    with open(output_path, "w", encoding="utf-8") as output_file:
        json.dump({"format_files": format_files, "compile_errors": compile_errors}, output_file, indent=1)

    write_github_summary(format_files, compile_errors)


# Only run when started directly. test_summary.py borrows find_compile_errors
# from this file, and that must not start the script.
if __name__ == "__main__":
    main()
