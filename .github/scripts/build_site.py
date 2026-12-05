"""Builds the team website that GitHub Pages serves.

The website has two parts:

  1. Every file in the repo's docs/ folder, copied as it is. An HTML file at
     docs/elevator/guide.html shows up at <site>/elevator/guide.html.
  2. The checks dashboard at <site>/ci/. It shows whether the latest commit on
     main built and passed its tests, which tests failed and why, and the
     results of the last 50 commits.

The dashboard remembers older commits in <site>/ci/history.json. Each run
downloads that file from the live site, adds its own result and publishes it
again. Nothing is committed to the repo.

How to try it on a laptop, from the top folder of the repo:

    python3 .github/scripts/build_site.py --out /tmp/site --history-file none

Then open /tmp/site/index.html and /tmp/site/ci/index.html in a browser.
"""

import argparse
import datetime
import html
import json
import os
import re
import shutil
import sys
import time
import urllib.error
import urllib.request

# How many past runs the dashboard remembers.
MAX_HISTORY_ENTRIES = 50
# How many times to try downloading the old history before giving up.
DOWNLOAD_TRIES = 3
SECONDS_BETWEEN_TRIES = 5

# Words and colors for one test.
TEST_LABELS = {
    "passed": ("Passed", "ok"),
    "failed": ("Failed", "bad"),
    "skipped": ("Skipped", "warn"),
}

# Words and colors for each result GitHub can report for a check.
RESULT_LABELS = {
    "success": ("Passed", "ok"),
    "failure": ("Failed", "bad"),
    "cancelled": ("Cancelled", "warn"),
    "skipped": ("Did not run", "warn"),
}

STYLE = """
:root {
  --bg: #f5f6f8; --card: #ffffff; --text: #1c2128; --muted: #59636e;
  --line: #d9dee4; --link: #0b5fc4; --code-bg: #f1f3f5;
  --ok: #1a7f37; --ok-bg: #e6f4ea; --bad: #c62828; --bad-bg: #fdecec;
  --warn: #8a6100; --warn-bg: #fff4d6;
}
@media (prefers-color-scheme: dark) {
  :root {
    --bg: #0f1317; --card: #171c22; --text: #e6eaef; --muted: #9aa5b1;
    --line: #2b333c; --link: #6cb0ff; --code-bg: #0c1014;
    --ok: #4cc26b; --ok-bg: #12301c; --bad: #ff7b72; --bad-bg: #3a1618;
    --warn: #e3b341; --warn-bg: #33290d;
  }
}
* { box-sizing: border-box; }
body {
  margin: 0; background: var(--bg); color: var(--text);
  font: 16px/1.5 -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Helvetica, Arial, sans-serif;
}
main { max-width: 960px; margin: 0 auto; padding: 24px 20px 56px; }
a { color: var(--link); text-decoration: none; }
a:hover { text-decoration: underline; }
nav { display: flex; flex-wrap: wrap; gap: 4px 20px; align-items: baseline; margin-bottom: 20px; font-size: 14px; }
nav .brand { font-weight: 600; color: var(--text); margin-right: auto; }
h1 { font-size: 26px; line-height: 1.25; margin: 0; }
h2 { font-size: 18px; margin: 36px 0 12px; }
h3 { font-size: 15px; margin: 0; }
h1 code { font-size: 0.85em; }
p { margin: 0; }
.muted { color: var(--muted); }
.small { font-size: 14px; }
.card { background: var(--card); border: 1px solid var(--line); border-radius: 10px; padding: 20px; }
.hero { border-left: 6px solid var(--warn); }
.hero.ok { border-left-color: var(--ok); }
.hero.bad { border-left-color: var(--bad); }
.hero .commit { margin-top: 10px; font-weight: 600; overflow-wrap: anywhere; }
.hero .meta { margin-top: 2px; }
.buttons { display: flex; flex-wrap: wrap; gap: 10px; margin-top: 16px; }
.button {
  display: inline-block; padding: 7px 14px; border: 1px solid var(--line);
  border-radius: 8px; font-size: 14px; font-weight: 600; background: var(--card);
}
.button:hover { text-decoration: none; border-color: var(--link); }
.tiles { display: grid; grid-template-columns: repeat(auto-fit, minmax(200px, 1fr)); gap: 12px; margin-top: 12px; }
.tile { padding: 16px 20px; display: block; color: var(--text); }
.tile:hover { text-decoration: none; border-color: var(--link); }
.tile .label { font-size: 13px; color: var(--muted); }
.tile .value { font-size: 20px; font-weight: 600; margin-top: 2px; }
.tile .value.ok { color: var(--ok); }
.tile .value.bad { color: var(--bad); }
.tile .value.warn { color: var(--warn); }
.pill {
  display: inline-block; padding: 1px 10px; border-radius: 999px;
  font-size: 13px; font-weight: 600; white-space: nowrap;
}
.pill.ok { color: var(--ok); background: var(--ok-bg); }
.pill.bad { color: var(--bad); background: var(--bad-bg); }
.pill.warn { color: var(--warn); background: var(--warn-bg); }
.problem { margin-top: 12px; border-left: 4px solid var(--bad); }
.problem p { margin-top: 6px; }
.problem .where { margin: 0 0 2px; font-size: 12px; font-weight: 600; color: var(--bad); text-transform: uppercase; letter-spacing: 0.04em; }
.section-head { display: flex; justify-content: space-between; align-items: center; gap: 12px; margin: 40px 0 12px; }
.section-head h2 { margin: 0; }
.section-head + p { margin: -4px 0 12px; }
h2.spaced { margin-top: 40px; }
.pill.big { font-size: 15px; padding: 4px 14px; }
details.test-class { margin: 0; border-bottom: 1px solid var(--line); }
details.test-class:last-child { border-bottom: none; }
details.test-class summary { display: flex; flex-wrap: wrap; gap: 4px 12px; align-items: center; padding: 12px 14px; color: var(--text); }
details.test-class summary::before { content: "▸"; color: var(--muted); width: 12px; }
details.test-class[open] summary::before { content: "▾"; }
details.test-class summary::-webkit-details-marker { display: none; }
details.test-class table { border-top: 1px solid var(--line); background: var(--bg); }
details.test-class td:first-child { padding-left: 38px; width: 140px; }
details.test-class td:last-child { width: 90px; text-align: right; }
code, pre { font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; font-size: 13px; }
code { background: var(--code-bg); padding: 1px 4px; border-radius: 4px; overflow-wrap: anywhere; }
pre {
  background: var(--code-bg); border-radius: 8px; padding: 12px; margin: 10px 0 0;
  overflow-x: auto; white-space: pre-wrap; overflow-wrap: anywhere;
}
details { margin-top: 10px; }
summary { cursor: pointer; color: var(--link); font-size: 14px; }
.table-wrap { overflow-x: auto; padding: 0; }
table { width: 100%; border-collapse: collapse; font-size: 14px; }
th, td { text-align: left; padding: 10px 14px; border-bottom: 1px solid var(--line); vertical-align: top; }
th { font-size: 13px; color: var(--muted); font-weight: 600; white-space: nowrap; }
tr:last-child td { border-bottom: none; }
td.nowrap { white-space: nowrap; }
td.title { min-width: 240px; overflow-wrap: anywhere; }
ul.pages { list-style: none; margin: 0; padding: 0; }
ul.pages li { padding: 10px 0; border-bottom: 1px solid var(--line); }
ul.pages li:first-child { padding-top: 0; }
ul.pages li:last-child { border-bottom: none; padding-bottom: 0; }
ul.pages .path { font-size: 13px; color: var(--muted); overflow-wrap: anywhere; }
.status-link { display: flex; flex-wrap: wrap; gap: 6px 12px; align-items: center; }
footer { margin-top: 40px; font-size: 13px; color: var(--muted); }
"""

# Shows each time in the reader's own time zone. Without JavaScript the page
# still shows the time in UTC.
LOCAL_TIME_SCRIPT = """
document.querySelectorAll("time").forEach(function (element) {
  var date = new Date(element.dateTime);
  if (!isNaN(date)) {
    element.textContent = date.toLocaleString([], { dateStyle: "medium", timeStyle: "short" });
  }
});
"""


def esc(text):
    """Makes text safe to put inside an HTML page."""
    return html.escape(str(text if text is not None else ""))


def env(name, default=""):
    """Reads one setting that GitHub (or the workflow file) hands to the script."""
    # An empty value counts as missing, so the default is used for it too.
    return os.environ.get(name) or default


def page(title, body):
    """Wraps a page body in the HTML every page shares."""
    return (
        "<!DOCTYPE html>\n"
        '<html lang="en">\n<head>\n<meta charset="utf-8">\n'
        '<meta name="viewport" content="width=device-width, initial-scale=1">\n'
        "<title>%s</title>\n<style>%s</style>\n</head>\n<body>\n<main>\n%s\n</main>\n"
        "<script>%s</script>\n</body>\n</html>\n" % (esc(title), STYLE, body, LOCAL_TIME_SCRIPT)
    )


def time_tag(iso_time):
    """Returns a <time> tag. The script at the bottom of the page turns it into local time."""
    try:
        moment = datetime.datetime.fromisoformat(iso_time)
    except (TypeError, ValueError):
        return esc(iso_time)
    utc_text = moment.astimezone(datetime.timezone.utc).strftime("%b %-d, %Y, %H:%M UTC")
    return '<time datetime="%s">%s</time>' % (esc(iso_time), utc_text)


def pill(result):
    """Returns a small colored label such as "Passed" or "Failed"."""
    label, color = RESULT_LABELS.get(result, ("Unknown", "warn"))
    return '<span class="pill %s">%s</span>' % (color, label)


def overall_result(entry):
    """A run passed only if both Build Code and Test Code passed."""
    if entry["build"] == "failure" or entry["test"] == "failure":
        return "failure"
    if entry["build"] == "success" and entry["test"] == "success":
        return "success"
    return "cancelled"


def test_label(entry):
    """Returns the words and color for the Test Code status."""
    counts = entry["counts"]
    if counts["failed"] > 0:
        return "%d failed" % counts["failed"], "bad"
    if entry["test"] == "success" and counts["total"] == 0:
        return "No tests ran", "warn"
    if entry["test"] == "success":
        return "%d passed" % counts["passed"], "ok"
    return RESULT_LABELS.get(entry["test"], ("Unknown", "warn"))


def short_class_name(full_name):
    """frc.robot.subsystems.mech.IntakeRollerTest -> IntakeRollerTest"""
    return full_name.split(".")[-1]


def counts_text(counts):
    """Describes the test counts in a few words, such as "4 passed, 2 failed"."""
    if counts["total"] == 0:
        return "No tests ran"
    text = "%d passed, %d failed" % (counts["passed"], counts["failed"])
    if counts["skipped"] > 0:
        text += ", %d skipped" % counts["skipped"]
    return text


# ---------------------------------------------------------------------------
# This run's result
# ---------------------------------------------------------------------------


def load_tests(tests_path):
    """Reads tests.json (written by test_summary.py). Missing file means no tests ran."""
    empty = {"counts": {"total": 0, "passed": 0, "failed": 0, "skipped": 0}, "tests": []}
    if not tests_path or not os.path.isfile(tests_path):
        return empty
    with open(tests_path, encoding="utf-8") as tests_file:
        return json.load(tests_file)


def current_time_iso():
    """Used only when GitHub did not tell us when the commit was made."""
    return datetime.datetime.now(datetime.timezone.utc).replace(microsecond=0).isoformat()


def make_entry(tests):
    """Collects everything the dashboard shows about this run into one dictionary."""
    repo_url = env("GITHUB_SERVER_URL", "https://github.com") + "/" + env("GITHUB_REPOSITORY", "local/repo")
    run_id = int(env("GITHUB_RUN_ID", "0"))
    # Only the first line of the commit message. A run started by hand has none.
    title = env("COMMIT_TITLE", "Run started by hand").strip().split("\n")[0]
    failures = [test for test in tests["tests"] if test["status"] == "failed"]
    return {
        "run_id": run_id,
        "run_number": int(env("GITHUB_RUN_NUMBER", "0")),
        "run_url": "%s/actions/runs/%d" % (repo_url, run_id),
        "sha": env("COMMIT_SHA", "0000000"),
        "commit_url": "%s/commit/%s" % (repo_url, env("COMMIT_SHA", "")),
        "branch": env("BRANCH", "local"),
        "actor": env("GITHUB_ACTOR", "someone"),
        "title": title,
        "time": env("COMMIT_TIME") or current_time_iso(),
        # "build" and "test" are the results of the two jobs (Build Code and
        # Test Code). "format" and "compile" are the two checks inside Build Code.
        "build": env("BUILD_RESULT", "skipped"),
        "format": env("FORMAT_RESULT", "skipped"),
        "compile": env("COMPILE_RESULT", "skipped"),
        "test": env("TEST_RESULT", "skipped"),
        "counts": tests["counts"],
        "failures": failures,
    }


# ---------------------------------------------------------------------------
# History of older runs
# ---------------------------------------------------------------------------


def download_text(url):
    """Downloads a small text file. Returns None if the site says it does not exist (404)."""
    for attempt in range(1, DOWNLOAD_TRIES + 1):
        try:
            with urllib.request.urlopen(url, timeout=30) as response:
                return response.read().decode("utf-8")
        except urllib.error.HTTPError as error:
            if error.code == 404:
                return None
            problem = "the site answered with error %d" % error.code
        except (urllib.error.URLError, TimeoutError) as error:
            problem = str(error)
        print("Try %d of %d to download %s failed: %s" % (attempt, DOWNLOAD_TRIES, url, problem))
        if attempt < DOWNLOAD_TRIES:
            time.sleep(SECONDS_BETWEEN_TRIES)
    raise RuntimeError("Could not download " + url)


def load_old_history(history_file, site_url, must_succeed):
    """Returns the list of older runs, newest first.

    history_file is a path on disk, the word "none", or empty. Empty means
    "download it from the live site".
    """
    if history_file == "none":
        return []
    if history_file:
        with open(history_file, encoding="utf-8") as local_file:
            return json.load(local_file)

    # The ?run=... part makes the address new each time, so we get the real
    # file and not a copy that the website's cache saved a few minutes ago.
    url = "%s/ci/history.json?run=%s" % (site_url, env("GITHUB_RUN_ID", "0"))
    try:
        text = download_text(url)
    except RuntimeError as error:
        # When this build is about to be published, stop here. Publishing now
        # would replace the real history with an empty one.
        if must_succeed:
            sys.exit(str(error) + ". Stopping so the dashboard history is not wiped. Run the job again.")
        print(str(error) + ". Carrying on with an empty history, because this build is only a preview.")
        return []
    if text is None:
        print("The site has no history yet. Starting a new one.")
        return []
    try:
        return json.loads(text)
    except json.JSONDecodeError:
        print("The old history could not be read. Starting a new one.")
        return []


def add_to_history(old_history, entry):
    """Puts this run into the history, newest run first, and drops the oldest ones."""
    history = [old for old in old_history if old.get("run_id") != entry["run_id"]]
    history.append(entry)
    history.sort(key=lambda item: item.get("run_number", 0), reverse=True)
    return history[:MAX_HISTORY_ENTRIES]


# ---------------------------------------------------------------------------
# The dashboard page
# ---------------------------------------------------------------------------


def nav_html(home_link):
    """The row of links at the top of every page."""
    repo_url = env("GITHUB_SERVER_URL", "https://github.com") + "/" + env("GITHUB_REPOSITORY", "local/repo")
    return (
        '<nav><span class="brand">Team 1700 Gatorbotics robot code</span>'
        '<a href="%s">Team pages</a><a href="%sci/">Checks</a>'
        '<a href="%s">Code on GitHub</a><a href="%s/actions">All runs</a></nav>'
        % (home_link, home_link, repo_url, repo_url)
    )


def hero_html(entry, has_gradle_report):
    """The big box at the top: is the newest commit passing or failing?"""
    result = overall_result(entry)
    words = {"success": "is passing", "failure": "is failing"}.get(result, "did not finish its checks")
    color = RESULT_LABELS.get(result, ("", "warn"))[1]
    buttons = '<a class="button" href="%s">Open this run on GitHub</a>' % esc(entry["run_url"])
    if has_gradle_report:
        buttons += '<a class="button" href="report/index.html">Gradle test report</a>'
    return (
        '<section class="card hero %s"><h1><code>%s</code> %s</h1>'
        '<p class="commit">%s</p>'
        '<p class="meta muted small">Commit <a href="%s"><code>%s</code></a> by %s, %s</p>'
        '<div class="buttons">%s</div></section>'
        % (
            color,
            esc(entry["branch"]),
            words,
            esc(entry["title"]),
            esc(entry["commit_url"]),
            esc(entry["sha"][:7]),
            esc(entry["actor"]),
            time_tag(entry["time"]),
            buttons,
        )
    )


def tile_html(label, value, color, note, link):
    """One of the two small boxes under the big box. Clicking it jumps to its section."""
    return (
        '<a class="card tile" href="%s"><div class="label">%s</div>'
        '<div class="value %s">%s</div><div class="muted small">%s</div></a>'
        % (link, esc(label), color, esc(value), esc(note))
    )


def tiles_html(entry):
    """Two small boxes: the status of Build Code and the status of Test Code."""
    build_label, build_color = RESULT_LABELS.get(entry["build"], ("Unknown", "warn"))
    tests_label, tests_color = test_label(entry)
    return '<div class="tiles">%s%s</div>' % (
        tile_html("Build Code", build_label, build_color, "Formatting, and does it compile?", "#build"),
        tile_html("Test Code", tests_label, tests_color, counts_text(entry["counts"]), "#test"),
    )


def problem_card(group, heading, paragraphs, details="", error_message=""):
    """One box in the "Needs fixing" list. group is "Build Code" or "Test Code"."""
    text = "".join("<p>%s</p>" % paragraph for paragraph in paragraphs)
    if error_message:
        text += "<pre>%s</pre>" % esc(error_message)
    if details:
        text += "<details><summary>Show the full error</summary><pre>%s</pre></details>" % esc(details)
    return '<div class="card problem"><p class="where">%s</p><h3>%s</h3>%s</div>' % (
        esc(group),
        esc(heading),
        text,
    )


def build_problem_cards(entry):
    """The "Needs fixing" boxes for Build Code."""
    cards = []
    log_hint = (
        'Open <a href="%s">the run on GitHub</a>, click <strong>Build Code</strong>, '
        "and read the end of the <strong>%%s</strong> step." % esc(entry["run_url"])
    )
    if entry["format"] == "failure":
        how_to_fix = (
            "<strong>How to fix:</strong> run <code>WPILib: Build Robot Code</code> on your computer. "
            "It fixes the spacing for you. Then commit the files that changed and push again."
        )
        explanation = "Some files are not spaced the way the team's formatter (Spotless) wants."
        cards.append(problem_card("Build Code", "Formatting", [explanation, how_to_fix]))
    if entry["compile"] == "failure":
        explanation = "The code has a mistake that Java cannot read past (a compile error)."
        cards.append(problem_card("Build Code", "Compiles", [explanation, log_hint % "Compile the code"]))
    if entry["build"] == "failure" and not cards:
        explanation = "Build Code stopped before its checks could run."
        cards.append(problem_card("Build Code", "Could not start", [explanation, log_hint % "last"]))
    return cards


def test_problem_cards(entry):
    """The "Needs fixing" boxes for Test Code: one per failed test."""
    cards = []
    for test in entry["failures"]:
        heading = "%s: %s" % (short_class_name(test["class"]), test["name"])
        message = test["message"] or "The test failed without a message."
        cards.append(problem_card("Test Code", heading, [], test["details"], message))
    if entry["test"] == "failure" and not cards:
        explanation = "No test failed, but the tests could not run. Usually the test code does not compile."
        log_hint = (
            'Open <a href="%s">the run on GitHub</a>, click <strong>Test Code</strong>, '
            "and read the end of the <strong>Run the tests</strong> step." % esc(entry["run_url"])
        )
        cards.append(problem_card("Test Code", "The tests could not run", [explanation, log_hint]))
    return cards


def problems_html(entry):
    """Everything that failed, from both groups, right under the status."""
    cards = build_problem_cards(entry) + test_problem_cards(entry)
    if not cards:
        return ""
    return "<h2>Needs fixing (%d)</h2>%s" % (len(cards), "".join(cards))


def section_head(anchor, name, wpilib_command, label, color):
    """The heading of the Build Code or Test Code section, with its own status."""
    return (
        '<div class="section-head" id="%s"><div><h2>%s</h2>'
        '<p class="muted small">On your computer: <code>%s</code></p></div>'
        '<span class="pill big %s">%s</span></div>' % (anchor, esc(name), esc(wpilib_command), color, esc(label))
    )


def check_row(result, name, meaning):
    """One row in the Build Code list."""
    return '<tr><td class="nowrap">%s</td><td class="nowrap"><strong>%s</strong></td><td>%s</td></tr>' % (
        pill(result),
        esc(name),
        esc(meaning),
    )


def build_section_html(entry):
    """The Build Code section: its status and its two checks."""
    label, color = RESULT_LABELS.get(entry["build"], ("Unknown", "warn"))
    rows = check_row(entry["format"], "Formatting", "The code is spaced the way Spotless wants.")
    rows += check_row(entry["compile"], "Compiles", "Java can read the code and build the robot program.")
    return (
        section_head("build", "Build Code", "WPILib: Build Robot Code", label, color)
        + '<div class="card table-wrap"><table>%s</table></div>' % rows
    )


def group_tests_by_class(tests):
    """Returns a list of (class name, tests). Classes with a failed test come first."""
    by_class = {}
    for test in tests:
        by_class.setdefault(test["class"], []).append(test)
    status_order = {"failed": 0, "skipped": 1, "passed": 2}
    groups = []
    for class_name, class_tests in by_class.items():
        class_tests.sort(key=lambda item: (status_order[item["status"]], item["name"]))
        groups.append((class_name, class_tests))
    groups.sort(key=lambda group: (status_order[group[1][0]["status"]] != 0, group[0]))
    return groups


def test_class_html(class_name, class_tests):
    """One test class: a line with its counts that opens to show each test."""
    counts = {"total": len(class_tests), "passed": 0, "failed": 0, "skipped": 0}
    rows = ""
    for test in class_tests:
        counts[test["status"]] += 1
        label, color = TEST_LABELS[test["status"]]
        rows += (
            '<tr><td class="nowrap"><span class="pill %s">%s</span></td>'
            '<td class="title">%s</td><td class="nowrap muted">%.2f s</td></tr>'
            % (color, label, esc(test["name"]), test["seconds"])
        )
    has_failure = counts["failed"] > 0
    return (
        '<details class="test-class"%s><summary><span class="pill %s">%s</span>'
        '<strong title="%s">%s</strong><span class="muted">%s</span></summary>'
        "<table>%s</table></details>"
        % (
            " open" if has_failure else "",
            "bad" if has_failure else "ok",
            "Failed" if has_failure else "Passed",
            esc(class_name),
            esc(short_class_name(class_name)),
            esc(counts_text(counts)),
            rows,
        )
    )


def test_section_html(entry, tests):
    """The Test Code section: its status, then every test, grouped by test class."""
    label, color = test_label(entry)
    body = section_head("test", "Test Code", "WPILib: Test Robot Code", label, color)
    if tests:
        classes = "".join(test_class_html(name, class_tests) for name, class_tests in group_tests_by_class(tests))
        note = "%s. Click a test class to see each of its tests." % counts_text(entry["counts"])
        return body + '<p class="muted small">%s</p><div class="card table-wrap">%s</div>' % (esc(note), classes)
    if entry["counts"]["total"] > 0:
        # An older run: we kept its counts, but not its full list of tests.
        return body + '<div class="card muted">%s.</div>' % esc(counts_text(entry["counts"]))
    if entry["test"] == "success":
        # Say this plainly, so nobody reads "nothing failed" as "all good".
        return body + (
            '<div class="card muted">No tests ran. Tests are turned on by the '
            "<code>test { ... }</code> block in <code>build.gradle</code>.</div>"
        )
    return body + '<div class="card muted">The tests did not run. See "Needs fixing" above.</div>'


def history_html(history):
    """The table of recent runs, newest first."""
    rows = []
    for entry in history:
        branch_note = ""
        if entry["branch"] != "main":
            branch_note = ' <span class="muted">(%s)</span>' % esc(entry["branch"])
        build_label = RESULT_LABELS.get(entry["build"], ("Unknown", "warn"))[0]
        rows.append(
            '<tr><td class="nowrap">%s</td>'
            '<td class="title">%s%s<br><a href="%s"><code>%s</code></a> <span class="muted">by %s</span></td>'
            '<td class="nowrap">%s</td><td class="nowrap">%s</td><td class="nowrap">%s</td>'
            '<td class="nowrap"><a href="%s">Open run</a></td></tr>'
            % (
                pill(overall_result(entry)),
                esc(entry["title"]),
                branch_note,
                esc(entry["commit_url"]),
                esc(entry["sha"][:7]),
                esc(entry["actor"]),
                esc(build_label),
                esc(test_label(entry)[0]),
                time_tag(entry["time"]),
                esc(entry["run_url"]),
            )
        )
    return (
        '<h2 class="spaced">Recent commits</h2>'
        '<div class="card table-wrap"><table>'
        "<tr><th>Result</th><th>Commit</th><th>Build Code</th><th>Test Code</th><th>When</th><th></th></tr>"
        "%s</table></div>"
        '<p class="muted small" style="margin-top:8px">Shows the last %d runs. Older ones are on the '
        "All runs page.</p>" % ("".join(rows), MAX_HISTORY_ENTRIES)
    )


def dashboard_html(history, this_entry, this_tests, has_gradle_report):
    """Builds the whole dashboard page."""
    newest = history[0]
    # The full list of tests and the Gradle report only exist for the run
    # that is building this page. Normally that is also the newest run.
    newest_is_this_run = newest["run_id"] == this_entry["run_id"]
    tests = this_tests if newest_is_this_run else []
    body = nav_html("../")
    body += hero_html(newest, has_gradle_report and len(tests) > 0)
    body += tiles_html(newest)
    body += problems_html(newest)
    body += build_section_html(newest)
    body += test_section_html(newest, tests)
    body += history_html(history)
    body += "<footer>This page is rebuilt by GitHub Actions after every commit on main.</footer>"
    return page("Checks: Team 1700 robot code", body)


# ---------------------------------------------------------------------------
# The home page
# ---------------------------------------------------------------------------


def page_title(path):
    """Reads the <title> of an HTML file. Falls back to the file name."""
    with open(path, encoding="utf-8", errors="replace") as html_file:
        start = html_file.read(20000)
    match = re.search(r"<title[^>]*>(.*?)</title>", start, re.IGNORECASE | re.DOTALL)
    if match and match.group(1).strip():
        return html.unescape(" ".join(match.group(1).split()))
    return os.path.basename(path)


def find_pages(docs_folder):
    """Returns (folder, link, title) for every HTML file under docs/."""
    pages = []
    if not os.path.isdir(docs_folder):
        return pages
    for folder, _, file_names in os.walk(docs_folder):
        for file_name in file_names:
            if not file_name.lower().endswith((".html", ".htm")):
                continue
            path = os.path.join(folder, file_name)
            link = os.path.relpath(path, docs_folder).replace(os.sep, "/")
            if link == "index.html":
                continue
            group = os.path.dirname(link) or "General"
            pages.append((group, link, page_title(path)))
    return sorted(pages)


def home_status_text(entry):
    """One short line for the home page, such as "Build Code passed. Test Code: 2 failed"."""
    build_label = RESULT_LABELS.get(entry["build"], ("Unknown", "warn"))[0]
    return "Build Code: %s. Test Code: %s." % (build_label.lower(), test_label(entry)[0].lower())


def home_html(pages, newest):
    """Builds the home page: the checks status, then a list of every team page."""
    repo_url = env("GITHUB_SERVER_URL", "https://github.com") + "/" + env("GITHUB_REPOSITORY", "local/repo")
    body = nav_html("./")
    body += "<h1>Team pages</h1>"
    body += (
        '<h2>Robot code checks</h2><div class="card status-link">%s'
        "<span>Newest commit on %s: %s</span>"
        '<a href="ci/" style="margin-left:auto">Open the checks dashboard</a></div>'
        % (pill(overall_result(newest)), esc(newest["branch"]), esc(home_status_text(newest)))
    )
    if not pages:
        body += (
            '<h2>Pages</h2><div class="card muted">No pages yet. Any HTML file added under '
            '<code>docs/</code> on <code>main</code> shows up here. See <a href="%s/blob/main/docs/README.md">'
            "docs/README.md</a>.</div>" % repo_url
        )
    last_group = None
    for group, link, title in pages:
        if group != last_group:
            if last_group is not None:
                body += "</ul></div>"
            body += '<h2>%s</h2><div class="card"><ul class="pages">' % esc(group)
            last_group = group
        body += '<li><a href="%s">%s</a><div class="path">%s</div></li>' % (esc(link), esc(title), esc(link))
    if pages:
        body += "</ul></div>"
    body += (
        "<footer>To add a page, put an HTML file under <code>docs/</code> and merge it into "
        "<code>main</code>. This list updates by itself.</footer>"
    )
    return page("Team 1700 Gatorbotics robot code", body)


# ---------------------------------------------------------------------------
# Putting the site together
# ---------------------------------------------------------------------------


def write_text(path, text):
    """Writes a text file, making its folder first if needed."""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as output_file:
        output_file.write(text)


def copy_docs(docs_folder, site_folder):
    """Copies everything in docs/ into the site, keeping the same folders."""
    os.makedirs(site_folder, exist_ok=True)
    if not os.path.isdir(docs_folder):
        print("No %s folder, so the site has no team pages yet." % docs_folder)
        return
    if os.path.exists(os.path.join(docs_folder, "ci")):
        print("WARNING: docs/ci is replaced by the checks dashboard. Rename that folder.")
    shutil.copytree(docs_folder, site_folder, dirs_exist_ok=True)


def copy_gradle_report(report_folder, site_folder):
    """Copies Gradle's own test report into the site. Returns True if there was one."""
    if not report_folder or not os.path.isfile(os.path.join(report_folder, "index.html")):
        return False
    shutil.copytree(report_folder, os.path.join(site_folder, "ci", "report"), dirs_exist_ok=True)
    return True


def parse_arguments():
    parser = argparse.ArgumentParser(description="Builds the team website for GitHub Pages.")
    parser.add_argument("--docs", default="docs", help="folder of team pages to copy")
    parser.add_argument("--tests", default="", help="tests.json written by test_summary.py")
    parser.add_argument("--gradle-report", default="", help="folder with Gradle's HTML test report")
    parser.add_argument("--out", required=True, help="folder to write the site into")
    parser.add_argument("--history-file", default="", help='old history.json on disk, or "none"')
    parser.add_argument(
        "--will-publish",
        action="store_true",
        help="this build goes live, so stop if the old history cannot be downloaded",
    )
    return parser.parse_args()


def main():
    arguments = parse_arguments()
    site_url = env("SITE_URL").rstrip("/")

    tests = load_tests(arguments.tests)
    entry = make_entry(tests)
    old_history = load_old_history(arguments.history_file, site_url, arguments.will_publish)
    history = add_to_history(old_history, entry)

    # Start from an empty folder so files from an older build cannot linger.
    shutil.rmtree(arguments.out, ignore_errors=True)
    copy_docs(arguments.docs, arguments.out)
    shutil.rmtree(os.path.join(arguments.out, "ci"), ignore_errors=True)
    has_gradle_report = copy_gradle_report(arguments.gradle_report, arguments.out)

    write_text(os.path.join(arguments.out, "ci", "history.json"), json.dumps(history, indent=1))
    write_text(
        os.path.join(arguments.out, "ci", "index.html"),
        dashboard_html(history, entry, tests["tests"], has_gradle_report),
    )
    # A hand-written docs/index.html wins over the generated home page.
    home_path = os.path.join(arguments.out, "index.html")
    if not os.path.isfile(home_path):
        write_text(home_path, home_html(find_pages(arguments.docs), history[0]))

    print("Site written to %s (%d runs in the history)." % (arguments.out, len(history)))


main()
