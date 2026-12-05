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
.pill {
  display: inline-block; padding: 1px 10px; border-radius: 999px;
  font-size: 13px; font-weight: 600; white-space: nowrap;
}
.pill.ok { color: var(--ok); background: var(--ok-bg); }
.pill.bad { color: var(--bad); background: var(--bad-bg); }
.pill.warn { color: var(--warn); background: var(--warn-bg); }
.section-head { display: flex; justify-content: space-between; align-items: center; gap: 12px; margin: 40px 0 12px; }
.section-head h2 { margin: 0; }
.section-head + p { margin: -4px 0 12px; }
h2.spaced { margin-top: 40px; }
.pill.big { font-size: 15px; padding: 4px 14px; }
details.row { margin: 0; border-bottom: 1px solid var(--line); }
details.row:last-child { border-bottom: none; }
details.row > summary { display: flex; gap: 12px; align-items: center; padding: 11px 14px; color: var(--text); }
details.row > summary::-webkit-details-marker { display: none; }
details.row > summary::before { content: "▸"; color: var(--muted); width: 10px; }
details.row[open] > summary::before { content: "▾"; }
details.row > summary:hover { background: var(--bg); }
details.row .pill { min-width: 72px; text-align: center; }
details.row .name { flex: 1; overflow-wrap: anywhere; }
details.row .side { white-space: nowrap; font-size: 13px; }
details.row .detail { padding: 0 16px 16px 36px; font-size: 14px; }
details.row .detail p { margin-top: 8px; }
details.row .detail ul { margin: 6px 0 0; padding-left: 20px; }
details.row .detail li { margin-top: 4px; }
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
.welcome { background: linear-gradient(135deg, #0c4a2e 0%, #17804a 100%); color: #ffffff; border-radius: 16px; padding: 44px 40px; }
.welcome .eyebrow { color: #ffffff; opacity: 0.8; }
.welcome h1 { font-size: 38px; margin-top: 10px; }
.welcome p { margin-top: 10px; max-width: 560px; font-size: 17px; opacity: 0.92; }
.welcome .buttons { margin-top: 24px; }
.welcome .button { background: rgba(255, 255, 255, 0.12); color: #ffffff; border-color: rgba(255, 255, 255, 0.35); }
.welcome .button:hover { border-color: #ffffff; }
.welcome .button.primary { background: #ffffff; color: #0c4a2e; border-color: #ffffff; }
.eyebrow { font-size: 12px; font-weight: 600; letter-spacing: 0.1em; text-transform: uppercase; color: var(--muted); }
a.card { display: block; color: var(--text); transition: border-color 0.15s, transform 0.15s, box-shadow 0.15s; }
a.card:hover { text-decoration: none; border-color: var(--link); transform: translateY(-2px); box-shadow: 0 6px 18px rgba(0, 0, 0, 0.08); }
a.card.health { display: flex; flex-wrap: wrap; align-items: center; gap: 14px 18px; border-left: 6px solid var(--warn); }
a.card.health.ok { border-left-color: var(--ok); }
a.card.health.bad { border-left-color: var(--bad); }
.health .mark { width: 40px; height: 40px; border-radius: 50%; display: flex; align-items: center; justify-content: center; font-size: 20px; font-weight: 700; color: var(--warn); background: var(--warn-bg); }
.health.ok .mark { color: var(--ok); background: var(--ok-bg); }
.health.bad .mark { color: var(--bad); background: var(--bad-bg); }
.health-text { display: flex; flex-direction: column; flex: 1; min-width: 220px; }
.health-text strong { font-size: 18px; }
.chips { display: flex; flex-wrap: wrap; gap: 6px 16px; font-size: 14px; }
.chip { white-space: nowrap; }
.health .go { color: var(--link); font-weight: 600; font-size: 14px; white-space: nowrap; }
.page-grid { display: grid; grid-template-columns: repeat(auto-fill, minmax(270px, 1fr)); gap: 14px; }
a.page-card { display: flex; flex-direction: column; gap: 6px; min-height: 150px; }
.page-card strong { font-size: 17px; line-height: 1.3; }
.page-card .path { margin-top: auto; padding-top: 10px; font-size: 12px; color: var(--muted); font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; overflow-wrap: anywhere; }
.page-card.add { border-style: dashed; background: transparent; }
.page-card .plus { width: 30px; height: 30px; border-radius: 50%; display: flex; align-items: center; justify-content: center; font-size: 20px; color: var(--link); border: 1px solid var(--line); }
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


def load_build_details(build_path):
    """Reads build.json (written by build_summary.py). A missing file means no details."""
    if not build_path or not os.path.isfile(build_path):
        return {}
    with open(build_path, encoding="utf-8") as build_file:
        return json.load(build_file)


def make_entry(tests, build_details):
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
        "repo_url": repo_url,
        "counts": tests["counts"],
        "failures": failures,
        "format_files": build_details.get("format_files", []),
        "compile_errors": build_details.get("compile_errors", []),
        "test_compile_errors": tests.get("compile_errors", []),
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
        '<nav><span class="brand">Gatorbotics Code Home</span>'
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


def code_link(entry, path, line):
    """A link to one line of a file on GitHub, as it was in this commit."""
    url = "%s/blob/%s/%s" % (entry["repo_url"], entry["sha"], path)
    text = os.path.basename(path)
    if line:
        url += "#L%d" % line
        text += ", line %d" % line
    return '<a href="%s">%s</a>' % (esc(url), esc(text))


def log_hint(entry, job_name, step_name):
    """Tells the reader where to find the full log of one step on GitHub."""
    return (
        'Open <a href="%s">the run on GitHub</a>, click <strong>%s</strong>, '
        "and read the end of the <strong>%s</strong> step." % (esc(entry["run_url"]), job_name, step_name)
    )


def row_html(label, color, name_html, side_text, detail_html):
    """One line in a list. Clicking it opens the details underneath."""
    return (
        '<details class="row"><summary><span class="pill %s">%s</span>'
        '<span class="name">%s</span><span class="side muted">%s</span></summary>'
        '<div class="detail">%s</div></details>' % (color, esc(label), name_html, esc(side_text), detail_html)
    )


def rows_card(rows):
    """Puts rows in one box: failed first, then skipped, then passed.

    rows is a list of (color, html). The color says which group a row is in.
    """
    color_order = {"bad": 0, "warn": 1, "ok": 2}
    rows = sorted(rows, key=lambda row: color_order[row[0]])
    return '<div class="card table-wrap">%s</div>' % "".join(html_text for _, html_text in rows)


def section_head(anchor, name, wpilib_command, label, color):
    """The heading of the Build Code or Test Code section, with its own status."""
    return (
        '<div class="section-head" id="%s"><div><h2>%s</h2>'
        '<p class="muted small">On your computer: <code>%s</code></p></div>'
        '<span class="pill big %s">%s</span></div>' % (anchor, esc(name), esc(wpilib_command), color, esc(label))
    )


def format_detail(entry):
    """What the Formatting row shows when it is opened."""
    if entry["format"] == "success":
        return "<p>Every file is spaced the way the team's formatter (Spotless) wants.</p>"
    if entry["format"] != "failure":
        return "<p>This check did not run.</p>"
    detail = (
        "<p>Some files are not spaced the way the team's formatter (Spotless) wants.</p>"
        "<p><strong>How to fix:</strong> run <code>WPILib: Build Robot Code</code> on your computer. "
        "It fixes the spacing for you. Then commit the files that changed and push again.</p>"
    )
    if not entry["format_files"]:
        return detail + "<p>%s</p>" % log_hint(entry, "Build Code", "Check formatting")
    items = "".join("<li>%s</li>" % code_link(entry, item["path"], item["line"]) for item in entry["format_files"])
    return detail + "<p>Files to fix:</p><ul>%s</ul>" % items


def compile_errors_html(entry, errors):
    """A list of compile errors, each with a link to its line."""
    items = ""
    for error in errors:
        items += "<li>%s: <code>%s</code></li>" % (
            code_link(entry, error["path"], error["line"]),
            esc(error["message"]),
        )
    return "<ul>%s</ul>" % items


def compile_detail(entry):
    """What the Compiles row shows when it is opened."""
    if entry["compile"] == "success":
        return "<p>Java can read the code and build the robot program.</p>"
    if entry["compile"] != "failure":
        return "<p>This check did not run.</p>"
    detail = "<p>The code has a mistake that Java cannot read past (a compile error).</p>"
    if not entry["compile_errors"]:
        return detail + "<p>%s</p>" % log_hint(entry, "Build Code", "Compile the code")
    return detail + "<p>Errors:</p>" + compile_errors_html(entry, entry["compile_errors"])


def build_section_html(entry):
    """The Build Code section: its status, then its two checks."""
    label, color = RESULT_LABELS.get(entry["build"], ("Unknown", "warn"))
    rows = []
    for name, result, detail in [
        ("Formatting", entry["format"], format_detail(entry)),
        ("Compiles", entry["compile"], compile_detail(entry)),
    ]:
        row_label, row_color = RESULT_LABELS.get(result, ("Unknown", "warn"))
        rows.append((row_color, row_html(row_label, row_color, "<strong>%s</strong>" % name, "", detail)))
    return section_head("build", "Build Code", "WPILib: Build Robot Code", label, color) + rows_card(rows)


def test_detail(entry, test):
    """What one test's row shows when it is opened."""
    detail = '<p class="muted">Test class: %s</p>' % esc(test["class"])
    if test["status"] == "failed":
        detail += "<pre>%s</pre>" % esc(test["message"] or "The test failed without a message.")
        for link in test.get("links", []):
            detail += "<p>%s: %s</p>" % (esc(link["label"]), code_link(entry, link["path"], link["line"]))
    if test.get("path"):
        detail += "<p>The test: %s</p>" % code_link(entry, test["path"], test.get("line", 0))
    if test["details"]:
        detail += "<details><summary>Show the full error</summary><pre>%s</pre></details>" % esc(test["details"])
    return detail


def test_row(entry, test):
    """One test, as a (color, html) row."""
    label, color = TEST_LABELS[test["status"]]
    name = "<strong>%s</strong> %s" % (esc(short_class_name(test["class"])), esc(test["name"]))
    return color, row_html(label, color, name, "%.2f s" % test["seconds"], test_detail(entry, test))


def tests_could_not_run_row(entry):
    """The row shown when Test Code failed, but not because a test failed."""
    detail = "<p>No test failed, but the tests could not run. Usually the code does not compile.</p>"
    if entry["test_compile_errors"]:
        detail += "<p>Errors:</p>" + compile_errors_html(entry, entry["test_compile_errors"])
    else:
        detail += "<p>%s</p>" % log_hint(entry, "Test Code", "Run the tests")
    return "bad", row_html("Failed", "bad", "<strong>The tests could not run</strong>", "", detail)


def test_section_html(entry, tests):
    """The Test Code section: its status, then every test."""
    label, color = test_label(entry)
    body = section_head("test", "Test Code", "WPILib: Test Robot Code", label, color)
    # For an older run we kept only its failed tests, not the full list.
    shown_tests = tests if tests else entry["failures"]
    rows = [test_row(entry, test) for test in shown_tests]
    if entry["test"] == "failure" and not entry["failures"]:
        rows.append(tests_could_not_run_row(entry))
    if rows:
        note = counts_text(entry["counts"]) + ". Click a row for details."
        return body + '<p class="muted small">%s</p>%s' % (esc(note), rows_card(rows))
    if entry["test"] == "success":
        # Say this plainly, so nobody reads "nothing failed" as "all good".
        return body + (
            '<div class="card muted">No tests ran. Check the <code>test { ... }</code> block in '
            "<code>build.gradle</code>, and that the test files are in <code>src/test/java</code>.</div>"
        )
    return body + '<div class="card muted">The tests did not run.</div>'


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
    body += build_section_html(newest)
    body += test_section_html(newest, tests)
    body += history_html(history)
    body += "<footer>This page is rebuilt by GitHub Actions after every commit on main.</footer>"
    return page("Checks: Gatorbotics Code Home", body)


# ---------------------------------------------------------------------------
# The home page
# ---------------------------------------------------------------------------


def page_title_and_description(path):
    """Reads the <title> and the description of an HTML file.

    The description comes from a line like
      <meta name="description" content="How the elevator simulation works">
    The title falls back to the file name. The description may be empty.
    """
    with open(path, encoding="utf-8", errors="replace") as html_file:
        start = html_file.read(20000)
    title = os.path.basename(path)
    title_match = re.search(r"<title[^>]*>(.*?)</title>", start, re.IGNORECASE | re.DOTALL)
    if title_match and title_match.group(1).strip():
        title = html.unescape(" ".join(title_match.group(1).split()))
    description = ""
    description_match = re.search(
        r"<meta\s+name=[\"']description[\"']\s+content=[\"'](.*?)[\"']", start, re.IGNORECASE | re.DOTALL
    )
    if description_match:
        description = html.unescape(" ".join(description_match.group(1).split()))
    return title, description


def find_pages(docs_folder):
    """Returns one dictionary for every HTML file under docs/, sorted by folder and title."""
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
            title, description = page_title_and_description(path)
            pages.append(
                {"folder": os.path.dirname(link), "link": link, "title": title, "description": description}
            )
    return sorted(pages, key=lambda item: (item["folder"], item["title"].lower()))


def welcome_html(repo_url):
    """The green banner at the top of the home page."""
    return (
        '<section class="welcome"><div class="eyebrow">FRC Team 1700</div>'
        "<h1>Gatorbotics Code Home</h1>"
        "<p>The team's guides and pages, and whether the code on main is healthy, in one place.</p>"
        '<div class="buttons"><a class="button primary" href="ci/">Checks dashboard</a>'
        '<a class="button" href="%s">Code on GitHub</a>'
        '<a class="button" href="%s/pulls">Pull requests</a></div></section>' % (repo_url, repo_url)
    )


def chip_html(name, label, color):
    """A small label such as "Build Code: Passed"."""
    return '<span class="chip"><span class="muted">%s</span> <span class="pill %s">%s</span></span>' % (
        esc(name),
        color,
        esc(label),
    )


def health_card_html(entry):
    """One big clickable card: is the newest commit passing, and a way into the dashboard."""
    result = overall_result(entry)
    words = {"success": "is passing", "failure": "is failing"}.get(result, "did not finish its checks")
    color = RESULT_LABELS.get(result, ("", "warn"))[1]
    mark = {"ok": "&#10003;", "bad": "&#10005;"}.get(color, "!")
    build_label, build_color = RESULT_LABELS.get(entry["build"], ("Unknown", "warn"))
    tests_label, tests_color = test_label(entry)
    return (
        '<a class="card health %s" href="ci/"><span class="mark">%s</span>'
        '<span class="health-text"><strong><code>%s</code> %s</strong>'
        '<span class="muted small">%s &middot; %s</span></span>'
        '<span class="chips">%s%s</span><span class="go">Open dashboard &rarr;</span></a>'
        % (
            color,
            mark,
            esc(entry["branch"]),
            words,
            esc(entry["title"]),
            time_tag(entry["time"]),
            chip_html("Build Code", build_label, build_color),
            chip_html("Test Code", tests_label, tests_color),
        )
    )


def page_card_html(page_info):
    """One team page, as a card you can click."""
    folder = page_info["folder"] or "General"
    description = ""
    if page_info["description"]:
        description = '<span class="muted small">%s</span>' % esc(page_info["description"])
    return (
        '<a class="card page-card" href="%s"><span class="eyebrow">%s</span>'
        '<strong>%s</strong>%s<span class="path">%s</span></a>'
        % (esc(page_info["link"]), esc(folder), esc(page_info["title"]), description, esc(page_info["link"]))
    )


def add_page_card_html(repo_url, has_pages):
    """The last card: how to add a page. It is also what shows when there are no pages yet."""
    heading = "Add a page" if has_pages else "No pages yet. Add the first one"
    return (
        '<a class="card page-card add" href="%s/blob/main/docs/README.md"><span class="plus">+</span>'
        "<strong>%s</strong>"
        '<span class="muted small">Put an HTML file under <code>docs/</code> and merge it into '
        "<code>main</code>. It shows up here by itself.</span></a>" % (repo_url, heading)
    )


def home_html(pages, newest):
    """Builds the home page: a welcome, the health of the code, then a card for every team page."""
    repo_url = env("GITHUB_SERVER_URL", "https://github.com") + "/" + env("GITHUB_REPOSITORY", "local/repo")
    cards = "".join(page_card_html(page_info) for page_info in pages)
    cards += add_page_card_html(repo_url, len(pages) > 0)
    body = welcome_html(repo_url)
    body += "<h2>Is the code healthy?</h2>" + health_card_html(newest)
    body += '<h2>Guides and pages</h2><div class="page-grid">%s</div>' % cards
    body += "<footer>This site is rebuilt by GitHub Actions after every commit on main.</footer>"
    return page("Gatorbotics Code Home", body)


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
    parser.add_argument("--build", default="", help="build.json written by build_summary.py")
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
    entry = make_entry(tests, load_build_details(arguments.build))
    old_history = load_old_history(arguments.history_file, site_url, arguments.will_publish)
    if arguments.will_publish:
        # The live dashboard follows one branch (main). Results from any other
        # branch, such as a test publish, are dropped here.
        old_history = [old for old in old_history if old.get("branch") == entry["branch"]]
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
