# Team 1700 Gatorbotics robot code (2027 preseason)

[![CI](https://github.com/gatorbotics1700/1700_preseason_2027/actions/workflows/ci.yml/badge.svg?branch=main)](https://gatorbotics1700.github.io/1700_preseason_2027/ci/)

The badge above is green when the newest code on `main` builds and passes its tests. Click it to see why.

## Where to find things

| I want to... | Go to |
|---|---|
| See the team's guides and pages | [Gatorbotics Code Home](https://gatorbotics1700.github.io/1700_preseason_2027/) |
| See whether `main` is healthy, and what failed | [Checks dashboard](https://gatorbotics1700.github.io/1700_preseason_2027/ci/) |
| See the checks on my pull request | The **Checks** tab on the pull request |
| See every check that has run | The [Actions tab](https://github.com/gatorbotics1700/1700_preseason_2027/actions) |

## Getting started

- **New here, or working with Claude Code?** Read [CLAUDE.md](CLAUDE.md). Part 1 says how to set up and what to type.
- **Starting a new mechanism?** Copy the starter files. See the [template README](src/main/java/frc/robot/subsystems/template/README.md).
- **Checking a mechanism is done?** Use [mechanism-checklist.md](mechanism-checklist.md).
- **Adding a web page for the team?** See [docs/README.md](docs/README.md).

## The checks, in short

Every pull request into `main`, and every commit on `main`, runs two checks on GitHub. They are named after what you run on your computer:

- **Build Code** (`WPILib: Build Robot Code`): is the code formatted, and does it compile?
- **Test Code** (`WPILib: Test Robot Code`): do the tests pass?

If one fails, open the run from the pull request's **Checks** tab. Its summary page lists what failed, with a link to the line of code.

**You'll get an email from GitHub when a check fails on something you pushed.** That's normal. Open the link in the email. The summary page says what failed and links to the line of code. Checks that pass don't send anything.

If you'd rather see failures on GitHub than in your inbox:

1. Open https://github.com/settings/notifications
2. Scroll to **System**, then **Actions**.
3. Untick **Email** and keep **On GitHub**. Leave **Only notify for failed workflows** ticked.
