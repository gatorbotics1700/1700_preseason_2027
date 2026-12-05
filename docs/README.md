# Team web pages

Every file in this folder is published as a web page at:

https://gatorbotics1700.github.io/1700_preseason_2027/

GitHub does this by itself each time a change lands on `main`. It takes about two minutes.

## How to add a page

1. Put your HTML file in this folder, or in a folder inside it. Use a folder per topic, for example `docs/elevator/`.
2. Give the file a `<title>` and, if you like, a one-line description. The home page shows a card for every page with both. They go inside `<head>`:

   ```html
   <title>Elevator guide</title>
   <meta name="description" content="How the elevator simulation works.">
   ```
3. Commit it on your branch and open a pull request, like any other change.
4. After the pull request merges into `main`, the page is live.

The address matches the path, without `docs`:

| File in the repo | Address |
|---|---|
| `docs/pit-checklist.html` | `https://gatorbotics1700.github.io/1700_preseason_2027/pit-checklist.html` |
| `docs/elevator/guide.html` | `https://gatorbotics1700.github.io/1700_preseason_2027/elevator/guide.html` |

## Things to know

- **Only `main` is published.** A page on a branch is not live until it merges.
- **Keep each page in one file**, or put its pictures next to it and link to them with a relative path (`<img src="photo.png">`). Links that start with `/` will not work.
- **Markdown files (`.md`) are not turned into web pages.** Read them on GitHub, which already draws them nicely.
- **Don't name a folder `docs/ci`.** That address is used by the checks dashboard.
- **The site is public**, like the repo. Don't put anything private here.

## The checks dashboard

https://gatorbotics1700.github.io/1700_preseason_2027/ci/

It shows whether the newest commit on `main` built and passed its tests, which tests failed and why, and the last 50 commits. It is built by `.github/workflows/ci.yml` and the two scripts in `.github/scripts/`.
