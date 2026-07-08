# Building, Viewing & Deploying the Documentation

This project ships two complementary kinds of documentation:

1. **In-code API reference** — every public class, method, struct and the C API
   carry [Doxygen](https://www.doxygen.nl/) comments. Doxygen turns them into a
   browsable HTML site (with class diagrams, a source browser and search).
2. **Markdown guides** — the files in [docs/](.) plus the top-level
   [README.md](../README.md), [CONTRIBUTING.md](../CONTRIBUTING.md) and
   [CHANGELOG.md](../CHANGELOG.md). These are also folded into the Doxygen site
   as "Related Pages".

This page explains how to install the tools, generate the site, view it
locally, and publish it to GitHub Pages — plus how to fix the common problems.

---

## 1. Install the dependencies

You need **Doxygen** (required) and **Graphviz** (optional — it draws the
class/collaboration diagrams; without it the site still builds, just without
those graphs).

> Recommended Doxygen version: **1.9.8 or newer** (the config uses
> `MARKDOWN_ID_STYLE = GITHUB`, added in 1.9.8).

| Platform | Command |
| --- | --- |
| **Debian / Ubuntu / WSL** | `sudo apt-get update && sudo apt-get install -y doxygen graphviz` |
| **Fedora / RHEL / CentOS** | `sudo dnf install -y doxygen graphviz` |
| **Arch / Manjaro** | `sudo pacman -S doxygen graphviz` |
| **openSUSE** | `sudo zypper install doxygen graphviz` |
| **macOS (Homebrew)** | `brew install doxygen graphviz` |
| **Windows (winget)** | `winget install DimitriVanHeesch.Doxygen Graphviz.Graphviz` |
| **Windows (Chocolatey)** | `choco install doxygen.install graphviz` |
| **Windows (Scoop)** | `scoop install doxygen graphviz` |

Verify the install:

```bash
doxygen --version     # e.g. 1.9.8
dot -V                # e.g. dot - graphviz version 2.43.0  (optional)
```

> On Windows you may need to open a new terminal (or add Graphviz's `bin`
> folder to `PATH`) so `dot` is found.

---

## 2. Generate the site

Both methods write the HTML to **`docs/api/html/`** (this folder is
git-ignored — it is generated output, not source).

### Option A — run Doxygen directly (simplest)

Run from the **repository root** (the paths in `docs/Doxyfile` are relative to
it):

```bash
doxygen docs/Doxyfile
```

### Option B — through CMake

```bash
cmake -S . -B build -DMUTO_LINK_CPP_BUILD_DOCS=ON
cmake --build build --target docs
```

This adds a `docs` build target that calls Doxygen for you (it uses
`find_package(Doxygen)`, so the tools from step 1 must be installed).

A successful run finishes with **0 warnings**. If you see warnings, see
[Troubleshooting](#5-troubleshooting).

---

## 3. View it locally

Open the entry page in a browser:

```bash
# Linux
xdg-open docs/api/html/index.html
# macOS
open docs/api/html/index.html
# Windows
start docs/api/html/index.html
# WSL (opens in the Windows browser)
explorer.exe docs/api/html/index.html      # or: wslview docs/api/html/index.html
```

Or serve it over a tiny local web server (handy on a remote/headless machine):

```bash
python3 -m http.server 8000 --directory docs/api/html
# then browse to http://localhost:8000
```

---

## 4. Deploy to GitHub Pages

The repository ships a ready-to-use GitHub Actions workflow,
[.github/workflows/docs.yml](../.github/workflows/docs.yml), that **builds the
docs and publishes them to GitHub Pages automatically on every push to `main`**
(and can also be run on demand from the Actions tab).

Once it succeeds, the site is live at:

```
https://<OWNER>.github.io/muto_link_cpp/
```

For this repository that is **https://dirennoukpo.github.io/muto_link_cpp/**.

### What the workflow does

1. Installs Doxygen + Graphviz on the runner.
2. Runs `doxygen docs/Doxyfile`.
3. Uploads `docs/api/html/` as the Pages artifact.
4. Deploys it to the `github-pages` environment.

The workflow requests the permissions Pages needs (`pages: write`,
`id-token: write`) and calls `actions/configure-pages` with `enablement: true`,
which turns Pages on automatically on the first successful run.

### One-time setup

- **Actions must be enabled** for the repository (Settings → Actions → General).
- **Pages source = "GitHub Actions"**. The workflow tries to set this for you.
  If it cannot (some accounts require it manually), enable it once at
  **Settings → Pages → Build and deployment → Source → GitHub Actions**, then
  re-run the workflow.

### Re-running / triggering it

- **Automatically:** push any commit to `main`.
- **Manually:** repository → **Actions** tab → **Documentation** workflow →
  **Run workflow** (or **Re-run all jobs** on a previous run).

### Alternative: publish without GitHub Actions (`gh-pages` branch)

If you cannot use Actions (see the billing note in
[Troubleshooting](#5-troubleshooting)), you can publish the pre-built HTML from
a dedicated branch — this uses GitHub's classic "deploy from a branch" Pages
build instead of your Actions minutes:

```bash
# 1. Build the site locally
doxygen docs/Doxyfile

# 2. Publish docs/api/html to a gh-pages branch (keeps main untouched)
touch docs/api/html/.nojekyll          # tell Pages NOT to run Jekyll
git worktree add /tmp/muto-ghpages gh-pages 2>/dev/null || git worktree add -b gh-pages /tmp/muto-ghpages
rm -rf /tmp/muto-ghpages/*
cp -r docs/api/html/. /tmp/muto-ghpages/
git -C /tmp/muto-ghpages add -A
git -C /tmp/muto-ghpages commit -m "docs: publish generated site"
git -C /tmp/muto-ghpages push origin gh-pages
git worktree remove /tmp/muto-ghpages
```

Then set **Settings → Pages → Source → Deploy from a branch → `gh-pages` /
(root)**. The `.nojekyll` file is important so GitHub serves the HTML as-is.

---

## 5. Troubleshooting

| Symptom | Cause | Fix |
| --- | --- | --- |
| `doxygen: command not found` | Doxygen not installed | Install it — see [step 1](#1-install-the-dependencies). |
| Site builds but **no diagrams** | Graphviz (`dot`) missing | Install `graphviz`; confirm with `dot -V`. |
| `warning: ... has multiple @param documentation sections` | A parameter is documented in both the header and the `.cpp` | Keep the full `@param`/`@return`/`@throws` on the **header** declaration only. |
| `warning: unable to resolve reference to '...'` in a `.md` | A Markdown link target isn't in Doxygen's `INPUT`, or a heading anchor doesn't match | Add the file to `INPUT` in `docs/Doxyfile`, or rely on `MARKDOWN_ID_STYLE = GITHUB` so in-page heading links resolve. |
| `Tag '...' has become obsolete` | The Doxyfile uses a tag removed in your Doxygen version | Delete that line, or regenerate defaults with `doxygen -u docs/Doxyfile`. |
| CMake: `Could NOT find Doxygen` | `-DMUTO_LINK_CPP_BUILD_DOCS=ON` but Doxygen isn't installed | Install Doxygen, or drop the option and run `doxygen docs/Doxyfile` directly. |
| **Actions run fails:** *"The job was not started because your account is locked due to a billing issue."* | GitHub has locked the **account's** Actions over billing (an unpaid invoice, a failed payment method, or a `$0` spending limit) — this blocks Actions even for public repos | Fix it at **https://github.com/settings/billing** (Billing and plans), then **Re-run all jobs**. Or use the [`gh-pages` branch method](#alternative-publish-without-github-actions-gh-pages-branch), which doesn't use Actions. |
| Pages URL returns **404** | First deploy hasn't finished, or Pages isn't enabled | Wait for the **Documentation** workflow to go green, then confirm **Settings → Pages** shows the site. |
| Pages shows raw file list / broken styling (branch method) | Jekyll mangled the Doxygen output | Ensure `.nojekyll` exists at the branch root. |

---

## Where each piece lives

| Item | Path |
| --- | --- |
| Doxygen configuration | [docs/Doxyfile](Doxyfile) |
| CMake `docs` target | [CMakeLists.txt](../CMakeLists.txt) (option `MUTO_LINK_CPP_BUILD_DOCS`) |
| Pages deployment workflow | [.github/workflows/docs.yml](../.github/workflows/docs.yml) |
| Generated HTML (git-ignored) | `docs/api/html/` |
| Markdown guides | [docs/](.) + [README.md](../README.md) |

See also: [getting-started.md](getting-started.md) ·
[CONTRIBUTING.md](../CONTRIBUTING.md).
