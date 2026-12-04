# Publish the project to GitHub and activate GitHub Pages

## Local Windows / Codex workflow

1. Download and extract the project ZIP. Open **PowerShell** in the extracted `robotic-wall-painting-simulator` directory.
2. Confirm Python and Git are installed:

```powershell
py -3.11 --version
git --version
```

3. Create an environment and run the project:

```powershell
py -3.11 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -e ".[dev]"
.\.venv\Scripts\python.exe -m pytest
.\.venv\Scripts\python.exe -m wall_painting.release --out docs
```

4. Preview the website:

```powershell
cd docs
..\.venv\Scripts\python.exe -m http.server 8000
```

Open **http://localhost:8000**. Stop the local server with Ctrl+C and run `cd ..`.

## Create your public GitHub repository

First complete `RELEASE_CHECKLIST.md`. On GitHub create an **empty** public repository named `robotic-wall-painting-simulator` (do not auto-generate a README or .gitignore). Use your real GitHub username in the commands below:

```powershell
git init
git branch -M main
git add .
git commit -m "Publish educational robotics wall-painting case study"
git remote add origin https://github.com/Masoudzavi/robotic-wall-painting-simulator.git
git push -u origin main
```

Git may ask you to authenticate or configure a name/email. Avoid placing credentials in the repository files.

## Publish website

1. Open the GitHub repository → **Settings → Pages**.
2. Set **Build and deployment → Source → GitHub Actions**.
3. Confirm **Actions** are enabled for the repository.
4. Open the **Actions** tab and let the `Deploy project site` workflow run, or use **Run workflow**.
5. Find the published Pages link in Settings → Pages. For a project repository it normally looks like `https://masoudzavi.github.io/robotic-wall-painting-simulator/`.
6. The website documentation link is already set to `https://github.com/Masoudzavi/robotic-wall-painting-simulator`. Verify that the publishing account and the live link match.

The deployment workflow publishes the committed static `docs/` directory. GitHub Pages does **not** run the Python physics/kinematics code: the generated figures/data and joint-sample animations are committed for viewing and an independent browser-only demo provides interaction.

## Recommended GitHub presentation

**Description:** `Source-grounded 6R manipulator coursework reconstruction: tested kinematics, idealized wall-coverage planning, simulated fault recovery, and an interactive research case study.`

**Topics:** `robotics`, `mechatronics`, `python`, `kinematics`, `inverse-kinematics`, `motion-planning`, `simulation`, `robot-manipulator`, `reproducible-research`.

**Pinned project:** Once live, pin the repository to your GitHub profile and link its case-study site from your CV or LinkedIn projects section.

## Common problems

- **Website gives 404:** check Pages source is GitHub Actions, `main` has been pushed, and the deployment workflow completed successfully.
- **Figures don't load:** run the release generator and commit `docs/media` + `docs/data` to your repo.
- **Python cannot activate environment:** invoke `.venv\Scripts\python.exe` directly as above.
- **`ModuleNotFoundError`:** install the editable package in the active environment with `python -m pip install -e ".[dev]"`.
- **Published metrics look old:** regenerate with the release command and commit changed JSON/images.
