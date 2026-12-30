# Windows setup & publishing

1. Download and extract the ZIP to a new folder; do not overwrite AVA-NAV.
2. Open the extracted AVA-ROBOTICS folder (the one with main.py). Click the Explorer address bar, type powershell, press Enter.
3. Verify Python: `py -3.12 --version`. Install Python 3.12 if unavailable.
4. Run each command separately:

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install --upgrade pip
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
.\.venv\Scripts\python.exe main.py
```

Expected: 15 tests pass; Pygame opens with a robot, planned route and LiDAR. Seed 42 dynamic should reach its goal. Press Esc to close. Use F to accelerate the run.

5. Reproduce baseline results:

```powershell
.\.venv\Scripts\python.exe benchmark.py --seeds 10 --start-seed 42
.\.venv\Scripts\python.exe generate_graphs.py
```

6. Inspect the files under results and docs/graphs. Do not publish until you've reviewed and run the project yourself. To publish independently, create an **empty** new GitHub repository named AVA-ROBOTICS (no README or license initialized). Run:

```powershell
git init
git add .
git commit -m "Initial AVA-ROBOTICS v0.6 simulation"
git branch -M main
git remote add origin https://github.com/AlphaVonAntraxia/AVA-ROBOTICS.git
git push -u origin main
```

Check git status and the remote URL before pushing. Do not use an AVA-NAV remote. No Git operations on AVA-NAV are necessary.

If the pygame package cannot install, ensure the virtual environment actually uses a supported Python version. Avoid installing both pygame and pygame-ce in the same venv. If a GUI cannot open, try the headless check:

```powershell
$env:SDL_VIDEODRIVER = "dummy"
$env:SDL_AUDIODRIVER = "dummy"
.\.venv\Scripts\python.exe main.py --smoke
Remove-Item Env:SDL_VIDEODRIVER
Remove-Item Env:SDL_AUDIODRIVER
```
