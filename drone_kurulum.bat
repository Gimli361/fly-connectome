@echo off
REM gym-pybullet-drones kurulumu (PyTorch'suz, ~2 GB). pybullet conda-forge'dan hazir gelir, derleme gerekmez.
REM Anaconda Prompt'ta bu klasorde calistir: drone_kurulum.bat
where conda >nul 2>nul || (echo Conda bulunamadi. Miniconda kur: https://docs.anaconda.com/miniconda/ & pause & exit /b)
call conda create -y -n drones -c conda-forge --override-channels python=3.12 pybullet numpy scipy matplotlib pillow
call conda activate drones
if not exist gym-pybullet-drones git clone --depth 1 https://github.com/utiasDSL/gym-pybullet-drones.git
cd gym-pybullet-drones
pip install --no-cache-dir -e . --no-deps
pip install --no-cache-dir gymnasium transforms3d
call conda clean -y --all
cd gym_pybullet_drones\examples
python pid.py
pause
